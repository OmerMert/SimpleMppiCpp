"""Tracks: the path, the obstacles, the ground and its elevation map, track files.

A layout is drawn from a seeded generator, so it is reproducible from its seed. Since
Log/52 the RL training and evaluation drive TRACK FILES (data/beamng_rl/tracks/, written
from generator seeds by `python rl_scenarios.py --seed N` or `--seed a:b --out <folder>`).
Since Log/57 the training draws from a folder of them (tracks/train) and the evaluation tests
on another folder it never saw (tracks/test); load_tracks reads a folder. Both hold tracks of
two profiles: genis (100 / 20) and, since Log/77, yama (100 / 20). The generator itself serves
the track files and the stall tests' seeded cases. A layout is two things, which stay apart:
  - the obstacles: a list of circles [x, y, r] for the MPPI's CBF and collision check, and the
    cylinders in BeamNG;
  - the ground: rough zones [x, y, R, A, wavelength]. One function (ground_height) makes both
    BeamNG's terrain and the MPPI's elevation map from them (Log/78).

A track file may also be a route on a level of BeamNG, driven as it is (Log/82): it names the
level and lists points of the path; the path is the smooth curve through them (route_path), the
ground is the level's own terrain and the obstacles are its own objects (beamng_level.py picks
such routes).
track_scene gives the path and the elevation map of either kind, write_scenario the folder that
MppiCpp.exe loads.

A zone is a ripple of height A [m] whose window fades to 0 at the radius R [m]:

    z = A * window(d, R) * (sin(2 pi x / wavelength) + sin(2 pi y / wavelength)) / 2

Driving over it at speed v gives a peak vertical acceleration of

    a_z = kappa * v^2,   kappa = (A/2) * (2*pi/wavelength)^2 * window(d, R)

so kappa says how rough a place is (kappa_field), for the generator, the tables and the figures.
The MPPI does not get it: it reads the heights.
"""
import argparse
import glob
import json
import math
import os
from collections import namedtuple

import numpy as np
from scipy.interpolate import CubicSpline

PROJ = os.path.dirname(os.path.abspath(__file__))
TRACK_DIR = os.path.join(PROJ, "data", "beamng_rl", "tracks")

KAPPA_REF = 0.5 * 0.25 * (2.0 * math.pi / 10.0) ** 2   # the TOK paper's bump, ~0.0493 1/m

# The ground the zones make in BeamNG: heights at the corners of a square grid TER_RES [m] wide,
# cut off at +-TER_ZCLAMP [m] (config.json TERRAIN). The MPPI's elevation map holds the same
# heights at the same corners, out to MAP_MARGIN [m] beyond the path (zone_ground, Log/78).
with open(os.path.join(PROJ, "config.json"), encoding="utf-8") as _f:
    _CFG = json.load(_f)
TER_RES, TER_ZCLAMP = (float(_CFG["TERRAIN"][k]) for k in ("resolution", "z_max"))
MAP_MARGIN = 10.0

# The car's body seen from above [m]: the rectangle the MPPI keeps off the obstacles
_BODY = _CFG["VEHICLE_FOOTPRINT"]
BODY_W, BODY_L = (float(_BODY[k]) * float(_BODY["safety_margin_rate"]) for k in ("width", "length"))

# An elevation map in the MPPI frame: heights h [m] (rows along y, columns along x) at the corners
# of a grid, the first corner at (x_min, y_min), res [m] apart. z0 = the height of the map's 0 in
# the level (0 on our own ground).
Ground = namedtuple("Ground", "h x_min y_min res z0", defaults=(0.0,))

# ScenarioGenerator defaults (Log/22): obstacle count, radius [m] and edge gap to the path
# [m]; rough-zone count, radius R [m], height A [m] and wavelength [m]; obstacle spacing [m]
# and obstacle-free start [m]; largest forced escape [m] inside a bend or on a straight /
# outside a bend. Ranges are (min, max); counts include max. In rl_config.json from Log/48
# to Log/52, back here since the training drives a fixed track file.
_GEN = {"n_obs": (2, 6), "r_obs": (0.8, 1.6), "edge_gap": (0.2, 1.6), "n_rough": (0, 3),
        "R_rough": (6.0, 15.0), "A_rough": (0.05, 0.4), "wl_rough": (6.0, 14.0),
        "min_spacing": 9.0, "start_clear": 12.0, "max_escape": 0.7, "max_escape_outside": 0.25,
        # very rough patches on the road (_sample_patches): how many, the steepest slope of
        # their bumps on the road's middle [m/m] and the largest height A [m] allowed for it,
        # zone radius R [m], wavelength [m], offset of the patch's middle from the road's [m],
        # zones in a row
        "n_patch": (0, 0), "slope_patch": (0.2, 0.7), "A_patch_max": 0.9, "R_patch": (2.5, 3.5),
        "wl_patch": (3.0, 4.0), "off_patch": (0.3, 1.8), "len_patch": (1, 3)}

# Named changes to the defaults. genis = wider terrain: always 1-3 rough zones, bumps up to
# 0.5 m high and down to 5 m long (Log/42); track 2014 and the BeamNG runs use it.
# yama = genis plus 1-2 very rough patches on the road with smooth ground beside them.
PROFILES = {"default": {},
            "genis": {"n_rough": (1, 3), "A_rough": (0.05, 0.5), "wl_rough": (5.0, 14.0)},
            "yama": {"n_rough": (0, 2), "A_rough": (0.05, 0.5), "wl_rough": (5.0, 14.0),
                     "n_patch": (1, 2)}}

# The way past a patch (ScenarioGenerator._way_beside): a car driving BESIDE_M from the road's
# middle on the free side, its wheels WHEEL_HALF to either side, meets no slope above
# BESIDE_SLOPE [m/m]. A rule for building tracks only; the car is never told about it.
BESIDE_M, WHEEL_HALF, BESIDE_SLOPE = 2.0, 0.8, 0.15


def path_arclength(path):
    d = np.hypot(np.diff(path[:, 0]), np.diff(path[:, 1]))
    return np.concatenate([[0.0], np.cumsum(d)])


def path_normals(path):
    """Unit left normal of the path at every point (from the yaw column)."""
    yaw = path[:, 2]
    return np.stack([-np.sin(yaw), np.cos(yaw)], axis=1)


def path_curvature(path, s):
    yaw = np.unwrap(path[:, 2])
    return np.gradient(yaw) / np.maximum(np.gradient(s), 1e-6)


class RefPath:
    """A reference path: its rows (x, y, yaw, v; MPPI frame), and at each of its n points the
    arc length s and the left normal. file = the CSV it came from, if any."""

    def __init__(self, rows, file=None):
        self.rows, self.n, self.file = rows, len(rows), file
        self.s, self.normals = path_arclength(rows), path_normals(rows)


# The oval all generated tracks lie on (config.json REF_PATH_FILE)
OVAL = RefPath(np.genfromtxt(os.path.join(PROJ, _CFG["REF_PATH_FILE"]), delimiter=",",
                             skip_header=1), _CFG["REF_PATH_FILE"])


V_REF = float(np.median(OVAL.rows[:, 3]))          # the target speed [m/s]


def route_path(points):
    """The smooth curve (cubic spline) through points of a level (n, 2) [m, world], in the MPPI
    frame of a car that begins at the first of them: x along the world's -y, y along +x
    (beamng_cars.to_world). Its rows are as dense as the oval's and ask for the oval's speed."""
    points = np.asarray(points, dtype=float)
    p = np.stack([points[0, 1] - points[:, 1], points[:, 0] - points[0, 0]], axis=1)
    curve = CubicSpline(path_arclength(p), p)
    t = np.linspace(0.0, curve.x[-1], int(round(curve.x[-1] / (OVAL.s[-1] / (OVAL.n - 1)))) + 1)
    (x, y), (dx, dy) = curve(t).T, curve(t, 1).T
    return RefPath(np.stack([x, y, np.arctan2(dy, dx), np.full(len(t), V_REF)], axis=1))


def clearance(x, y, yaw, circles):
    """Distance [m] from the car's body, a rectangle around x, y, to the nearest of the circles
    (rows x, y, r); below 0 = they touch. As mppi_core.cu body_gap. x, y, yaw: numbers or arrays."""
    x, y, yaw = np.broadcast_arrays(x, y, yaw)
    circles = np.asarray(circles, dtype=float).reshape(-1, 3)
    if not len(circles):
        return np.full(x.shape, np.inf)[()]
    c, s = np.cos(yaw)[..., None], np.sin(yaw)[..., None]
    dx, dy = circles[:, 0] - x[..., None], circles[:, 1] - y[..., None]
    ahead = np.maximum(np.abs(dx * c + dy * s) - 0.5 * BODY_L, 0.0)
    side = np.maximum(np.abs(dy * c - dx * s) - 0.5 * BODY_W, 0.0)
    return (np.hypot(ahead, side) - circles[:, 2]).min(axis=-1)


def forced_escape(R, outside, vehicle_w=1.9, vehicle_l=4.5):
    """How far the body reaches past the centreline on the obstacle's side [m].

    Subtract the obstacle's edge gap to get the lateral escape the car is forced into.
    On the outside of a bend of radius R the front corner sweeps past the centreline by
    W_eff(R) = sqrt((R + W/2)^2 + (L/2)^2) - R, on the inside or on a
    straight by W/2.
    """
    if outside and np.isfinite(R):
        return math.sqrt((R + vehicle_w / 2) ** 2 + (vehicle_l / 2) ** 2) - R
    return vehicle_w / 2


class ScenarioGenerator:
    """Draws obstacle circles and rough zones along a reference path.

    Obstacles sit beside the path, never fully blocking it (that case deadlocks the
    kinematic MPPI whatever the weights, Log/09). The forced escape - how far the car must
    leave the centreline to clear the obstacle - is capped:
      * inside of a bend or on a straight: up to max_escape (0.7 m), all passable;
      * outside of a bend: up to max_escape_outside (0.25 m, the paper's rule).
    Outside-of-bend obstacles needing >= 0.34 m deadlocked the MPPI in 6 of 10 scenarios,
    and raising the obstacle weight to 300 did not change that (Log/22). Weights cannot
    fix it, so for training it would only be noise; it is kept for the local-minimum work.
    """

    def __init__(self, path, n_obs=_GEN["n_obs"], r_obs=_GEN["r_obs"],
                 edge_gap=_GEN["edge_gap"], n_rough=_GEN["n_rough"], R_rough=_GEN["R_rough"],
                 A_rough=_GEN["A_rough"], wl_rough=_GEN["wl_rough"],
                 min_spacing=_GEN["min_spacing"], start_clear=_GEN["start_clear"],
                 max_escape=_GEN["max_escape"], max_escape_outside=_GEN["max_escape_outside"],
                 n_patch=_GEN["n_patch"], slope_patch=_GEN["slope_patch"],
                 A_patch_max=_GEN["A_patch_max"], R_patch=_GEN["R_patch"],
                 wl_patch=_GEN["wl_patch"], off_patch=_GEN["off_patch"],
                 len_patch=_GEN["len_patch"]):
        self.path = path
        self.s = path_arclength(path)
        self.normals = path_normals(path)
        self.kappa_path = path_curvature(path, self.s)
        self.length = self.s[-1]
        self.n_obs, self.r_obs, self.edge_gap = n_obs, r_obs, edge_gap
        self.max_escape, self.max_escape_outside = max_escape, max_escape_outside
        self.n_rough, self.R_rough = n_rough, R_rough
        self.A_rough, self.wl_rough = A_rough, wl_rough
        self.min_spacing, self.start_clear = min_spacing, start_clear
        self.n_patch, self.slope_patch, self.A_patch_max = n_patch, slope_patch, A_patch_max
        self.R_patch, self.wl_patch = R_patch, wl_patch
        self.off_patch, self.len_patch = off_patch, len_patch

    def _point_at(self, s, lateral):
        i = int(np.searchsorted(self.s, s))
        i = min(max(i, 0), len(self.path) - 1)
        p = self.path[i, :2] + lateral * self.normals[i]
        return float(p[0]), float(p[1])

    def sample(self, rng):
        """One random scenario: {'obstacles': [[x,y,r]], 'roughness': [[x,y,R,A,wl]]}. The
        zones of the patches, if the profile has any, come first in 'roughness'."""
        patches = self._sample_patches(rng) if self.n_patch[1] else []
        obstacles = []
        n = int(rng.integers(self.n_obs[0], self.n_obs[1] + 1))
        s_free = (self.start_clear, self.length - 6.0)
        taken = [(p["s"], p["half"] + self.min_spacing) for p in patches]    # (s, distance)
        for _ in range(200):
            if len(obstacles) >= n:
                break
            s = rng.uniform(*s_free)
            if any(abs(s - t) < m for t, m in taken):
                continue
            r = rng.uniform(*self.r_obs)
            side = rng.choice([-1.0, 1.0])
            gap = rng.uniform(*self.edge_gap)
            lateral = side * (r + gap)
            i = min(int(np.searchsorted(self.s, s)), len(self.path) - 1)
            k = self.kappa_path[i]
            outside = abs(k) > 1e-3 and np.sign(k) != np.sign(side)   # left turn: right side
            R = 1.0 / abs(k) if abs(k) > 1e-3 else float("inf")
            escape = forced_escape(R, outside) - gap
            if escape > (self.max_escape_outside if outside else self.max_escape):
                continue
            x, y = self._point_at(s, lateral)
            # must not touch any other part of the path (closed tracks come back around)
            d_path = np.hypot(self.path[:, 0] - x, self.path[:, 1] - y) - r
            far = np.abs(self.s - s) > 15.0
            if far.any() and d_path[far].min() < 3.0:
                continue
            obstacles.append([round(x, 3), round(y, 3), round(r, 3)])
            taken.append((s, self.min_spacing))

        rough = [z for p in patches for z in p["zones"]]
        for _ in range(int(rng.integers(self.n_rough[0], self.n_rough[1] + 1))):
            s = rng.uniform(0.0, self.length)
            x, y = self._point_at(s, rng.uniform(-3.0, 3.0))
            zone = [round(x, 3), round(y, 3),
                    round(rng.uniform(*self.R_rough), 3),
                    round(rng.uniform(*self.A_rough), 3),
                    round(rng.uniform(*self.wl_rough), 3)]
            if all(self._way_beside(p, rough + [zone]) for p in patches):
                rough.append(zone)
        return {"obstacles": obstacles, "roughness": rough}

    def _sample_patches(self, rng):
        """Very rough patches on the road, each with smooth ground beside it.

        A patch is a row of zones along the road, one radius apart (their windows then add up
        to 1 between the centres), with its middle off the road's to one side; the other side is
        the way past it. How steep its bumps are on the road is drawn from a wide range, from
        driveable to not (Log/75: the MPPI with its default weights crossed 0.31 and got stuck
        at 0.42), and nothing in the track says which: the car has to find out by driving."""
        patches = []
        for _ in range(int(rng.integers(self.n_patch[0], self.n_patch[1] + 1))):
            slope = rng.uniform(*self.slope_patch)
            for _ in range(200):
                R, wl = round(rng.uniform(*self.R_patch), 3), round(rng.uniform(*self.wl_patch), 3)
                n = int(rng.integers(self.len_patch[0], self.len_patch[1] + 1))
                half = 0.5 * (n + 1) * R                     # half its length along the road
                s = rng.uniform(self.start_clear + half, self.length - 6.0 - half)
                side = rng.choice([-1.0, 1.0])
                off = rng.uniform(*self.off_patch)
                A = round(slope * wl / (math.pi * _window(off, R)), 3)    # slope = pi A window / wl
                if A > self.A_patch_max or any(abs(s - p["s"]) < half + p["half"] + 2.0 * self.min_spacing
                                               for p in patches):
                    continue
                zones = []
                for i in range(n):
                    x, y = self._point_at(s + (i - 0.5 * (n - 1)) * R, side * off)
                    zones.append([round(x, 3), round(y, 3), R, A, wl])
                patch = {"s": s, "half": half, "free_side": -side, "zones": zones}
                if self._way_beside(patch, zones):
                    patches.append(patch)
                    break
        return patches

    def _way_beside(self, patch, zones):
        """Is the ground on the patch's free side smooth enough to drive past it (BESIDE_*)?"""
        s = np.arange(patch["s"] - patch["half"], patch["s"] + patch["half"], 0.5)
        i = np.clip(np.searchsorted(self.s, s), 0, len(self.path) - 1)
        worst = 0.0
        for lateral in (BESIDE_M - WHEEL_HALF, BESIDE_M, BESIDE_M + WHEEL_HALF):
            pts = self.path[i, :2] + patch["free_side"] * lateral * self.normals[i]
            worst = max(worst, float(kappa_field(pts[:, 0], pts[:, 1], zones, order=1).max()))
        return worst <= BESIDE_SLOPE


# --- the ground -----------------------------------------------------------------------------
def _window(d, R):
    """A zone's window at distances d from its centre: 1 there, falling smoothly to 0 at R. A sharp
    edge would be a step in the ground, a wall for the car."""
    return np.where(d < R, 0.5 * (1.0 + np.cos(np.pi * np.minimum(d, R) / R)), 0.0)


def ground_height(x, y, zones):
    """The ground's height [m] at points x, y: the windowed sum of the zones' ripples, up and down
    from the flat ground at 0. BeamNG's terrain (the bridge's and the RL environment's) and the
    MPPI's elevation map of our own tracks are all made here. The obstacles are not in it: they are
    cylinders in BeamNG and a list of circles in the MPPI (CBF)."""
    x, y = np.broadcast_arrays(np.asarray(x, dtype=float), np.asarray(y, dtype=float))
    z = np.zeros(x.shape)
    for (cx, cy, R, amp, wl) in zones:
        w = _window(np.hypot(x - cx, y - cy), R)
        z += amp * w * 0.5 * (np.sin(2.0 * np.pi * x / wl) + np.sin(2.0 * np.pi * y / wl))
    return z


def zone_ground(path, zones):
    """The elevation map of the zones' ground around a path (Log/78): its heights at the corners of
    BeamNG's terrain, which lie at multiples of TER_RES in the MPPI frame too (the slots are whole
    metres)."""
    lo = np.floor((path.rows[:, :2].min(axis=0) - MAP_MARGIN) / TER_RES).astype(int)
    hi = np.ceil((path.rows[:, :2].max(axis=0) + MAP_MARGIN) / TER_RES).astype(int)
    gx, gy = np.meshgrid(TER_RES * np.arange(lo[0], hi[0] + 1),
                         TER_RES * np.arange(lo[1], hi[1] + 1))
    h = np.clip(ground_height(gx, gy, zones), -TER_ZCLAMP, TER_ZCLAMP)
    return Ground(h, float(lo[0] * TER_RES), float(lo[1] * TER_RES), TER_RES)


def height_at(ground, x, y):
    """Heights [m] at points x, y of an elevation map: between its corners, as the MPPI reads it
    (mppi_core.cu ground_height); beyond it, its edge."""
    h, x_min, y_min, res = ground[:4]
    u = np.clip((np.asarray(x, dtype=float) - x_min) / res, 0.0, h.shape[1] - 1.001)
    w = np.clip((np.asarray(y, dtype=float) - y_min) / res, 0.0, h.shape[0] - 1.001)
    c, r = u.astype(int), w.astype(int)
    a, b = u - c, w - r
    return ((1.0 - b) * ((1.0 - a) * h[r, c] + a * h[r, c + 1])
            + b * ((1.0 - a) * h[r + 1, c] + a * h[r + 1, c + 1]))


def highest_near_start(ground, r=3.0):
    """World height [m] of the highest ground within r of MPPI (0, 0), a corner of the map."""
    i, j, n = (int(round(v / ground.res)) for v in (-ground.y_min, -ground.x_min, r))
    return ground.z0 + float(ground.h[i - n:i + n + 1, j - n:j + n + 1].max())


def kappa_field(x, y, zones, order=2):
    """Vertical-acceleration coefficient kappa [1/m] at points x, y (arrays or scalars);
    order=1: the steepest slope of the bumps there instead [m/m].

    Overlapping zones add up, as their ripples do in ground_height: the sum is the peak where
    they line up, an upper bound elsewhere (Log/28).
    """
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    k = np.zeros(np.broadcast(x, y).shape)
    for (cx, cy, R, A, wl) in zones:
        k = k + 0.5 * A * (2.0 * math.pi / wl) ** order * _window(np.hypot(x - cx, y - cy), R)
    return k


def roughness_value(x, y, zones):
    """How rough the ground is at x, y, for tables and figures: kappa in units of the TOK paper's
    bump (A = 0.25 m, wavelength 10 m)."""
    return kappa_field(x, y, zones) / KAPPA_REF


# --- tracks ---------------------------------------------------------------------------------
def track_scene(track):
    """(path, elevation map) of a track: a route on a level of BeamNG, if it names one, else the
    oval on the ground its zones make."""
    if "level" in track:
        from beamng_level import get_level
        path = route_path(track["path"])
        return path, get_level(track["level"]).ground_map(path, track["path"][0])
    return OVAL, zone_ground(OVAL, track["roughness"])


def write_scenario(out_dir, path, ground, obstacles, mppi_seed=None):
    """The folder MppiCpp.exe loads (main.cpp LoadScenario): scenario.json with the obstacles,
    elevation.csv and, for a path that is in no file yet, path.csv. Returns out_dir."""
    os.makedirs(out_dir, exist_ok=True)
    elev_file, path_file = os.path.join(out_dir, "elevation.csv"), path.file
    np.savetxt(elev_file, ground.h, fmt="%.5f", delimiter=",")
    if path_file is None:
        path_file = os.path.join(out_dir, "path.csv")
        np.savetxt(path_file, path.rows, fmt="%.8g", delimiter=",", header="x,y,yaw,ref_v",
                   comments="")
    meta = {"obstacles": [[float(v) for v in o] for o in obstacles],
            "elevation_file": elev_file.replace("\\", "/"),
            "elevation_grid": {"res": ground.res, "x_min": ground.x_min, "y_min": ground.y_min},
            "ref_path_file": path_file.replace("\\", "/")}
    if mppi_seed is not None:
        meta["mppi_seed"] = int(mppi_seed)
    with open(os.path.join(out_dir, "scenario.json"), "w") as f:
        json.dump(meta, f, indent=1)
    return out_dir


def seed_layout(gen, seed):
    """The generator's layout for a seed, drawn as the BeamNG env did it (Log/42-50): the
    scenario first, then the MPPI's noise seed, from one rng."""
    r = np.random.default_rng(seed)
    scn = gen.sample(r)
    scn["mppi_seed"] = int(r.integers(0, 2 ** 31 - 1))
    return scn


def track_path(track):
    """A track argument as a file path: a path (absolute, or relative to the project), a name
    ("t2003": in TRACK_DIR or one of its folders train, test), or a layout seed (2014 ->
    TRACK_DIR/t2014.json: Log/50's run recorded its track as the seed)."""
    if isinstance(track, (int, np.integer)) or str(track).isdigit():
        return os.path.join(TRACK_DIR, f"t{int(track)}.json")
    path = track if os.path.isabs(track) else os.path.join(PROJ, track)
    named = glob.glob(os.path.join(TRACK_DIR, "**", f"{track}.json"), recursive=True)
    return min(named, key=len) if named and not os.path.exists(path) else path


def load_track(track):
    """The track file (see track_path) as a dict: name, obstacles [[x, y, r]], roughness
    [[x, y, R, A, wavelength]] or level and path [[x, y]], mppi_seed (the MPPI's sampling-noise
    seed), file."""
    path = track_path(track)
    if not os.path.exists(path):
        raise FileNotFoundError(f"no track file {path}; write one from a layout seed with "
                                f"python rl_scenarios.py --seed N [--profile genis]")
    with open(path, encoding="utf-8") as f:
        t = json.load(f)
    t.setdefault("name", os.path.splitext(os.path.basename(path))[0])
    t.setdefault("roughness", [])
    t["file"] = path
    return t


def load_tracks(track):
    """Like load_track, but the argument may also be a folder: then every track file in it,
    sorted by name (data/beamng_rl/tracks/train, .../test; Log/57); or a list of files and
    folders. Always a list."""
    if isinstance(track, (list, tuple)):
        return [t for part in track for t in load_tracks(part)]
    folder = str(track) if os.path.isabs(str(track)) else os.path.join(PROJ, str(track))
    if os.path.isdir(folder):
        files = sorted(f for f in os.listdir(folder) if f.endswith(".json"))
        if not files:
            raise FileNotFoundError(f"no track files in {folder}")
        return [load_track(os.path.join(folder, f)) for f in files]
    return [load_track(track)]


def write_track(path, track):
    """A track dict as JSON, one obstacle, zone or point per line."""
    rows = []
    for k, v in track.items():
        if k in ("obstacles", "roughness", "path") and v:
            items = ",\n".join("    " + json.dumps(x) for x in v)
            rows.append(f"  {json.dumps(k)}: [\n{items}\n  ]")
        else:
            rows.append(f"  {json.dumps(k)}: {json.dumps(v, ensure_ascii=False)}")
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write("{\n" + ",\n".join(rows) + "\n}\n")
    return path


def main():
    ap = argparse.ArgumentParser(description="Write track files from layout seeds: the "
                                             "generator's draw for each seed, as the BeamNG env "
                                             "drew it (Log/42-50).")
    ap.add_argument("--seed", required=True,
                    help="a layout seed N, or a range a:b (a .. b-1) for a set of tracks")
    ap.add_argument("--profile", default="genis", choices=sorted(PROFILES))
    ap.add_argument("--out", help="one seed: the file (default data/beamng_rl/tracks/t<N>.json); "
                                  "a range: the folder (default data/beamng_rl/tracks/)")
    args = ap.parse_args()
    if ":" in args.seed:
        a, b = (int(x) for x in args.seed.split(":"))
        seeds, folder = list(range(a, b)), args.out or TRACK_DIR
    else:
        seeds, folder = [int(args.seed)], None
    gen = ScenarioGenerator(OVAL.rows, **PROFILES[args.profile])
    command = f"python rl_scenarios.py --seed {args.seed} --profile {args.profile}" + (
        f" --out {args.out}" if args.out else "")
    for seed in seeds:
        scn = seed_layout(gen, seed)
        name = f"t{seed}"
        if folder:
            out = os.path.join(folder, f"{name}.json")
        else:
            out = args.out or os.path.join(TRACK_DIR, f"{name}.json")
        write_track(out, {
            "name": name,
            "about": (f"Layout seed {seed} of rl_scenarios.ScenarioGenerator, profile "
                      f"{args.profile}: {len(scn['obstacles'])} obstacles [x, y, r], "
                      f"{len(scn['roughness'])} rough zones [x, y, R, A, wavelength] on the oval "
                      f"({OVAL.file}); mppi_seed = the MPPI's sampling-noise seed. "
                      f"Written by: {command}"),
            "seed": seed, "profile": args.profile, "mppi_seed": scn["mppi_seed"],
            "obstacles": scn["obstacles"], "roughness": scn["roughness"]})
        print(f"{out}: {len(scn['obstacles'])} obstacles, {len(scn['roughness'])} rough zones")


if __name__ == "__main__":
    main()
