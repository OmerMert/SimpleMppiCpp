"""Scenarios along the reference path: obstacles and rough zones, their cost layers, track files.

A layout is drawn from a seeded generator, so it is reproducible from its seed. Since
Log/52 the RL training and evaluation drive TRACK FILES (data/beamng_rl/tracks/, written
from generator seeds by `python rl_scenarios.py --seed N` or `--seed a:b --out <folder>`).
Since Log/57 the training draws from a folder of them (tracks/train) and the evaluation tests
on another folder it never saw (tracks/test); load_tracks reads a folder. Both hold tracks of
two profiles: genis (100 / 20) and, since Log/77, yama (100 / 20). The generator itself serves
the track files, the stall tests' seeded cases and the older experiments (Log/22-50 drew a new
layout per episode or round). A scenario produces three things from ONE description
(make_beamng_scenario.py does the same for the BeamNG master):
  - obstacle circles      -> the MPPI hard collision check (and the BeamNG spawn)
  - obstacle layer grid   -> soft cost, exp(-decay * h) from the obstacle surface, 1 inside
  - roughness layer grid  -> soft cost, kappa(x, y) / KAPPA_REF (see below)

Roughness is described by the same zones as roughness.py ([x, y, R, amplitude,
wavelength]), so the BeamNG heightmap can be built from them unchanged. The layer value is
the vertical-acceleration coefficient of the ripple: driving along the terrain at speed v,
roughness.py's surface z = A/2 * sin(2*pi*s/lambda) gives a peak vertical acceleration

    a_z = kappa * v^2,   kappa = (A/2) * (2*pi/lambda)^2 * window(d, R)

so the MPPI term  w_rough * layer * v^2  is a weighted prediction of a_z, and the RL
reward can penalise the same physical quantity. Layers are normalised: the obstacle layer
to [0, 1], the roughness layer to 1 for the paper's zone (A = 0.25 m, lambda = 10 m).
"""
import argparse
import glob
import json
import math
import os

import numpy as np

from roughness import _window

PROJ = os.path.dirname(os.path.abspath(__file__))
TRACK_DIR = os.path.join(PROJ, "data", "beamng_rl", "tracks")

KAPPA_REF = 0.5 * 0.25 * (2.0 * math.pi / 10.0) ** 2   # paper zone, ~0.0493 1/m

# Grid shared by both layers (C++ samples them with the same res / origin)
GRID_RES = 0.5
GRID_MARGIN = 10.0

# BeamNG's ground: heights at the corners of a square grid TER_RES [m] wide, cut off at
# +-TER_ZCLAMP [m] (config.json TERRAIN). The MPPI's elevation map holds the same heights at the
# same corners (ScenarioGenerator.ground_map, Log/78).
with open(os.path.join(PROJ, "config.json"), encoding="utf-8") as _f:
    _TER = json.load(_f)["TERRAIN"]
TER_RES, TER_ZCLAMP = float(_TER["resolution"]), float(_TER["z_max"])

# Obstacle layer falloff: same exp(-decay * h) shape as the CBF, wider than one cell
OBS_DECAY = 2.0
OBS_INFLUENCE = 2.5

VEHICLE_HALF_W = 0.95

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

        xs, ys = path[:, 0], path[:, 1]
        self.x_min = float(xs.min() - GRID_MARGIN)
        self.y_min = float(ys.min() - GRID_MARGIN)
        self.cols = int(math.ceil((xs.max() + GRID_MARGIN - self.x_min) / GRID_RES))
        self.rows = int(math.ceil((ys.max() + GRID_MARGIN - self.y_min) / GRID_RES))
        cx = self.x_min + (np.arange(self.cols) + 0.5) * GRID_RES
        cy = self.y_min + (np.arange(self.rows) + 0.5) * GRID_RES
        self.gx, self.gy = np.meshgrid(cx, cy)            # (rows, cols)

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
        s = np.arange(patch["s"] - patch["half"], patch["s"] + patch["half"], GRID_RES)
        i = np.clip(np.searchsorted(self.s, s), 0, len(self.path) - 1)
        worst = 0.0
        for lateral in (BESIDE_M - WHEEL_HALF, BESIDE_M, BESIDE_M + WHEEL_HALF):
            pts = self.path[i, :2] + patch["free_side"] * lateral * self.normals[i]
            worst = max(worst, float(kappa_field(pts[:, 0], pts[:, 1], zones, order=1).max()))
        return worst <= BESIDE_SLOPE

    # --- layers -------------------------------------------------------------------------
    def obstacle_layer(self, obstacles):
        layer = np.zeros((self.rows, self.cols))
        for (ox, oy, r) in obstacles:
            layer = np.maximum(layer, obstacle_value(np.hypot(self.gx - ox, self.gy - oy) - r))
        return layer

    def roughness_layer(self, zones, features=()):
        """Roughness layer, times roughness_fade: 0 under a curb or block (a flat top covers
        the bumps) and rising to full within FEATURE_FADE_M of it. Without features exactly
        as before Log/58."""
        layer = roughness_value(self.gx, self.gy, zones)
        if features:
            layer = layer * self.roughness_fade(self.gx, self.gy, features)
        return layer

    # --- elevation (Log/58) -----------------------------------------------------------------
    def path_coords(self, x, y):
        """Arc length s [m] and left offset d [m] of points x, y: the nearest path point's s,
        and the distance from it along its left normal."""
        x, y = np.broadcast_arrays(np.asarray(x, dtype=float), np.asarray(y, dtype=float))
        pts = np.stack([x.ravel(), y.ravel()], axis=1)
        P = self.path[:, :2]
        idx = np.empty(len(pts), dtype=int)
        for a in range(0, len(pts), 1024):                 # ~10 MB per chunk
            d2 = ((pts[a:a + 1024, None, :] - P[None, :, :]) ** 2).sum(axis=2)
            idx[a:a + 1024] = d2.argmin(axis=1)
        d = ((pts - P[idx]) * self.normals[idx]).sum(axis=1)
        return self.s[idx].reshape(x.shape), d.reshape(x.shape)

    def features_at(self, x, y, features):
        """For points x, y: the highest feature top there (0 if none) and the distance [m]
        to the nearest feature's footprint (0 inside; inf without features)."""
        x, y = np.broadcast_arrays(np.asarray(x, dtype=float), np.asarray(y, dtype=float))
        top, dist = np.zeros(x.shape), np.full(x.shape, np.inf)
        curbs = [f for f in features if f["type"] == "curb"]
        if curbs:
            s, d = self.path_coords(x, y)
            for f in curbs:
                ds = np.maximum(np.maximum(f["s"][0] - s, s - f["s"][1]), 0.0)
                dd = np.maximum(np.abs(d - f["offset"]) - 0.5 * f["width"], 0.0)
                h = np.hypot(ds, dd)
                top = np.where(h <= 0.0, np.maximum(top, f["height"]), top)
                dist = np.minimum(dist, h)
        for f in features:
            if f["type"] == "block":
                h = np.maximum(np.hypot(x - f["x"], y - f["y"]) - f["r"], 0.0)
                top = np.where(h <= 0.0, np.maximum(top, f["height"]), top)
                dist = np.minimum(dist, h)
        return top, dist

    def roughness_fade(self, x, y, features):
        """Scale of the bumps at x, y: 0 on a feature, a smooth rise to 1 over FEATURE_FADE_M
        beside it (like a road's edge), 1 farther away. It keeps the step at a curb's edge
        at the curb's height wherever the bumps are (Log/58)."""
        return fade_from_distance(self.features_at(x, y, features)[1])

    def ground_height(self, x, y, zones, features=()):
        """The ground's height [m] at points x, y: the bumps of the rough zones, and where an
        elevation feature (a curb or low block, Log/58) stands, its flat top instead; beside a
        feature the bumps fade in (fade_from_distance), as in the roughness layer. BeamNG's
        heightmap and the MPPI's elevation map are both made here. The impassable obstacles are
        not in it: they are cylinders in BeamNG and a list of circles in the MPPI (CBF)."""
        h = bump_height(x, y, zones)
        if features:
            top, dist = self.features_at(x, y, features)
            h = np.where(top > 0.0, top, h * fade_from_distance(dist))
        return h

    def ground_map(self, zones, features=()):
        """The elevation map for the MPPI (Log/78): the ground's heights at the corners of
        BeamNG's terrain, which lie at multiples of TER_RES in the MPPI frame too (the slots are
        whole metres). Returns (heights (rows, cols), x_min, y_min)."""
        c0, r0 = math.floor(self.x_min / TER_RES), math.floor(self.y_min / TER_RES)
        c1 = math.ceil((self.x_min + self.cols * GRID_RES) / TER_RES)
        r1 = math.ceil((self.y_min + self.rows * GRID_RES) / TER_RES)
        gx, gy = np.meshgrid(TER_RES * np.arange(c0, c1 + 1), TER_RES * np.arange(r0, r1 + 1))
        h = np.clip(self.ground_height(gx, gy, zones, features), -TER_ZCLAMP, TER_ZCLAMP)
        return h, c0 * TER_RES, r0 * TER_RES

    def elevation(self, x, y, features=(), obstacles=()):
        """The elevation map at points x, y [m above the base ground]: the highest feature
        top there, 0 elsewhere. features: the track's "elevation" list (see
        check_elevation); obstacles: [x, y, r] circles, OBSTACLE_HEIGHT tall."""
        z, _ = self.features_at(x, y, features)
        for (ox, oy, r) in obstacles:
            z = np.where(np.hypot(x - ox, y - oy) <= r, np.maximum(z, OBSTACLE_HEIGHT), z)
        return z

    def elevation_layer(self, features=(), obstacles=()):
        return self.elevation(self.gx, self.gy, features, obstacles)

    def step_layer(self, features=(), obstacles=()):
        """The elevation map as a cost layer (Log/60): at every cell the largest height
        difference h to its 8 neighbours (0.5 m apart), capped at STEP_CAP, read as the
        vertical-acceleration coefficient of driving over it, kappa = h / STEP_RUN^2 [1/m],
        in units of the TOK bump (KAPPA_REF) like the roughness layer. A cost
        w * layer * v^2 then predicts a_z = kappa v^2 for steps as the roughness layer does
        for bumps, so both maps share one scale. 0 on flat tops and flat ground."""
        E = self.elevation_layer(features, obstacles)
        P = np.pad(E, 1, mode="edge")
        rows, cols = E.shape
        h = np.zeros_like(E)
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di or dj:
                    h = np.maximum(h, np.abs(E - P[1 + di:1 + di + rows, 1 + dj:1 + dj + cols]))
        return np.minimum(h, STEP_CAP) / STEP_RUN ** 2 / KAPPA_REF

    def write(self, scenario, out_dir, ref_path_file=None, first_layer="step",
              elevation_map=False):
        """Writes scenario.json + the maps (CSV) for the C++ server; returns the dir.

        elevation_map: True = the ground's heights (ground_map, Log/78) and no cost layers (the
        RL environment since Log/79); False = the two cost layers of the policies trained until
        Log/77.
        first_layer: what goes into the C++ "obstacle layer" slot. "step" (since Log/60) = the
        elevation map's step layer, its cost x v^2 (scenario.json obstacle_layer_speed_scaled);
        "obstacle" = the old obstacle layer of Log/22-59, cost without v (the stall tests)."""
        os.makedirs(out_dir, exist_ok=True)
        features = scenario.get("elevation", [])          # curbs and low blocks cover the bumps
        meta = {"obstacles": scenario["obstacles"], "roughness_zones": scenario["roughness"]}
        if elevation_map:
            heights, x_min, y_min = self.ground_map(scenario["roughness"], features)
            elev_file = os.path.join(out_dir, "elevation.csv")
            np.savetxt(elev_file, heights, fmt="%.5f", delimiter=",")
            meta["elevation_file"] = elev_file.replace("\\", "/")
            meta["elevation_grid"] = {"res": TER_RES, "x_min": x_min, "y_min": y_min}
        else:
            meta.update(self._write_layers(scenario, features, out_dir, first_layer))
        if features:                                      # for the record; the C++ ignores it
            meta["elevation"] = features
        if ref_path_file:
            meta["ref_path_file"] = ref_path_file
        if "mppi_seed" in scenario:
            meta["mppi_seed"] = int(scenario["mppi_seed"])
        with open(os.path.join(out_dir, "scenario.json"), "w") as f:
            json.dump(meta, f, indent=1)
        return out_dir

    def _write_layers(self, scenario, features, out_dir, first_layer):
        """The two cost layers as CSV files; returns their scenario.json entries."""
        obs_file = os.path.join(out_dir, "obstacle_layer.csv")
        rough_file = os.path.join(out_dir, "roughness_layer.csv")
        if first_layer == "step":
            first = self.step_layer(features, scenario["obstacles"])
        elif first_layer == "obstacle":
            first = self.obstacle_layer(scenario["obstacles"])
        else:
            raise ValueError(f"first_layer must be 'step' or 'obstacle', not {first_layer!r}")
        # 4 decimals suit today's layer scale (0..1, rho up to ~8): rounding <= 0.1 %. A layer
        # written on a much smaller scale (e.g. raw kappa, ~0.05) loses up to ~2 % to it;
        # give it more decimals then (Log/55).
        np.savetxt(obs_file, first, fmt="%.4f", delimiter=",")
        np.savetxt(rough_file, self.roughness_layer(scenario["roughness"], features), fmt="%.4f",
                   delimiter=",")
        return {"grid": {"res": GRID_RES, "x_min": self.x_min, "y_min": self.y_min,
                         "rows": self.rows, "cols": self.cols},
                "obstacle_layer_file": obs_file.replace("\\", "/"),
                "roughness_layer_file": rough_file.replace("\\", "/"),
                # The layer value of the reference situation, i.e. the scale the layer
                # weights refer to (LAYER_REFERENCE below). The C++ ignores it.
                "layer_reference": dict(LAYER_REFERENCE),
                "first_layer": first_layer,                       # for the record
                "obstacle_layer_speed_scaled": first_layer == "step"}


def height_at(ground, x, y):
    """Heights [m] at points x, y of an elevation map (ground = ground_map's return value):
    between its corners, as the MPPI reads it (mppi_core.cu ground_height); beyond it, its edge."""
    h, x_min, y_min = ground
    u = np.clip((np.asarray(x, dtype=float) - x_min) / TER_RES, 0.0, h.shape[1] - 1.001)
    w = np.clip((np.asarray(y, dtype=float) - y_min) / TER_RES, 0.0, h.shape[0] - 1.001)
    c, r = u.astype(int), w.astype(int)
    a, b = u - c, w - r
    return ((1.0 - b) * ((1.0 - a) * h[r, c] + a * h[r, c + 1])
            + b * ((1.0 - a) * h[r + 1, c] + a * h[r + 1, c + 1]))


def bump_height(x, y, zones):
    """The bumps' height [m] at points x, y: roughness.terrain_height on arrays (the windowed sum
    of the zones' ripples)."""
    x, y = np.broadcast_arrays(np.asarray(x, dtype=float), np.asarray(y, dtype=float))
    z = np.zeros(x.shape)
    for (cx, cy, R, amp, wl) in zones:
        d = np.hypot(x - cx, y - cy)
        w = np.where(d < R, 0.5 * (1.0 + np.cos(np.pi * np.minimum(d, R) / R)), 0.0)
        z += amp * w * 0.5 * (np.sin(2.0 * np.pi * x / wl) + np.sin(2.0 * np.pi * y / wl))
    return z


def kappa_field(x, y, zones, order=2):
    """Vertical-acceleration coefficient kappa [1/m] at points x, y (arrays or scalars);
    order=1: the steepest slope of the bumps there instead [m/m].

    Overlapping zones ADD UP, exactly like the BeamNG heightmap (roughness.terrain_height
    sums their ripples), so the MPPI cost and the ground the car drives on agree. The sum
    is the peak of the summed ripples where they line up (an upper bound elsewhere).
    Until 2026-11-25 the maximum was taken instead (Log/28).
    """
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    k = np.zeros(np.broadcast(x, y).shape)
    for (cx, cy, R, A, wl) in zones:
        d = np.hypot(x - cx, y - cy)
        w = np.where(d < R, 0.5 * (1.0 + np.cos(np.pi * np.minimum(d, R) / R)), 0.0)
        k = k + 0.5 * A * (2.0 * math.pi / wl) ** order * w
    return k


# --- elevation map (Log/58) -------------------------------------------------------------------
# The second map next to the roughness map: heights. A track file's optional "elevation" list
# holds features with flat tops, measured from the base ground (z = 0):
#   {"type": "curb", "s": [s0, s1], "offset": d, "width": w, "height": h}
#       a strip along the reference path from arc length s0 to s1, its middle d metres to
#       the left of the path (negative: right), w wide, h high;
#   {"type": "block", "x": x, "y": y, "r": r, "height": h}
#       a round block of radius r.
# A feature lower than about the wheel's reach can be driven over; the impassable obstacles
# stay in the track's "obstacles" list ([x, y, r]): in the elevation map they are
# OBSTACLE_HEIGHT tall, in BeamNG the cylinders of that height, and the controller's CBF
# avoids them. Where a feature stands it covers the bumps of the roughness map, and beside it
# the bumps fade in over FEATURE_FADE_M, so the step at its edge is its height wherever the
# bumps are (without the fade a 15 cm curb beside 0.3 m bumps made steps of 13-40 cm).
OBSTACLE_HEIGHT = 2.0              # the BeamNG obstacle cylinders (beamng_cars) are 2 m tall
FEATURE_FADE_M = 0.5               # one terrain cell of BeamNG's heightmap
STEP_RUN = 0.5                     # a step rises over one terrain cell in BeamNG (step_layer)
STEP_CAP = 0.3                     # higher steps are walls: the impassable obstacles' CBF handles them
FEATURE_KEYS = {"curb": ("s", "offset", "width", "height"), "block": ("x", "y", "r", "height")}


def dilate(layer, cells=1):
    """The largest value within `cells` cells (a square), for the RL observation of thin
    layers: the step layer is non-zero only on a ~1 m band at an edge, which samples 1 m apart
    can miss depending on how the grid falls (Log/62). The MPPI keeps the undilated layer."""
    P = np.pad(layer, cells, mode="edge")
    rows, cols = layer.shape
    out = layer.copy()
    for di in range(-cells, cells + 1):
        for dj in range(-cells, cells + 1):
            out = np.maximum(out, P[cells + di:cells + di + rows, cells + dj:cells + dj + cols])
    return out


def fade_from_distance(dist):
    """Bump scale at a distance from the nearest feature: smoothstep from 0 on it to 1 at
    FEATURE_FADE_M (ScenarioGenerator.roughness_fade, ground_height)."""
    t = np.clip(np.asarray(dist, dtype=float) / FEATURE_FADE_M, 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def check_elevation(features):
    """Stops with a clear message on a malformed "elevation" entry of a track file."""
    for i, f in enumerate(features):
        keys = FEATURE_KEYS.get(f.get("type"))
        if keys is None:
            raise ValueError(f"elevation[{i}]: type must be one of {sorted(FEATURE_KEYS)}: {f}")
        missing = [k for k in keys if k not in f]
        if missing:
            raise ValueError(f"elevation[{i}] ({f['type']}): missing {missing}: {f}")
        if f["type"] == "curb" and not (len(f["s"]) == 2 and f["s"][0] < f["s"][1]):
            raise ValueError(f"elevation[{i}] (curb): s must be [s0, s1] with s0 < s1: {f}")
        if f["height"] <= 0.0:
            raise ValueError(f"elevation[{i}]: height must be > 0: {f}")


def obstacle_value(h):
    """Obstacle layer value at distance h [m] from an obstacle's surface: 1 inside (h <= 0),
    exp(-OBS_DECAY h) up to OBS_INFLUENCE, 0 beyond."""
    return np.where(h <= 0.0, 1.0,
                    np.where(h < OBS_INFLUENCE, np.exp(-OBS_DECAY * np.maximum(h, 0.0)), 0.0))


def roughness_value(x, y, zones):
    """Roughness layer value at x, y: kappa in units of the TOK paper's bump (KAPPA_REF)."""
    return kappa_field(x, y, zones) / KAPPA_REF


# Each layer's value in its reference situation: at an obstacle's surface, and inside the TOK
# paper's bump (A = 0.25 m, wavelength 10 m). The layer weights are given per reference value:
# the weights' centre is base_w / LAYER_REFERENCE (rl_task.W_CENTER) and the RL observation
# divides the samples by it. A layer written on another scale (e.g. raw kappa in 1/m, 20x
# smaller) moves the centre with it; a rougher map (bigger values on the same scale) does not.
# Computed from the layer formulas above, so it follows any change to them (Log/55).
REFERENCE_ZONE = (0.0, 0.0, 1000.0, 0.25, 10.0)
# The step layer (Log/60) is written in KAPPA_REF units like the roughness layer: a step whose
# vertical-acceleration coefficient h / STEP_RUN^2 equals the TOK bump's reads 1.
LAYER_REFERENCE = {"obstacle": float(obstacle_value(np.array(0.0))),
                   "roughness": float(roughness_value(0.0, 0.0, [REFERENCE_ZONE])),
                   "step": 1.0}


def kappa_at(x, y, zones):
    """Scalar kappa at one point (reward computation, no array overhead); zones add up, as in
    kappa_field."""
    total = 0.0
    for (cx, cy, R, A, wl) in zones:
        d = math.hypot(x - cx, y - cy)
        if d < R:
            total += 0.5 * A * (2.0 * math.pi / wl) ** 2 * _window(d, R)
    return total


# --- track files ---------------------------------------------------------------------------
def seed_layout(gen, seed):
    """The generator's layout for a seed, drawn as the BeamNG env did it (Log/42-50): the
    scenario first, then the MPPI's noise seed, from one rng."""
    r = np.random.default_rng(seed)
    scn = gen.sample(r)
    scn["mppi_seed"] = int(r.integers(0, 2 ** 31 - 1))
    return scn


def track_path(track):
    """A track argument as a file path: a path (absolute, or relative to the project), a name
    ("t2003": in TRACK_DIR or one of its folders train, test, demo), or a layout seed (2014 ->
    TRACK_DIR/t2014.json: Log/50's run recorded its track as the seed)."""
    if isinstance(track, (int, np.integer)) or str(track).isdigit():
        return os.path.join(TRACK_DIR, f"t{int(track)}.json")
    path = track if os.path.isabs(track) else os.path.join(PROJ, track)
    named = glob.glob(os.path.join(TRACK_DIR, "**", f"{track}.json"), recursive=True)
    return min(named, key=len) if named and not os.path.exists(path) else path


def load_track(track):
    """The track file (see track_path) as a dict: name, obstacles [[x, y, r]], roughness
    [[x, y, R, A, wavelength]], mppi_seed (the MPPI's sampling-noise seed), file, and
    optionally elevation (curbs and low blocks, see check_elevation; Log/58)."""
    path = track_path(track)
    if not os.path.exists(path):
        raise FileNotFoundError(f"no track file {path}; write one from a layout seed with "
                                f"python rl_scenarios.py --seed N [--profile genis]")
    with open(path, encoding="utf-8") as f:
        t = json.load(f)
    t.setdefault("name", os.path.splitext(os.path.basename(path))[0])
    check_elevation(t.get("elevation", []))            # optional; curbs and low blocks (Log/58)
    t["file"] = path
    return t


def load_tracks(track):
    """Like load_track, but the argument may also be a folder: then every track file in it,
    sorted by name (data/beamng_rl/tracks/train, .../test; Log/57). Always a list."""
    folder = str(track) if os.path.isabs(str(track)) else os.path.join(PROJ, str(track))
    if os.path.isdir(folder):
        files = sorted(f for f in os.listdir(folder) if f.endswith(".json"))
        if not files:
            raise FileNotFoundError(f"no track files in {folder}")
        return [load_track(os.path.join(folder, f)) for f in files]
    return [load_track(track)]


def write_track(path, track):
    """A track dict as JSON, one obstacle or zone per line."""
    rows = []
    for k, v in track.items():
        if k in ("obstacles", "roughness", "elevation") and v:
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
    with open(os.path.join(PROJ, "config.json")) as f:
        cfg = json.load(f)
    path = np.genfromtxt(os.path.join(PROJ, cfg["REF_PATH_FILE"]), delimiter=",", skip_header=1)
    gen = ScenarioGenerator(path, **PROFILES[args.profile])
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
                      f"({cfg['REF_PATH_FILE']}); mppi_seed = the MPPI's sampling-noise seed. "
                      f"Written by: {command}"),
            "seed": seed, "profile": args.profile, "mppi_seed": scn["mppi_seed"],
            "obstacles": scn["obstacles"], "roughness": scn["roughness"]})
        print(f"{out}: {len(scn['obstacles'])} obstacles, {len(scn['roughness'])} rough zones")


if __name__ == "__main__":
    main()
