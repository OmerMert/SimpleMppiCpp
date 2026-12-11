"""Scenarios along the reference path: obstacles and rough zones, their cost layers, track files.

A layout is drawn from a seeded generator, so it is reproducible from its seed. Since
Log/52 the RL training and evaluation drive TRACK FILES (data/beamng_rl/tracks/, written
from generator seeds by `python rl_scenarios.py --seed N` or `--seed a:b --out <folder>`).
Since Log/57 the training draws from a folder of them (tracks/train, 100 tracks) and the
evaluation tests on another folder it never saw (tracks/test, 20 tracks); load_tracks reads
a folder. The generator itself serves the track files, the stall tests' seeded cases and
the older experiments (Log/22-50 drew a new layout per episode or round). A scenario produces three things
from ONE description (make_beamng_scenario.py does the same for the BeamNG master):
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
        "min_spacing": 9.0, "start_clear": 12.0, "max_escape": 0.7, "max_escape_outside": 0.25}

# Named changes to the defaults. genis = wider terrain: always 1-3 rough zones, bumps up to
# 0.5 m high and down to 5 m long (Log/42); track 2014 and the BeamNG runs use it.
PROFILES = {"default": {},
            "genis": {"n_rough": (1, 3), "A_rough": (0.05, 0.5), "wl_rough": (5.0, 14.0)}}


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
                 max_escape=_GEN["max_escape"], max_escape_outside=_GEN["max_escape_outside"]):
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
        """One random scenario: {'obstacles': [[x,y,r]], 'roughness': [[x,y,R,A,wl]]}."""
        obstacles = []
        n = int(rng.integers(self.n_obs[0], self.n_obs[1] + 1))
        s_free = (self.start_clear, self.length - 6.0)
        taken = []
        for _ in range(200):
            if len(obstacles) >= n:
                break
            s = rng.uniform(*s_free)
            if any(abs(s - t) < self.min_spacing for t in taken):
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
            taken.append(s)

        rough = []
        for _ in range(int(rng.integers(self.n_rough[0], self.n_rough[1] + 1))):
            s = rng.uniform(0.0, self.length)
            x, y = self._point_at(s, rng.uniform(-3.0, 3.0))
            rough.append([round(x, 3), round(y, 3),
                          round(rng.uniform(*self.R_rough), 3),
                          round(rng.uniform(*self.A_rough), 3),
                          round(rng.uniform(*self.wl_rough), 3)])
        return {"obstacles": obstacles, "roughness": rough}

    # --- layers -------------------------------------------------------------------------
    def obstacle_layer(self, obstacles):
        layer = np.zeros((self.rows, self.cols))
        for (ox, oy, r) in obstacles:
            layer = np.maximum(layer, obstacle_value(np.hypot(self.gx - ox, self.gy - oy) - r))
        return layer

    def roughness_layer(self, zones):
        return roughness_value(self.gx, self.gy, zones)

    def write(self, scenario, out_dir, ref_path_file=None):
        """Writes scenario.json + both layer CSVs for the C++ server; returns the dir."""
        os.makedirs(out_dir, exist_ok=True)
        obs_file = os.path.join(out_dir, "obstacle_layer.csv")
        rough_file = os.path.join(out_dir, "roughness_layer.csv")
        # 4 decimals suit today's layer scale (0..1, rho up to ~8): rounding <= 0.1 %. A layer
        # written on a much smaller scale (e.g. raw kappa, ~0.05) loses up to ~2 % to it;
        # give it more decimals then (Log/55).
        np.savetxt(obs_file, self.obstacle_layer(scenario["obstacles"]), fmt="%.4f", delimiter=",")
        np.savetxt(rough_file, self.roughness_layer(scenario["roughness"]), fmt="%.4f", delimiter=",")
        meta = {"obstacles": scenario["obstacles"],
                "roughness_zones": scenario["roughness"],
                "grid": {"res": GRID_RES, "x_min": self.x_min, "y_min": self.y_min,
                         "rows": self.rows, "cols": self.cols},
                "obstacle_layer_file": obs_file.replace("\\", "/"),
                "roughness_layer_file": rough_file.replace("\\", "/"),
                # The layer value of the reference situation, i.e. the scale the layer
                # weights refer to (LAYER_REFERENCE below). The C++ ignores it.
                "layer_reference": dict(LAYER_REFERENCE)}
        if ref_path_file:
            meta["ref_path_file"] = ref_path_file
        if "mppi_seed" in scenario:
            meta["mppi_seed"] = int(scenario["mppi_seed"])
        with open(os.path.join(out_dir, "scenario.json"), "w") as f:
            json.dump(meta, f, indent=1)
        return out_dir


def kappa_field(x, y, zones):
    """Vertical-acceleration coefficient kappa [1/m] at points x, y (arrays or scalars).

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
        k = k + 0.5 * A * (2.0 * math.pi / wl) ** 2 * w
    return k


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
LAYER_REFERENCE = {"obstacle": float(obstacle_value(np.array(0.0))),
                   "roughness": float(roughness_value(0.0, 0.0, [REFERENCE_ZONE]))}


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
    in TRACK_DIR ("t2014"), or a layout seed (2014 -> TRACK_DIR/t2014.json: Log/50's run
    recorded its track as the seed)."""
    if isinstance(track, (int, np.integer)) or str(track).isdigit():
        return os.path.join(TRACK_DIR, f"t{int(track)}.json")
    path = track if os.path.isabs(track) else os.path.join(PROJ, track)
    named = os.path.join(TRACK_DIR, f"{track}.json")
    return named if not os.path.exists(path) and os.path.exists(named) else path


def load_track(track):
    """The track file (see track_path) as a dict: name, obstacles [[x, y, r]], roughness
    [[x, y, R, A, wavelength]], mppi_seed (the MPPI's sampling-noise seed), file."""
    path = track_path(track)
    if not os.path.exists(path):
        raise FileNotFoundError(f"no track file {path}; write one from a layout seed with "
                                f"python rl_scenarios.py --seed N [--profile genis]")
    with open(path, encoding="utf-8") as f:
        t = json.load(f)
    t.setdefault("name", os.path.splitext(os.path.basename(path))[0])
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
        if k in ("obstacles", "roughness") and v:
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
