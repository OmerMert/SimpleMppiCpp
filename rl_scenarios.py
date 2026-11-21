"""Random scenarios for the RL environment: obstacles and rough zones along the reference path.

Every episode gets a fresh layout drawn from a seeded generator, so training and test
sets are reproducible and can be kept apart by seed. A scenario produces three things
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
import json
import math
import os

import numpy as np

from roughness import _window

KAPPA_REF = 0.5 * 0.25 * (2.0 * math.pi / 10.0) ** 2   # paper zone, ~0.0493 1/m

# Grid shared by both layers (C++ samples them with the same res / origin)
GRID_RES = 0.5
GRID_MARGIN = 10.0

# Obstacle layer falloff: same exp(-decay * h) shape as the CBF, wider than one cell
OBS_DECAY = 2.0
OBS_INFLUENCE = 2.5

VEHICLE_HALF_W = 0.95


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

    def __init__(self, path, n_obs=(2, 6), r_obs=(0.8, 1.6), edge_gap=(0.2, 1.6),
                 n_rough=(0, 3), R_rough=(6.0, 15.0), A_rough=(0.05, 0.40),
                 wl_rough=(6.0, 14.0), min_spacing=9.0, start_clear=12.0,
                 max_escape=0.7, max_escape_outside=0.25):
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
            h = np.hypot(self.gx - ox, self.gy - oy) - r
            v = np.where(h <= 0.0, 1.0,
                         np.where(h < OBS_INFLUENCE, np.exp(-OBS_DECAY * np.maximum(h, 0.0)), 0.0))
            layer = np.maximum(layer, v)
        return layer

    def roughness_layer(self, zones):
        return kappa_field(self.gx, self.gy, zones) / KAPPA_REF

    def write(self, scenario, out_dir, ref_path_file=None):
        """Writes scenario.json + both layer CSVs for the C++ server; returns the dir."""
        os.makedirs(out_dir, exist_ok=True)
        obs_file = os.path.join(out_dir, "obstacle_layer.csv")
        rough_file = os.path.join(out_dir, "roughness_layer.csv")
        np.savetxt(obs_file, self.obstacle_layer(scenario["obstacles"]), fmt="%.4f", delimiter=",")
        np.savetxt(rough_file, self.roughness_layer(scenario["roughness"]), fmt="%.4f", delimiter=",")
        meta = {"obstacles": scenario["obstacles"],
                "roughness_zones": scenario["roughness"],
                "grid": {"res": GRID_RES, "x_min": self.x_min, "y_min": self.y_min,
                         "rows": self.rows, "cols": self.cols},
                "obstacle_layer_file": obs_file.replace("\\", "/"),
                "roughness_layer_file": rough_file.replace("\\", "/")}
        if ref_path_file:
            meta["ref_path_file"] = ref_path_file
        if "mppi_seed" in scenario:
            meta["mppi_seed"] = int(scenario["mppi_seed"])
        with open(os.path.join(out_dir, "scenario.json"), "w") as f:
            json.dump(meta, f, indent=1)
        return out_dir


def kappa_field(x, y, zones):
    """Vertical-acceleration coefficient kappa [1/m] at points x, y (arrays or scalars).

    Overlapping zones take the maximum (the BeamNG heightmap, roughness.terrain_height,
    adds them up instead).
    """
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    k = np.zeros(np.broadcast(x, y).shape)
    for (cx, cy, R, A, wl) in zones:
        d = np.hypot(x - cx, y - cy)
        w = np.where(d < R, 0.5 * (1.0 + np.cos(np.pi * np.minimum(d, R) / R)), 0.0)
        k = np.maximum(k, 0.5 * A * (2.0 * math.pi / wl) ** 2 * w)
    return k


def kappa_at(x, y, zones):
    """Scalar kappa at one point (reward computation, no array overhead)."""
    best = 0.0
    for (cx, cy, R, A, wl) in zones:
        d = math.hypot(x - cx, y - cy)
        if d < R:
            best = max(best, 0.5 * A * (2.0 * math.pi / wl) ** 2 * _window(d, R))
    return best
