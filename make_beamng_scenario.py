"""Builds the MPPI layers of the BeamNG RL scenario from its master file (beamng-rl, Log/26).

    python beamng_bridge.py          # runs this first, then drives: realtime, rough ground
    python make_beamng_scenario.py   # only to look at preview.png without starting BeamNG

Everything is set in the project config.json. Its OBSTACLES_FILE (data/beamng_rl/scenario.json)
is the master: obstacle circles [x, y, r] and roughness zones [x, y, R, A, wavelength],
metres, MPPI frame, edited by hand. Built from it here:
  OBSTACLE_COSTMAP_FILE  RL obstacle layer: 1 inside, exp(-2 h) out to 2.5 m
  ROUGHNESS_FILE         RL roughness layer: kappa / kappa_ref (rl_scenarios.py)
  preview.png            layout picture, next to the master
The MPPI weighs the two layers with OBSTACLE_COSTMAP_WEIGHT and ROUGHNESS_COST_WEIGHT and
reads the obstacles straight from the master (CBF + hard collision check); the bridge
builds the BeamNG obstacles and heightmap from the master. Only the MPPI reads the CSVs.
"""
import json
import math
import os

import numpy as np

from rl_scenarios import GRID_MARGIN, GRID_RES, KAPPA_REF, ScenarioGenerator

PROJ = os.path.dirname(os.path.abspath(__file__))


def load_config():
    with open(os.path.join(PROJ, "config.json"), "r") as f:
        return json.load(f)


def master_path(cfg=None):
    cfg = cfg or load_config()
    return os.path.join(PROJ, cfg["OBSTACLES_FILE"])


def read_master(path=None):
    """The master scenario.json -> (obstacles, zones), checked."""
    path = path or master_path()
    with open(path, "r", encoding="utf-8") as f:
        m = json.load(f)
    if not isinstance(m, dict):
        raise SystemExit(f"{path}: expected the scenario master (an object with 'obstacles' "
                         "and 'roughness_zones'), got a plain list")
    obstacles = [[float(v) for v in o] for o in m.get("obstacles", [])]
    zones = [[float(v) for v in z] for z in m.get("roughness_zones", [])]
    bad = [o for o in obstacles if len(o) != 3]
    if bad:
        raise SystemExit(f"{path}: obstacles must be [x, y, r] circles, got {bad}")
    bad = [z for z in zones if len(z) != 5]
    if bad:
        raise SystemExit(f"{path}: roughness_zones must be [x, y, R, A, wavelength], got {bad}")
    return obstacles, zones


def save_preview(path, obstacles, rough, gen, title, filepath):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle

    ext = [gen.x_min, gen.x_min + gen.cols * GRID_RES, gen.y_min, gen.y_min + gen.rows * GRID_RES]
    fig, ax = plt.subplots(figsize=(9, 5.5))
    im = ax.imshow(rough, origin="lower", extent=ext, cmap="Oranges", vmin=0.0)
    ax.plot(path[:, 0], path[:, 1], "k--", lw=1, label="referans yol")
    ax.annotate("", xy=(path[8, 0], path[8, 1]), xytext=(path[0, 0], path[0, 1]),
                arrowprops=dict(arrowstyle="->", color="tab:green", lw=2))
    for (x, y, r) in obstacles:
        ax.add_patch(Circle((x, y), r, color="0.25"))
    fig.colorbar(im, ax=ax, label="engebe katmanı  ρ = κ / κ_ref")
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(title, fontsize=10)
    ax.legend(loc="upper right", fontsize=8)
    fig.savefig(filepath, dpi=120, bbox_inches="tight")
    plt.close(fig)


def build():
    """Master -> the two CSV layers and preview.png, at the places config.json names."""
    cfg = load_config()
    # The C++ samples the layers with config's grid; they are rasterized on the RL grid.
    if cfg.get("GRID_RESOLUTION") != GRID_RES or cfg.get("GRID_MARGIN") != GRID_MARGIN:
        raise SystemExit(f"config.json GRID_RESOLUTION / GRID_MARGIN must be {GRID_RES} / "
                         f"{GRID_MARGIN} (rl_scenarios.py), got {cfg.get('GRID_RESOLUTION')} / "
                         f"{cfg.get('GRID_MARGIN')}: the layers would be misaligned.")
    master = master_path(cfg)
    obstacles, zones = read_master(master)
    path = np.genfromtxt(os.path.join(PROJ, cfg["REF_PATH_FILE"]), delimiter=",", skip_header=1)
    gen = ScenarioGenerator(path)

    rough = gen.roughness_layer(zones)
    for key, layer in (("OBSTACLE_COSTMAP_FILE", gen.obstacle_layer(obstacles)),
                       ("ROUGHNESS_FILE", rough)):
        out = os.path.join(PROJ, cfg[key])
        os.makedirs(os.path.dirname(out), exist_ok=True)
        np.savetxt(out, layer, fmt="%.4f", delimiter=",")

    rel = os.path.relpath(master, PROJ).replace("\\", "/")
    save_preview(path, obstacles, rough, gen,
                 f"{rel}: {len(obstacles)} engel, {len(zones)} engebe bölgesi",
                 os.path.join(os.path.dirname(master), "preview.png"))

    print(f"[Scenario] {rel}: {len(obstacles)} obstacles, {len(zones)} roughness zones "
          f"(layers and preview.png rebuilt)")
    for (x, y, r) in obstacles:
        print(f"    obstacle ({x:7.2f}, {y:6.2f})  r = {r:.2f} m")
    for (x, y, R, A, wl) in zones:
        rho = 0.5 * A * (2.0 * math.pi / wl) ** 2 / KAPPA_REF
        print(f"    rough    ({x:7.2f}, {y:6.2f})  R = {R:5.2f} m  A = {A:.2f} m  "
              f"lambda = {wl:5.2f} m  peak rho = {rho:.2f}")
    print(f"    MPPI: CBF on, w_obs = {cfg.get('OBSTACLE_COSTMAP_WEIGHT', 0):g}, "
          f"w_rough = {cfg.get('ROUGHNESS_COST_WEIGHT', 0):g} (config.json)")


if __name__ == "__main__":
    build()
