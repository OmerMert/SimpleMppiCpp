"""The bridge's scenario from its master file (beamng-rl, Log/26).

    python beamng_bridge.py          # builds it into the run's folder, then drives
    python make_beamng_scenario.py   # only to look at preview.png without starting BeamNG

config.json's OBSTACLES_FILE (data/beamng_rl/scenario.json) is the master: obstacle circles
[x, y, r] and roughness zones [x, y, R, A, wavelength], metres, MPPI frame, edited by hand.
build() writes from it the folder MppiCpp.exe loads: the obstacles and the elevation map
(rl_scenarios.ScenarioGenerator.write, as for the RL tracks). preview.png, next to the master,
shows both. The bridge puts the same obstacles and the same ground into BeamNG.
"""
import json
import math
import os

import numpy as np

from rl_scenarios import KAPPA_REF, TER_RES, ScenarioGenerator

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


def save_preview(path, obstacles, ground, title, filepath):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap
    from matplotlib.patches import Circle

    h, x_min, y_min = ground                       # heights at the grid's corners
    ext = [x_min - TER_RES / 2, x_min + (h.shape[1] - 0.5) * TER_RES,
           y_min - TER_RES / 2, y_min + (h.shape[0] - 0.5) * TER_RES]
    top = max(0.05, float(np.abs(h).max()))
    low_high = LinearSegmentedColormap.from_list("h", ["#2a78d6", "#f7f6f3", "#c98500"])
    fig, ax = plt.subplots(figsize=(9, 5.5))
    im = ax.imshow(h, origin="lower", extent=ext, cmap=low_high, vmin=-top, vmax=top)
    ax.plot(path[:, 0], path[:, 1], "k--", lw=1, label="referans yol")
    ax.annotate("", xy=(path[8, 0], path[8, 1]), xytext=(path[0, 0], path[0, 1]),
                arrowprops=dict(arrowstyle="->", color="tab:green", lw=2))
    for (x, y, r) in obstacles:
        ax.add_patch(Circle((x, y), r, color="0.25"))
    fig.colorbar(im, ax=ax, label="zemin yüksekliği [m]")
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(title, fontsize=10)
    ax.legend(loc="upper right", fontsize=8)
    fig.savefig(filepath, dpi=120, bbox_inches="tight")
    plt.close(fig)


def build(out_dir=None, flat=False):
    """Master -> preview.png and, with out_dir, the folder for MppiCpp.exe: scenario.json and the
    elevation map. flat: without the roughness zones (the bridge's MPPI_ROUGH=0). Returns the
    obstacles and the zones it used."""
    cfg = load_config()
    master = master_path(cfg)
    obstacles, zones = read_master(master)
    if flat:
        zones = []
    path = np.genfromtxt(os.path.join(PROJ, cfg["REF_PATH_FILE"]), delimiter=",", skip_header=1)
    gen = ScenarioGenerator(path)
    if out_dir:
        gen.write({"obstacles": obstacles, "roughness": zones}, out_dir)

    rel = os.path.relpath(master, PROJ).replace("\\", "/")
    save_preview(path, obstacles, gen.ground_map(zones),
                 f"{rel}: {len(obstacles)} engel, {len(zones)} engebe bölgesi",
                 os.path.join(os.path.dirname(master), "preview.png"))

    print(f"[Scenario] {rel}: {len(obstacles)} obstacles, {len(zones)} roughness zones "
          "(preview.png redrawn)")
    for (x, y, r) in obstacles:
        print(f"    obstacle ({x:7.2f}, {y:6.2f})  r = {r:.2f} m")
    for (x, y, R, A, wl) in zones:
        rho = 0.5 * A * (2.0 * math.pi / wl) ** 2 / KAPPA_REF
        print(f"    rough    ({x:7.2f}, {y:6.2f})  R = {R:5.2f} m  A = {A:.2f} m  "
              f"lambda = {wl:5.2f} m  peak rho = {rho:.2f}")
    return obstacles, zones


if __name__ == "__main__":
    build()
