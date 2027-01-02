"""Stall (local-minimum) test cases for the MPPI, run on the kinematic plant (Log/30).

    python stall_test.py                 # every case, plant = the MPPI's own model
    python stall_test.py A_centre --mismatch
    python stall_test.py seed2089 --mismatch   # any layout seed, as the kinematic RL drew it

No simulator and no RL: the C++ MPPI (server mode) drives the kinematic plant of
kinematic_sim.py with the weights of PPO's action 0 (config.json's own), on a hand-made
scenario. Runs are repeatable (seeded MPPI noise), so a fix to the MPPI can be judged on
exactly the same situation. A run ends finished / stuck (< 0.5 m progress in 3 s) /
collision / off-track, as in the RL task. One figure per case goes to Log/.
"""
import argparse
import math
import os

import numpy as np

from kinematic_sim import KinematicSim

PROJ = os.path.dirname(os.path.abspath(__file__))

# Obstacle circles [x, y, r] and roughness zones [x, y, R, A, wavelength] on the oval
# (data/ovalpath.csv: start (0, 0) heading +x; straights y = 0 and y = 30, |x| <= 15).
CASES = {
    # Obstacle right on the path, in the middle of the first straight: the car has to
    # move ~1.95 m sideways (r + half the body width), left or right - two equal ways out.
    # It stopped here (Log/30-34) until the barrier looked at the car's direction too (Log/98).
    "A_centre": {"obstacles": [[10.0, 0.0, 1.0]], "roughness": []},
    # More obstacles that block the path (Log/35, Log/95). Top straight runs from x = +15
    # to -15 at y = 30 heading -x, so its left side is y < 30 (the inside of the oval).
    "A_offset": {"obstacles": [[10.0, 0.5, 1.0]], "roughness": []},     # 0.5 m left: pass right
    "A_bend": {"obstacles": [[30.0, 15.0, 1.0]], "roughness": []},      # apex of the first bend
    "A_double": {"obstacles": [[6.0, 30.0, 1.0], [-6.0, 30.0, 1.0]], "roughness": []},  # same side
    "A_zigzag": {"obstacles": [[6.0, 30.5, 1.0], [-6.0, 29.5, 1.0]], "roughness": []},  # opposite
    # The documented stall of Log/24: RL test seed 2024 exactly as the evaluation drew it
    # (scenario, plant mismatch and MPPI noise all from the seed; run it with --mismatch to
    # match the evaluation). It stops beside an obstacle on the outside of the bend although
    # only 0.08 m of escape is needed.
    "B_seed2024": {"seed": 2024},
    # The same obstacle alone: no other obstacles, no roughness.
    "B_single": {"obstacles": [[16.252, 31.914, 0.936]], "roughness": []},
}


def run_case(name, mismatch=False, seed=0):
    env = KinematicSim(env_id=80, randomize_plant=mismatch)
    try:
        env.record = True
        case = CASES[name] if name in CASES else {"seed": int(name.removeprefix("seed"))}
        if "seed" in case:      # the layout generator's own draw for that seed
            env.reset(seed=case["seed"])
        else:
            env.reset(seed=seed, scenario=dict(case))
        done, info = False, {}
        while not done:
            _, term, trunc, info = env.step()
            done = term or trunc
        return info, np.array(env.trace), env.state, env.path.rows, env.dt, dict(env.scenario)
    finally:
        env.close()


def plot_case(name, info, trace, state, path, dt, scenario, out_png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon

    fig, (ax, ax_v) = plt.subplots(1, 2, figsize=(13, 4.8), gridspec_kw={"width_ratios": [1.6, 1]})
    ax.plot(path[:, 0], path[:, 1], "k--", lw=1, label="referans yol")
    for (zx, zy, R, _, _) in scenario.get("roughness", []):
        ax.add_patch(Circle((zx, zy), R, color="tab:orange", alpha=0.12, lw=0))
    sc = ax.scatter(trace[:, 0], trace[:, 1], c=trace[:, 2], s=4, cmap="viridis", vmin=0, vmax=2.6)
    fig.colorbar(sc, ax=ax, label="hız [m/s]", fraction=0.03)
    obstacles = np.array(scenario["obstacles"], dtype=float).reshape(-1, 3)
    for (ox, oy, r) in obstacles:
        ax.add_patch(Circle((ox, oy), r, color="0.3"))
    x, y, yaw, _ = state                     # body box at the final pose
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(x + bx * c - by * s, y + bx * s + by * c)
               for bx, by in ((2.25, 0.95), (2.25, -0.95), (-2.25, -0.95), (-2.25, 0.95))]
    ax.add_patch(Polygon(corners, closed=True, fill=False, ec="tab:red", lw=1.5, label="son konum"))
    # Zoom on where it ended if it failed, else on the closest approach to an obstacle.
    if info["outcome"] != "finished" or not len(obstacles):
        cx, cy = x, y
    else:
        gap = np.min(np.hypot(trace[:, 0, None] - obstacles[None, :, 0],
                              trace[:, 1, None] - obstacles[None, :, 1]) - obstacles[None, :, 2], axis=1)
        cx, cy = trace[int(np.argmin(gap)), :2]
    ax.set_xlim(cx - 12, cx + 12)
    ax.set_ylim(cy - 6, cy + 6)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend(loc="upper left", fontsize=8)
    ax.set_title(f"{name}: {info['outcome']}, son konum x = {x:.2f} m, "
                 f"en yakın geçiş {info['min_clear']:.2f} m", fontsize=10)

    t = np.arange(len(trace)) * dt
    ax_v.plot(t, trace[:, 2])
    ax_v.set_xlabel("zaman [s]")
    ax_v.set_ylabel("hız [m/s]")
    ax_v.set_title(f"getiri {info['return']:.1f}, süre {info['time']:.1f} s", fontsize=10)
    ax_v.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_png, dpi=120)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description="Stall test cases for the MPPI (kinematic plant)")
    ap.add_argument("cases", nargs="*", default=list(CASES))
    ap.add_argument("--mismatch", action="store_true",
                    help="randomized plant, as in the kinematic RL training (Log/22-24)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--tag", default="", help="suffix for the figure name, e.g. the fix tried")
    args = ap.parse_args()

    for name in args.cases:
        info, trace, state, path, dt, scenario = run_case(name, args.mismatch, args.seed)
        x, y, yaw, v = state
        print(f"{name:10s} {info['outcome']:9s} return {info['return']:7.2f}  time {info['time']:6.1f} s  "
              f"final ({x:6.2f}, {y:5.2f}) v {v:.2f}  min clearance {info['min_clear']:.3f} m  "
              f"solve {info.get('solve_ms_median', float('nan')):.1f} ms")
        tag = ("_" + args.tag if args.tag else "") + ("_mismatch" if args.mismatch else "")
        out = os.path.join(PROJ, "Log", f"30_{name}{tag}.png")
        plot_case(name, info, trace, state, path, dt, scenario, out)
        print(f"           figure -> {os.path.relpath(out, PROJ)}")


if __name__ == "__main__":
    main()
