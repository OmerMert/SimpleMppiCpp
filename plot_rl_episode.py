"""Drives one scenario seed with given strategies and plots the layers and trajectories.

Usage:
  python plot_rl_episode.py --seed 1003 --fixed 10 1 --fixed 100 0.3 --model rl_runs/ppo_pilot/final.zip
  python plot_rl_episode.py --seed 1003 --fixed 10 1 --out Log/22_ornek_senaryo.png
"""
import argparse

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle

from mppi_gym_env import MPPICostMapEnv


def drive(env, seed, weights=None, model=None):
    env.record = True
    env.fixed_weights = weights
    obs, info = env.reset(seed=seed)
    done = False
    while not done:
        a = model.predict(obs, deterministic=True)[0] if model else np.zeros(2)
        obs, _, term, trunc, step_info = env.step(a)
        done = term or trunc
    tr = np.array(env.trace)
    return dict(x=tr[:, 0], y=tr[:, 1], v=tr[:, 2], w_obs=tr[:, 3], w_rough=tr[:, 4],
                stats=step_info["episode_stats"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--fixed", nargs=2, type=float, action="append", default=[])
    ap.add_argument("--model")
    ap.add_argument("--action-mode", default="residual")
    ap.add_argument("--out", default="rl_runs/episode.png")
    args = ap.parse_args()

    env = MPPICostMapEnv(env_id=90, action_mode=args.action_mode)
    runs = []
    try:
        for wo, wr in args.fixed:
            runs.append((f"sabit {wo:g}/{wr:g}", drive(env, args.seed, weights=(wo, wr))))
        if args.model:
            from stable_baselines3 import PPO
            runs.append(("PPO", drive(env, args.seed, model=PPO.load(args.model, device="cpu"))))
        g, scn = env.gen, env.scenario
        rough = g.roughness_layer(scn["roughness"])
    finally:
        env.close()

    fig, axes = plt.subplots(1, 2, figsize=(14, 5.6), gridspec_kw=dict(width_ratios=[1.6, 1]))
    ax = axes[0]
    ext = [g.x_min, g.x_min + g.cols * 0.5, g.y_min, g.y_min + g.rows * 0.5]
    im = ax.imshow(rough, origin="lower", extent=ext, cmap="Oranges", vmin=0, vmax=max(1.0, rough.max()))
    fig.colorbar(im, ax=ax, fraction=0.035, pad=0.02, label="engebe katmanı (κ / κ_ref)")
    ax.plot(env.path[:, 0], env.path[:, 1], "k--", lw=1, label="referans yol")
    for (ox, oy, r) in scn["obstacles"]:
        ax.add_patch(Circle((ox, oy), r, color="0.35"))
    colors = ["tab:blue", "tab:green", "tab:purple", "tab:red"]
    for (name, run), c in zip(runs, colors):
        st = run["stats"]
        ax.plot(run["x"], run["y"], color=c, lw=1.6,
                label=f"{name}: {st['outcome']}, getiri {st['return']:.1f}")
    ax.set_aspect("equal"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    ax.set_title(f"Senaryo {args.seed}")
    ax.legend(loc="upper center", fontsize=8, ncol=2, bbox_to_anchor=(0.5, -0.12))

    ax = axes[1]
    for (name, run), c in zip(runs, colors):
        t = np.arange(len(run["v"])) * env.dt
        ax.plot(t, run["v"], color=c, lw=1.2, label=f"{name} hız")
    ax.set_xlabel("zaman [s]"); ax.set_ylabel("hız [m/s]")
    ax2 = ax.twinx()
    for (name, run), c in zip(runs, colors):
        t = np.arange(len(run["w_rough"])) * env.dt
        ax2.plot(t, run["w_rough"], color=c, lw=0.8, ls=":")
    ax2.set_yscale("log"); ax2.set_ylabel("w_engebe (noktalı)")
    ax.legend(fontsize=8, loc="lower left")
    fig.tight_layout()
    fig.savefig(args.out, dpi=140)
    print(f"-> {args.out}")
    for name, run in runs:
        print(name, {k: (round(v, 3) if isinstance(v, float) else v) for k, v in run["stats"].items()})


if __name__ == "__main__":
    main()
