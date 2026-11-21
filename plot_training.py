"""Learning curve of a training run from its Monitor CSVs (one row per episode).

Usage:
  python plot_training.py rl_runs/ppo_pilot --baseline 101.2 --out Log/22_ogrenme_egrisi.png
"""
import argparse
import glob
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


def load(run_dir):
    frames = []
    for f in glob.glob(os.path.join(run_dir, "monitor_*.monitor.csv")):
        frames.append(pd.read_csv(f, skiprows=1))
    df = pd.concat(frames).sort_values("t").reset_index(drop=True)
    df["decisions"] = df["l"].cumsum()
    return df


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--baseline", type=float, help="mean return of the best constant weights")
    ap.add_argument("--window", type=int, default=100)
    ap.add_argument("--out")
    args = ap.parse_args()

    df = load(args.run_dir)
    w = args.window
    roll = lambda s: s.rolling(w, min_periods=max(5, w // 5)).mean()
    fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
    axes[0].plot(df["decisions"], df["r"], ".", ms=2, color="0.75")
    axes[0].plot(df["decisions"], roll(df["r"]), color="tab:blue", label=f"PPO ({w} bölüm ort.)")
    if args.baseline is not None:
        axes[0].axhline(args.baseline, color="tab:red", ls="--", label="en iyi sabit ağırlık")
    axes[0].set_ylabel("bölüm getirisi"); axes[0].legend(fontsize=8)
    axes[0].set_ylim(np.percentile(df["r"], 2) - 5, df["r"].max() + 5)
    axes[1].plot(df["decisions"], 100 * roll((df["outcome"] == "finished").astype(float)), color="tab:green")
    axes[1].set_ylabel("tamamlama [%]")
    axes[2].plot(df["decisions"], roll(df["w_obs_mean"]), color="tab:purple", label="w_engel")
    axes[2].set_yscale("log")
    ax2 = axes[2].twinx()
    ax2.plot(df["decisions"], roll(df["w_rough_mean"]), color="tab:orange", label="w_engebe")
    ax2.set_yscale("log")
    axes[2].set_ylabel("w_engel (mor)"); ax2.set_ylabel("w_engebe (turuncu)")
    axes[2].set_xlabel("karar sayısı (0.5 s)")
    fig.tight_layout()
    out = args.out or os.path.join(args.run_dir, "learning_curve.png")
    fig.savefig(out, dpi=140)
    last = df.tail(w)
    print(f"{len(df)} episodes; last {len(last)}: return {last['r'].mean():.2f}, "
          f"finish {100 * (last['outcome'] == 'finished').mean():.0f}%, "
          f"w_obs {last['w_obs_mean'].mean():.1f}, w_rough {last['w_rough_mean'].mean():.2f} -> {out}")


if __name__ == "__main__":
    main()
