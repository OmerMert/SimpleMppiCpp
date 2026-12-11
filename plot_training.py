"""plot_training.py - how a BeamNG training went, round by round (train_beamng.py's run).

Reads rl_runs/<name>/episodes_beamng.csv (one row per episode) and the run's rl_config.json,
and draws, per round (300 s of driving by all 8 cars):
  (a) the return of the laps that ended (as PPO gets it, before VecNormalize's scaling),
  (b) how the laps ended: finished, or failed (collision, stuck, off the track),
  (c), (d) the weights the policy picked (mean over its decisions), with the start and the
      ends of the action range,
  (e) the control rate (in real time a slower machine costs return, Log/44).
The last round is left out: the training ended in it (or is still running).

Usage:   python plot_training.py rl_runs/beamng_ppo [--out training.png]
         (default output: training.png in the run folder; a table per round on stdout)
Until Log/56 this plotted the kinematic trainings' Monitor files (removed in Log/52).
"""
import argparse
import collections
import csv
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from rl_scenarios import LAYER_REFERENCE

BLUE, ORANGE, GREY = "#257de0", "#f47230", "#8a8a8a"     # categorical slots 1, 2; reference lines
INK, INK2 = "#191919", "#666666"
FAIL = ("collision", "off_track", "stuck")


def load(run_dir):
    rows = list(csv.DictReader(open(os.path.join(run_dir, "episodes_beamng.csv"))))
    by = collections.defaultdict(list)
    for r in rows:
        by[int(r["round"])].append(r)
    rounds = sorted(by)
    return by, (rounds[:-1] if len(rounds) > 1 else rounds)


def weight_range(run_dir):
    """Start weights and the ends of the action range, from the run's settings copy."""
    cfg = json.load(open(os.path.join(run_dir, "rl_config.json"), encoding="utf-8"))
    a, span = cfg["action"], float(cfg["action"]["span_decades"])
    centre = (float(a["base_w_obs"]) / LAYER_REFERENCE["obstacle"],
              float(a["base_w_rough"]) / LAYER_REFERENCE["roughness"])
    start = cfg["train"].get("init_action", [0.0, 0.0])
    return [dict(start=c * 10 ** (span * s), lo=c * 10 ** -span, hi=c * 10 ** span)
            for c, s in zip(centre, start)]


def per_round(by, rounds):
    out = []
    for k in rounds:
        rs = by[k]
        ended = [r for r in rs if r["outcome"] != "round_end"]      # whole laps or failures
        d = np.array([float(r["decisions"]) for r in rs])
        wmean = lambda key: float(np.exp((d * np.log([float(r[key]) for r in rs])).sum() / d.sum()))
        out.append(dict(
            round=k, laps=len(ended),
            ret=np.mean([float(r["return"]) for r in ended]) if ended else np.nan,
            finished=100.0 * np.mean([r["outcome"] == "finished" for r in ended]) if ended else np.nan,
            failed=100.0 * np.mean([r["outcome"] in FAIL for r in ended]) if ended else np.nan,
            w_obs=wmean("w_obs_mean"), w_rough=wmean("w_rough_mean"),
            hz=float((d * np.array([float(r["hz"]) for r in rs])).sum() / d.sum())))
    return out


def style(ax, title):
    ax.set_title(title, loc="left", fontsize=10, color=INK)
    ax.grid(True, color="#e6e6e6", linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color("#bdbdbd")
    ax.tick_params(colors=INK2, labelsize=8)


def plot(run_dir, out):
    by, rounds = load(run_dir)
    pr = per_round(by, rounds)
    rng = weight_range(run_dir)
    x = [p["round"] for p in pr]
    line = dict(linewidth=2, marker="o", markersize=4)
    fig, axs = plt.subplots(5, 1, figsize=(7.5, 11), sharex=True)
    name = os.path.basename(os.path.normpath(run_dir))
    fig.suptitle(f"{name}: training round by round (one round = 300 s, 8 cars)",
                 x=0.02, ha="left", fontsize=11, color=INK)

    style(axs[0], "(a) return per lap that ended (as PPO gets it)")
    axs[0].plot(x, [p["ret"] for p in pr], color=BLUE, **line)

    style(axs[1], "(b) how the laps ended [%]")
    axs[1].plot(x, [p["finished"] for p in pr], color=BLUE, label="finished", **line)
    axs[1].plot(x, [p["failed"] for p in pr], color=ORANGE, label="failed (collision, stuck, off track)", **line)
    axs[1].set_ylim(-5, 105)
    axs[1].legend(frameon=False, fontsize=8, labelcolor=INK2, loc="center right")

    for ax, key, title, r in ((axs[2], "w_obs", "(c) obstacle weight w_obs (log scale)", rng[0]),
                              (axs[3], "w_rough", "(d) roughness weight w_rough (log scale)", rng[1])):
        style(ax, title)
        ax.set_yscale("log")
        ax.plot(x, [p[key] for p in pr], color=BLUE, **line)
        num = lambda v: f"{v:.0f}" if v >= 100 else f"{v:.3g}"
        for y, txt, ls in ((r["start"], f"start {num(r['start'])}", "--"),
                           (r["lo"], f"range end {num(r['lo'])}", ":"),
                           (r["hi"], f"range end {num(r['hi'])}", ":")):
            ax.axhline(y, color=GREY, linewidth=1, linestyle=ls)
            ax.annotate(txt, (1.0, y), xycoords=("axes fraction", "data"), xytext=(4, 0),
                        textcoords="offset points", va="center", fontsize=7, color=INK2)
        ax.set_ylim(r["lo"] / 1.4, r["hi"] * 1.4)

    style(axs[4], "(e) control rate [Hz] (25 = full rate)")
    axs[4].plot(x, [p["hz"] for p in pr], color=BLUE, **line)
    axs[4].set_xlabel("round", color=INK2, fontsize=9)
    fig.tight_layout(rect=(0, 0, 0.9, 0.97))
    fig.savefig(out, dpi=130)
    print(f"{'round':>5} {'laps':>4} {'return':>7} {'finished':>8} {'failed':>6} "
          f"{'w_obs':>7} {'w_rough':>7} {'Hz':>5}")
    for p in pr:
        print(f"{p['round']:5d} {p['laps']:4d} {p['ret']:7.2f} {p['finished']:7.0f}% "
              f"{p['failed']:5.0f}% {p['w_obs']:7.1f} {p['w_rough']:7.3f} {p['hz']:5.1f}")
    print(f"-> {out}")


def main():
    ap = argparse.ArgumentParser(description="Training curves of a BeamNG run (train_beamng.py).")
    ap.add_argument("run_dir", help="rl_runs/<name>")
    ap.add_argument("--out", help="PNG file (default: training.png in the run folder)")
    args = ap.parse_args()
    plot(args.run_dir, args.out or os.path.join(args.run_dir, "training.png"))


if __name__ == "__main__":
    main()
