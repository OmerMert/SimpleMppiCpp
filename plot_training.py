"""plot_training.py - how a BeamNG training went, round by round (train_beamng.py's run).

Reads rl_runs/<name>/episodes_beamng.csv (one row per episode) and the run's rl_config.json,
and draws, per round (300 s of driving by all 8 cars):
  (a) the return of the laps that ended (as PPO gets it, before VecNormalize's scaling),
  (b) how the laps ended: finished, or failed (collision, stuck, off the track),
  (c) the two layer weights and (d) the three tracking weights (Log/60) the policy picked
      (geometric mean over its decisions), each per its centre, with the ends of the range;
      runs before Log/60 have only the obstacle and roughness weights (in (c)),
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


def weight_names(by):
    """The weights the run's episodes logged: step, rough, position, yaw, speed (Log/60), or
    obs, rough before."""
    first = next(iter(by.values()))[0]
    return [c[2:-5] for c in first if c.startswith("w_") and c.endswith("_mean")]


def weight_info(run_dir, names):
    """Per weight: its centre and the ends of its action range per centre, from the run's
    settings copy; the tracking weights' centre is config.json stage_cost_weight (Log/60)."""
    cfg = json.load(open(os.path.join(run_dir, "rl_config.json"), encoding="utf-8"))
    a = cfg["action"]
    span = float(a["span_decades"])
    if "base_w_obs" in a:                    # before Log/60: obstacle and roughness layer
        centre = [float(a["base_w_obs"]) / LAYER_REFERENCE["obstacle"],
                  float(a["base_w_rough"]) / LAYER_REFERENCE["roughness"]]
        down = up = [span, span]
    else:
        here = os.path.dirname(os.path.abspath(__file__))
        sw = json.load(open(os.path.join(here, "config.json")))["stage_cost_weight"]
        centre = [float(a["base_w_step"]) / LAYER_REFERENCE["step"],
                  float(a["base_w_rough"]) / LAYER_REFERENCE["roughness"],
                  float(sw[0]), float(sw[2]), float(sw[3])]
        dn, upd = float(a["tracking_decades_down"]), float(a["tracking_decades_up"])
        down, up = [span, span, dn, dn, dn], [span, span, upd, upd, upd]
    return {n: dict(centre=centre[j], lo=10.0 ** -down[j], hi=10.0 ** up[j])
            for j, n in enumerate(names)}


def per_round(by, rounds, names):
    out = []
    for k in rounds:
        rs = by[k]
        ended = [r for r in rs if r["outcome"] != "round_end"]      # whole laps or failures
        d = np.array([float(r["decisions"]) for r in rs])
        wmean = lambda key: float(np.exp((d * np.log([float(r[key]) for r in rs])).sum() / d.sum()))
        # The control rate leaves out episodes shorter than 1 s: one cut by the round's end
        # right after its restart has time ~0 and an absurd rate (1e9 Hz in Log/64).
        timed = [r for r in rs if float(r["time"]) >= 1.0] or rs
        d_hz = np.array([float(r["decisions"]) for r in timed])
        out.append(dict(
            round=k, laps=len(ended),
            ret=np.mean([float(r["return"]) for r in ended]) if ended else np.nan,
            finished=100.0 * np.mean([r["outcome"] == "finished" for r in ended]) if ended else np.nan,
            failed=100.0 * np.mean([r["outcome"] in FAIL for r in ended]) if ended else np.nan,
            **{f"w_{n}": wmean(f"w_{n}_mean") for n in names},
            hz=float((d_hz * np.array([float(r["hz"]) for r in timed])).sum() / d_hz.sum())))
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
    names = weight_names(by)
    pr = per_round(by, rounds, names)
    info = weight_info(run_dir, names)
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

    colours = [BLUE, ORANGE, "#2a9d8f"]
    groups = ((axs[2], names[:2], "(c) layer weights per their centre (log scale)"),
              (axs[3], names[2:], "(d) tracking weights per their centre (log scale)"))
    for ax, group, title in groups:
        style(ax, title)
        if not group:
            ax.text(0.5, 0.5, "not set by this run (before Log/60)", transform=ax.transAxes,
                    ha="center", va="center", color=INK2, fontsize=9)
            continue
        ax.set_yscale("log")
        for j, n in enumerate(group):
            c = info[n]["centre"]
            ax.plot(x, [p[f"w_{n}"] / c for p in pr], color=colours[j % len(colours)],
                    label=f"{n} (centre {c:g})", **line)
        lo, hi = min(info[n]["lo"] for n in group), max(info[n]["hi"] for n in group)
        for y, txt, ls in ((1.0, "centre", "--"), (lo, f"range end x{lo:g}", ":"),
                           (hi, f"range end x{hi:g}", ":")):
            ax.axhline(y, color=GREY, linewidth=1, linestyle=ls)
            ax.annotate(txt, (1.0, y), xycoords=("axes fraction", "data"), xytext=(4, 0),
                        textcoords="offset points", va="center", fontsize=7, color=INK2)
        ax.set_ylim(lo / 1.4, hi * 1.4)
        ax.legend(frameon=False, fontsize=8, labelcolor=INK2, loc="lower left", ncol=len(group))

    style(axs[4], "(e) control rate [Hz] (25 = full rate)")
    axs[4].plot(x, [p["hz"] for p in pr], color=BLUE, **line)
    axs[4].set_xlabel("round", color=INK2, fontsize=9)
    fig.tight_layout(rect=(0, 0, 0.9, 0.97))
    fig.savefig(out, dpi=130)
    print(f"{'round':>5} {'laps':>4} {'return':>7} {'finished':>8} {'failed':>6} "
          + " ".join(f"{n:>8}" for n in names) + f" {'Hz':>5}")
    for p in pr:
        print(f"{p['round']:5d} {p['laps']:4d} {p['ret']:7.2f} {p['finished']:7.0f}% "
              f"{p['failed']:5.0f}% " + " ".join(f"{p[f'w_{n}']:8.3g}" for n in names)
              + f" {p['hz']:5.1f}")
    print(f"-> {out}")


def main():
    ap = argparse.ArgumentParser(description="Training curves of a BeamNG run (train_beamng.py).")
    ap.add_argument("run_dir", help="rl_runs/<name>")
    ap.add_argument("--out", help="PNG file (default: training.png in the run folder)")
    args = ap.parse_args()
    plot(args.run_dir, args.out or os.path.join(args.run_dir, "training.png"))


if __name__ == "__main__":
    main()
