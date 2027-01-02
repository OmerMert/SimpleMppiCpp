"""plot_training.py - how a BeamNG training went, round by round (train_beamng.py's run).

Reads rl_runs/<name>/episodes_beamng.csv (one row per episode) and the run's rl_config.json,
and draws, per round (train.round_s of driving by all 8 cars; tracks on several levels: the
rounds take the levels in turn, and every level gets a column of its own, Log/91):
  (a) the return of the laps that ended (as PPO gets it, before VecNormalize's scaling),
  (b) how the laps ended: finished, or failed (collision, stuck, off the track),
  (c) the vibration and slope weights and (d) the three tracking weights the policy picked
      (geometric mean over the drives), each per its centre, with the ends of the range. Older
      runs: in (c) also the obstacles' barrier (Log/79-93), no slope before Log/92, until Log/77
      the weights of the two cost layers; before Log/60 only those,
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

BLUE, ORANGE, TEAL, GREY = "#257de0", "#f47230", "#2a9d8f", "#8a8a8a"     # GREY: reference lines
COLOUR = {"vibration": ORANGE, "rough": ORANGE, "slope": TEAL, "yaw": ORANGE, "speed": TEAL}
INK, INK2 = "#191919", "#666666"
FAIL = ("collision", "off_track", "stuck")


def load(run_dir):
    rows = list(csv.DictReader(open(os.path.join(run_dir, "episodes_beamng.csv"))))
    by = collections.defaultdict(list)
    for r in rows:
        by[int(r["round"])].append(r)
    rounds = sorted(by)
    return by, (rounds[:-1] if len(rounds) > 1 else rounds)


def by_level(by, rounds):
    """level -> the rounds driven there. Runs before Log/91 kept no level: our own tracks."""
    out = {}
    for k in rounds:
        out.setdefault(by[k][0].get("level", "tech_ground"), []).append(k)
    return out


TRACKING = {"position": 20.0, "yaw": 40.0, "speed": 5.0}    # and their centres in Log/60-76


def weight_names(by):
    """The weights the run's episodes logged: rl_task.W_NAMES (with obstacle in Log/79-93, no
    slope before Log/92); step, rough, position, yaw, speed in Log/60-77; obs, rough before."""
    first = next(iter(by.values()))[0]
    return [c[2:-5] for c in first if c.startswith("w_") and c.endswith("_mean")]


def weight_info(a, names):
    """Per weight: its centre and the ends of its action range per centre, from the action
    section of the run's settings copy. Before Log/92 that had the centres and the decades they
    spanned (the first copies of Log/60-76 no tracking centres)."""
    info = {}
    for n in names:
        if n in a:
            lo, centre, hi = a[n]
            info[n] = dict(centre=centre, lo=lo / centre, hi=hi / centre)
            continue
        down, up = ((a["tracking_decades_down"], a["tracking_decades_up"]) if n in TRACKING
                    else (a["span_decades"], a["span_decades"]))
        info[n] = dict(centre=float(a.get(f"base_w_{n}", TRACKING.get(n))),
                       lo=10.0 ** -float(down), hi=10.0 ** float(up))
    return info


def per_round(by, rounds, names):
    out = []
    for k in rounds:
        rs = by[k]
        ended = [r for r in rs if r["outcome"] != "round_end"]      # whole laps or failures
        d = np.array([float(r["time"]) for r in rs]) + 1e-9
        wmean = lambda key: float(np.exp((d * np.log([float(r[key]) for r in rs])).sum() / d.sum()))
        # The control rate leaves out episodes shorter than 1 s: one cut by the round's end
        # right after its restart has time ~0 and an absurd rate (1e9 Hz in Log/64).
        timed = [r for r in rs if float(r["time"]) >= 1.0] or rs
        d_hz = np.array([float(r["time"]) for r in timed]) + 1e-9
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
    names, levels = weight_names(by), by_level(by, rounds)
    cfg = json.load(open(os.path.join(run_dir, "rl_config.json"), encoding="utf-8"))
    info = weight_info(cfg["action"], names)
    n = len(levels)
    fig, axs = plt.subplots(5, n, figsize=(7.5 * n, 11), sharex=True, sharey="row", squeeze=False)
    name = os.path.basename(os.path.normpath(run_dir))
    fig.suptitle(f"{name}: training round by round (one round = {cfg['train']['round_s']:g} s, 8 cars)",
                 x=0.02 / n, ha="left", fontsize=11, color=INK)
    for j, (level, its) in enumerate(levels.items()):
        plot_level(axs[:, j], per_round(by, its, names), names, info,
                   f"{level}\n" if n > 1 else "", last=j == n - 1)
    fig.tight_layout(rect=(0, 0, 1 - 0.1 / n, 0.97))
    fig.savefig(out, dpi=130)
    print(f"{'round':>5} {'laps':>4} {'return':>7} {'finished':>8} {'failed':>6} "
          + " ".join(f"{n:>8}" for n in names) + f" {'Hz':>5}")
    where = {k: level for level, its in levels.items() for k in its}
    for p in per_round(by, rounds, names):
        print(f"{p['round']:5d} {p['laps']:4d} {p['ret']:7.2f} {p['finished']:7.0f}% "
              f"{p['failed']:5.0f}% " + " ".join(f"{p[f'w_{n}']:8.3g}" for n in names)
              + f" {p['hz']:5.1f}" + (f"  {where[p['round']]}" if len(levels) > 1 else ""))
    print(f"-> {out}")


def plot_level(axs, pr, names, info, level, last):
    """One column of the figure: the rounds of one level."""
    x = [p["round"] for p in pr]
    line = dict(linewidth=2, marker="o", markersize=4)
    style(axs[0], f"{level}(a) return per lap that ended (as PPO gets it)")
    axs[0].plot(x, [p["ret"] for p in pr], color=BLUE, **line)

    style(axs[1], "(b) how the laps ended [%]")
    axs[1].plot(x, [p["finished"] for p in pr], color=BLUE, label="finished", **line)
    axs[1].plot(x, [p["failed"] for p in pr], color=ORANGE, label="failed (collision, stuck, off track)", **line)
    axs[1].set_ylim(-5, 105)
    axs[1].legend(frameon=False, fontsize=8, labelcolor=INK2, ncol=2, loc="lower right",
                  bbox_to_anchor=(1.0, 1.0), borderaxespad=0.2)       # beside the title

    others = [n for n in names if n not in TRACKING]
    groups = ((axs[2], others, f"(c) {', '.join(others[:-1])} and {others[-1]} weight per their centre (log scale)"),
              (axs[3], [n for n in names if n in TRACKING], "(d) tracking weights per their centre (log scale)"))
    for ax, group, title in groups:
        style(ax, title)
        if not group:
            ax.text(0.5, 0.5, "not set by this run (before Log/60)", transform=ax.transAxes,
                    ha="center", va="center", color=INK2, fontsize=9)
            continue
        ax.set_yscale("log")
        for n in group:
            c = info[n]["centre"]
            ax.plot(x, [p[f"w_{n}"] / c for p in pr], color=COLOUR.get(n, BLUE),
                    label=f"{n} (centre {c:g})", **line)
        ends = sorted({round(info[n][end], 6) for n in group for end in ("lo", "hi")})
        for y, txt, ls in ((1.0, "centre", "--"), *((e, f"range end x{e:.3g}", ":") for e in ends)):
            ax.axhline(y, color=GREY, linewidth=1, linestyle=ls)
            if last:
                ax.annotate(txt, (1.0, y), xycoords=("axes fraction", "data"), xytext=(4, 0),
                            textcoords="offset points", va="center", fontsize=7, color=INK2)
        ax.set_ylim(ends[0] / 1.4, ends[-1] * 1.4)
        ax.legend(frameon=False, fontsize=8, labelcolor=INK2, loc="lower left", ncol=len(group))

    style(axs[4], "(e) control rate [Hz] (25 = full rate)")
    axs[4].plot(x, [p["hz"] for p in pr], color=BLUE, **line)
    axs[4].set_xlabel("round", color=INK2, fontsize=9)


def main():
    ap = argparse.ArgumentParser(description="Training curves of a BeamNG run (train_beamng.py).")
    ap.add_argument("run_dir", help="rl_runs/<name>")
    ap.add_argument("--out", help="PNG file (default: training.png in the run folder)")
    args = ap.parse_args()
    plot(args.run_dir, args.out or os.path.join(args.run_dir, "training.png"))


if __name__ == "__main__":
    main()
