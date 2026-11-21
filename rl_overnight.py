"""Overnight RL run: train, select a checkpoint on validation, compare on held-out test seeds.

Steps, all logged to rl_runs/<name>/overnight.log:
  1. train_agent.py (residual action, CBF on)
  2. constant-weight grid on the validation seeds (repeatable episodes since the MPPI
     noise is seeded per episode)
  3. every checkpoint on the validation seeds -> best checkpoint by mean task return
  4. best checkpoint vs best constant on the TEST seeds (never used before), paired
  5. learning curve + summary.md

Usage:  python rl_overnight.py --steps 1000000 --envs 6 --name ppo_residual
"""
import argparse
import csv
import glob
import os
import subprocess
import sys
import time

import numpy as np

PROJ = os.path.dirname(os.path.abspath(__file__))
VAL, TEST = "1000:1040", "2000:2100"


def run(cmd, log):
    log.write(f"\n$ {' '.join(cmd)}\n"); log.flush()
    t0 = time.time()
    r = subprocess.run(cmd, cwd=PROJ, stdout=log, stderr=subprocess.STDOUT)
    log.write(f"[exit {r.returncode}, {time.time() - t0:.0f} s]\n"); log.flush()
    return r.returncode


def mean_return(csv_path, tag=None):
    rows = list(csv.DictReader(open(csv_path)))
    by = {}
    for r in rows:
        ret = float(r["task_return"])          # eval_agent adds the smoothness penalty back
        by.setdefault(r["tag"], []).append((int(r["seed"]), ret, r["outcome"]))
    return by if tag is None else by[tag]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=1_000_000)
    ap.add_argument("--envs", type=int, default=6)
    ap.add_argument("--name", default="ppo_residual")
    args = ap.parse_args()
    run_dir = os.path.join(PROJ, "rl_runs", args.name)
    ev = os.path.join(PROJ, "rl_runs", "eval")
    os.makedirs(run_dir, exist_ok=True)
    os.makedirs(ev, exist_ok=True)
    py = sys.executable
    with open(os.path.join(run_dir, "overnight.log"), "a") as log:
        log.write(f"=== overnight start {time.ctime()} ===\n")
        if run([py, "train_agent.py", "--steps", str(args.steps), "--envs", str(args.envs),
                "--name", args.name], log):
            return

        grid_csv = os.path.join(ev, f"{args.name}_grid_val.csv")
        run([py, "eval_agent.py", "--grid", "--grid-obs", "10", "30", "100", "300",
             "--grid-rough", "0.3", "1", "3", "--seeds", VAL, "--out", grid_csv], log)
        grid = mean_return(grid_csv)
        best_tag, best_rows = max(grid.items(), key=lambda kv: np.mean([r[1] for r in kv[1]]))
        wo, wr = best_tag.split()[1].split("/")

        ckpts = sorted(glob.glob(os.path.join(run_dir, "ckpt_*_steps.zip")),
                       key=lambda p: int(p.split("_")[-2])) + [os.path.join(run_dir, "final.zip")]
        val = []
        for c in ckpts:
            out = os.path.join(ev, f"{args.name}_{os.path.basename(c)[:-4]}_val.csv")
            run([py, "eval_agent.py", "--model", c, "--seeds", VAL, "--out", out], log)
            val.append((c, np.mean([r[1] for r in mean_return(out, "ppo")])))
        best_ckpt, best_val = max(val, key=lambda t: t[1])

        test_fixed = os.path.join(ev, f"{args.name}_test_fixed.csv")
        test_ppo = os.path.join(ev, f"{args.name}_test_ppo.csv")
        run([py, "eval_agent.py", "--fixed", wo, wr, "--seeds", TEST, "--out", test_fixed], log)
        run([py, "eval_agent.py", "--model", best_ckpt, "--seeds", TEST, "--out", test_ppo], log)
        f = {s: (ret, o) for s, ret, o in mean_return(test_fixed)[best_tag]}
        p = {s: (ret, o) for s, ret, o in mean_return(test_ppo, "ppo")}
        diff = np.array([p[s][0] - f[s][0] for s in p if s in f])
        se = diff.std(ddof=1) / np.sqrt(len(diff))

        run([py, "plot_training.py", run_dir, "--baseline", f"{np.mean([r[1] for r in best_rows]):.2f}",
             "--out", os.path.join(run_dir, "learning_curve.png")], log)

        cnt = lambda d, o: sum(v[1] == o for v in d.values())
        with open(os.path.join(run_dir, "summary.md"), "w", encoding="utf-8") as s:
            s.write(f"# {args.name} - {time.ctime()}\n\n")
            s.write(f"Training: {args.steps} decisions, {args.envs} envs.\n\n")
            s.write("## Validation (1000-1039)\n\n| strategy | mean task return |\n|---|---|\n")
            for tag, rows in sorted(grid.items(), key=lambda kv: -np.mean([r[1] for r in kv[1]])):
                s.write(f"| {tag} | {np.mean([r[1] for r in rows]):.2f} |\n")
            for c, v in val:
                s.write(f"| PPO {os.path.basename(c)} | {v:.2f} |\n")
            s.write(f"\nBest constant: {best_tag}. Best checkpoint: {os.path.basename(best_ckpt)}.\n\n")
            s.write(f"## Test (2000-2099, paired)\n\n| strategy | mean | finished | stuck | collision |\n|---|---|---|---|---|\n")
            s.write(f"| {best_tag} | {np.mean([v[0] for v in f.values()]):.2f} | {cnt(f, 'finished')} | "
                    f"{cnt(f, 'stuck')} | {cnt(f, 'collision')} |\n")
            s.write(f"| PPO ({os.path.basename(best_ckpt)}) | {np.mean([v[0] for v in p.values()]):.2f} | "
                    f"{cnt(p, 'finished')} | {cnt(p, 'stuck')} | {cnt(p, 'collision')} |\n\n")
            s.write(f"Paired difference PPO - constant: {diff.mean():+.2f} +- {1.96 * se:.2f} (95% CI), "
                    f"median {np.median(diff):+.2f}, PPO better in {(diff > 0).sum()}/{len(diff)}.\n")
        log.write(f"=== overnight done {time.ctime()} ===\n")


if __name__ == "__main__":
    main()
