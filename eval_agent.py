"""Evaluates cost-layer weighting strategies on a fixed set of scenario seeds.

A strategy is either a trained PPO policy or a constant (w_obstacle, w_roughness) pair.
Every strategy sees the same scenarios and the same plant mismatch (both are drawn from
the episode seed), so the comparison is paired. Episodes run in parallel, one MppiCpp.exe
server per worker.

Usage:
  python eval_agent.py --grid                      # constant weights, coarse grid
  python eval_agent.py --fixed 10 1                # one constant pair
  python eval_agent.py --model rl_runs/ppo_pilot/final.zip --action-mode absolute
Options: --seeds 1000:1050  --workers 4  --no-randomize  --out rl_runs/eval/name.csv
"""
import argparse
import csv
import itertools
import os
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

_env = None
_model = None


def _init_worker(worker_id_queue, randomize, model_path, action_mode):
    global _env, _model
    from multiprocessing.util import Finalize
    from mppi_gym_env import MPPICostMapEnv
    wid = worker_id_queue.get()
    _env = MPPICostMapEnv(env_id=50 + wid, randomize_plant=randomize, action_mode=action_mode)
    # Pool workers leave through os._exit, which skips atexit; Finalize still runs, so the
    # controller exe is told to stop instead of being orphaned.
    Finalize(_env, _env.close, exitpriority=10)
    if model_path:
        from stable_baselines3 import PPO
        _model = PPO.load(model_path, device="cpu")


def _run_episode(job):
    tag, seed, weights = job
    # Constant weights go straight to the env, so they are not limited by the action range
    # (the residual range spans only x0.18 .. x5.6 around the baseline).
    _env.fixed_weights = weights
    obs, info = _env.reset(seed=seed)
    done = False
    while not done:
        a = _model.predict(obs, deterministic=True)[0] if weights is None else np.zeros(2)
        obs, r, term, trunc, step_info = _env.step(a)
        done = term or trunc
    st = dict(step_info["episode_stats"])
    st.update(tag=tag, seed=seed, **{f"plant_{k}": v for k, v in info["plant"].items()})
    return st


def evaluate(jobs, workers, randomize, model_path=None, action_mode="residual"):
    import multiprocessing as mp
    manager = mp.Manager()
    q = manager.Queue()
    for i in range(workers):
        q.put(i)
    with ProcessPoolExecutor(workers, initializer=_init_worker,
                             initargs=(q, randomize, model_path, action_mode)) as ex:
        return list(ex.map(_run_episode, jobs))


def summarize(rows):
    # The smoothness penalty regularises the policy; it is not part of the task. Add it
    # back so the policy and the constant weights are scored on the same task return.
    for r in rows:
        r["task_return"] = r["return"] + r.get("smooth_pen", 0.0)
        r["return"] = r["task_return"]
    by = {}
    for r in rows:
        by.setdefault(r["tag"], []).append(r)
    print(f"\n{'strategy':>22} {'n':>3} {'finish':>7} {'collis':>7} {'stuck':>6} "
          f"{'return':>8} {'time':>6} {'rough':>6} {'near':>6} {'minclr':>7}")
    out = []
    for tag, rs in by.items():
        n = len(rs)
        cnt = lambda o: sum(r["outcome"] == o for r in rs)
        ret = np.mean([r["return"] for r in rs])
        fin = [r for r in rs if r["outcome"] == "finished"]
        print(f"{tag:>22} {n:3d} {cnt('finished'):7d} {cnt('collision'):7d} {cnt('stuck'):6d} "
              f"{ret:8.2f} {np.mean([r['time'] for r in fin]) if fin else float('nan'):6.1f} "
              f"{np.mean([r['rough_pen'] for r in rs]):6.2f} {np.mean([r['near_pen'] for r in rs]):6.2f} "
              f"{np.median([r['min_clear'] for r in rs]):7.3f}")
        out.append((tag, ret))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--grid", action="store_true")
    ap.add_argument("--grid-obs", type=float, nargs="+", default=[1.0, 10.0, 30.0, 100.0])
    ap.add_argument("--grid-rough", type=float, nargs="+", default=[0.03, 0.3, 1.0, 3.0])
    ap.add_argument("--fixed", nargs=2, type=float)
    ap.add_argument("--model")
    ap.add_argument("--action-mode", default="residual",
                    help="'absolute' for the pilot model of Log/22, 'residual' otherwise")
    ap.add_argument("--seeds", default="1000:1040")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--no-randomize", action="store_true")
    ap.add_argument("--out")
    args = ap.parse_args()

    a, b = (int(v) for v in args.seeds.split(":"))
    seeds = list(range(a, b))
    strategies = []
    if args.grid:
        for wo, wr in itertools.product(args.grid_obs, args.grid_rough):
            strategies.append((f"fixed {wo:g}/{wr:g}", (wo, wr)))
    if args.fixed:
        strategies.append((f"fixed {args.fixed[0]:g}/{args.fixed[1]:g}", tuple(args.fixed)))
    if args.model:
        strategies.append(("ppo", None))
    if not strategies:
        ap.error("give --grid, --fixed or --model")

    jobs = [(tag, s, w) for tag, w in strategies for s in seeds]
    t0 = time.time()
    rows = evaluate(jobs, args.workers, not args.no_randomize, args.model, args.action_mode)
    print(f"{len(rows)} episodes in {time.time() - t0:.0f} s")
    ranked = summarize(rows)
    best = max(ranked, key=lambda t: t[1])
    print(f"\nbest mean return: {best[0]} ({best[1]:.2f})")

    out = args.out or os.path.join("rl_runs", "eval", f"eval_{int(time.time())}.csv")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    keys = sorted({k for r in rows for k in r})
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    print(f"rows -> {out}")


if __name__ == "__main__":
    main()
