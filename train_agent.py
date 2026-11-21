"""PPO: learn to weight the obstacle and roughness layers of our C++/CUDA MPPI.

The action is a residual around the best constant weights (mppi_gym_env.py,
action_mode="residual"); the pilot of Log/22 used the absolute mapping and stayed below
the constant baseline.

Each of the N parallel environments runs its own MppiCpp.exe in server mode and draws a
new random scenario every episode (rl_scenarios.py). The policy is a small MLP over the
layer samples ahead of the car plus the vehicle state (mppi_gym_env.py).

Usage:
  python train_agent.py                       # pilot defaults
  python train_agent.py --steps 300000 --envs 6 --name ppo_long
Outputs in rl_runs/<name>/: monitor CSVs (one row per episode, with outcome and the
average weights), checkpoints, final.zip and vecnormalize.pkl.

Evaluate afterwards on the validation seeds, against the best constant weights:
  python eval_agent.py --model rl_runs/<name>/final.zip --seeds 1000:1040
"""
import argparse
import os
import time

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize

from mppi_gym_env import WORK_DIR, MPPICostMapEnv

INFO_KEYS = ("outcome", "progress", "time", "rough_pen", "near_pen", "dev_pen", "smooth_pen",
             "min_clear", "max_az", "w_obs_mean", "w_rough_mean", "solve_ms_median")


def make_env(env_id, log_dir, seed):
    def _init():
        env = MPPICostMapEnv(env_id=env_id, seed=seed + 1000003 * env_id)
        return Monitor(env, os.path.join(log_dir, f"monitor_{env_id}"), info_keywords=INFO_KEYS)
    return _init


class ProgressPrinter(BaseCallback):
    """One line per rollout: finish rate and mean return of the recent episodes."""

    def __init__(self, window=50):
        super().__init__()
        self.window, self.eps, self.t0 = window, [], time.time()

    def _on_step(self):
        for info in self.locals["infos"]:
            if "outcome" in info and "episode" in info:
                self.eps.append((info["outcome"], info["episode"]["r"],
                                 info["w_obs_mean"], info["w_rough_mean"]))
        return True

    def _on_rollout_end(self):
        recent = self.eps[-self.window:]
        if not recent:
            return
        fin = np.mean([o == "finished" for o, *_ in recent])
        print(f"[{self.num_timesteps:7d} steps | {time.time() - self.t0:6.0f} s | "
              f"{len(self.eps)} episodes] last {len(recent)}: finish {100 * fin:.0f}% | "
              f"return {np.mean([r for _, r, *_ in recent]):7.2f} | "
              f"w_obs {np.mean([w for *_, w, _ in recent]):6.1f} | "
              f"w_rough {np.mean([w for *_, w in recent]):5.2f}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=100_000, help="RL decisions (0.5 s each)")
    ap.add_argument("--envs", type=int, default=4)
    ap.add_argument("--name", default="ppo_pilot")
    ap.add_argument("--seed", type=int, default=7)
    args = ap.parse_args()

    run_dir = os.path.join(WORK_DIR, args.name)
    os.makedirs(run_dir, exist_ok=True)
    venv = SubprocVecEnv([make_env(i, run_dir, args.seed) for i in range(args.envs)])
    # Observations are already scaled in the env; only the reward is normalised, so a
    # saved policy needs no observation statistics at evaluation time.
    venv = VecNormalize(venv, norm_obs=False, norm_reward=True, gamma=0.99)

    # Residual actions start at the baseline weights (a ~ 0); exploration stays modest
    # (std ~0.37 in action units, about x1.9 on a weight) so early episodes are not wrecked.
    model = PPO("MlpPolicy", venv, n_steps=512, batch_size=512, n_epochs=10,
                learning_rate=2e-4, gamma=0.99, gae_lambda=0.95, clip_range=0.2,
                policy_kwargs=dict(net_arch=[128, 128], log_std_init=-1.0),
                seed=args.seed, device="cpu", verbose=0)
    print(f"[train] {args.envs} envs, {args.steps} decisions -> {run_dir}", flush=True)
    model.learn(total_timesteps=args.steps,
                callback=[ProgressPrinter(),
                          CheckpointCallback(max(args.steps // 10 // args.envs, 1), run_dir, "ckpt")])
    model.save(os.path.join(run_dir, "final"))
    venv.save(os.path.join(run_dir, "vecnormalize.pkl"))
    venv.close()
    print(f"[train] done -> {run_dir}/final.zip", flush=True)


if __name__ == "__main__":
    main()
