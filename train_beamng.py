"""
train_beamng.py - PPO on the BeamNG weight task (beamng_rl_env.py), real time (Log/42).

8 cars in one headless BeamNG are the 8 parallel environments. They drive the training
tracks: by default the folder data/beamng_rl/tracks/train (100 tracks; every round each car
gets a different one, drawn at random), or one given track file on all 8 ovals. The test
tracks (tracks/test) are never used here (Log/57). BeamNG is paused only while PPO updates
its network after each rollout (8 x 512 decisions = 256 s of driving).

Usage:   python train_beamng.py --name beamng_ppo                (tracks: rl_config.json)
         python train_beamng.py --name beamng_ppo_t2003 --track t2003      (one track)
Track files from layout seeds: python rl_scenarios.py --seed N, or --seed a:b --out <folder>.

Everything else is set in rl_config.json: its train section (length, PPO's seed, start
weights, gSDE, the rate input) and its ppo section; RL_CONFIG=<file> reads another file.
Outputs in rl_runs/<name>/: rl_config.json (the settings this run used, the track in its
train section; eval_beamng.py evaluates with them), episodes_beamng.csv (one row per
episode), rounds.csv, monitor.csv, progress.txt, checkpoints ckpt_*.zip, final.zip,
vecnormalize.pkl, layouts/, MPPI logs.
"""
import argparse
import os
import sys
import time

import numpy as np
import torch as th
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CallbackList, CheckpointCallback
from stable_baselines3.common.vec_env import VecMonitor, VecNormalize

import rl_settings
from beamng_rl_env import N_CARS, BeamNGVecEnv, to_weights
from rl_scenarios import load_tracks
from rl_settings import RL
from rl_task import W_NAMES, WORK_DIR


class PauseForUpdates(BaseCallback):
    """BeamNG runs only while PPO collects decisions; during an update no car would get
    new weights, so the simulation waits."""

    def __init__(self, benv):
        super().__init__()
        self.benv = benv

    def _on_rollout_start(self):
        self.benv.resume()

    def _on_rollout_end(self):
        self.benv.pause()

    def _on_step(self):
        return True


class Progress(BaseCallback):
    """One line per rollout: recent episodes' outcomes, return and weights."""

    def __init__(self, benv, path, window=40):
        super().__init__()
        self.benv, self.path, self.window, self.t0 = benv, path, window, time.monotonic()

    def _on_step(self):
        return True

    def _on_rollout_end(self):
        rec = list(self.benv.recent)[-self.window:]
        if not rec:
            return
        done = [r for r in rec if r["outcome"] != "round_end"]
        fin = np.mean([r["outcome"] == "finished" for r in done]) if done else float("nan")
        line = (f"[{self.num_timesteps:7d} decisions | {(time.monotonic() - self.t0) / 60:6.1f} min | "
                f"round {self.benv.round} | {len(self.benv.recent)} recent episodes] "
                f"last {len(rec)}: finished {100 * fin:.0f}% | return "
                f"{np.mean([r['return'] for r in done]) if done else float('nan'):7.2f} | "
                "weights " + "/".join(
                    f"{np.exp(np.mean(np.log([r[f'w_{n}_mean'] for r in rec]))):.3g}"
                    for n in W_NAMES))
        print(line, flush=True)
        with open(self.path, "a") as f:
            f.write(line + "\n")


def main():
    D, P = RL["train"], RL["ppo"]
    ap = argparse.ArgumentParser(description="Every other setting: rl_config.json (train and "
                                             "ppo sections); RL_CONFIG=<file> reads another.")
    ap.add_argument("--name", required=True, help="the run's folder: rl_runs/<name>")
    ap.add_argument("--track", default=D["track"],
                    help="a folder of track files (each round every car gets a different one) "
                         "or one track file (path, or a name in data/beamng_rl/tracks/) for "
                         "all 8 ovals; default: rl_config.json train.track")
    args = ap.parse_args()
    tracks = load_tracks(args.track)                   # a missing file stops here, not in BeamNG
    run_dir = os.path.join(WORK_DIR, args.name)
    if os.path.isdir(run_dir) and os.listdir(run_dir):
        sys.exit(f"{run_dir} already exists: pick another --name")
    os.makedirs(run_dir, exist_ok=True)
    rl_settings.save_copy(run_dir, train=dict(track=args.track))
    start, sde = D["init_action"], bool(D["sde"])
    w0 = to_weights(start)
    sde_text = f"every {D['sde_freq']} decisions" if sde else "off"
    where = (f"track {tracks[0]['name']}" if len(tracks) == 1 else
             f"{len(tracks)} tracks ({args.track}), "
             + (f"{N_CARS} different ones per round" if len(tracks) >= N_CARS else
                f"{N_CARS} per round drawn with repeats"))
    print(f"[train_beamng] {N_CARS} cars on {where}, {D['steps']} decisions, "
          f"start {'/'.join(f'{x:.3g}' for x in w0)} ({'/'.join(W_NAMES)}), gSDE {sde_text}, "
          f"rate input {'on' if D['obs_hz'] else 'off'}, settings {rl_settings.PATH} "
          f"-> {run_dir}", flush=True)
    benv = BeamNGVecEnv(run_dir, tracks, round_s=D["round_s"], start_action=start,
                        obs_hz=D["obs_hz"], seed=D["seed"])
    venv = VecMonitor(benv, os.path.join(run_dir, "monitor.csv"))
    venv = VecNormalize(venv, norm_obs=False, norm_reward=P["normalize_reward"], gamma=P["gamma"])
    try:
        model = PPO("MlpPolicy", venv, n_steps=P["n_steps"], batch_size=P["batch_size"],
                    n_epochs=P["n_epochs"], learning_rate=P["learning_rate"], gamma=P["gamma"],
                    gae_lambda=P["gae_lambda"], clip_range=P["clip_range"],
                    use_sde=sde, sde_sample_freq=D["sde_freq"] if sde else -1,
                    policy_kwargs=dict(net_arch=list(P["net_arch"]),
                                       log_std_init=D["sde_log_std"] if sde
                                       else P["log_std_init"]),
                    seed=D["seed"], device=P["device"], verbose=0)
        # The mean action is action_net's output: its weights start near 0 (orthogonal init,
        # gain 0.01) and its bias at 0, so the bias sets where the policy starts.
        with th.no_grad():
            model.policy.action_net.bias.copy_(th.tensor(start, dtype=th.float32))
        steps = int(D["steps"])
        model.learn(total_timesteps=steps, callback=CallbackList([
            PauseForUpdates(benv), Progress(benv, os.path.join(run_dir, "progress.txt")),
            CheckpointCallback(max(steps // P["checkpoints"] // N_CARS, 1), run_dir, "ckpt")]))
        model.save(os.path.join(run_dir, "final"))
        venv.save(os.path.join(run_dir, "vecnormalize.pkl"))
        print(f"[train_beamng] done -> {run_dir}/final.zip", flush=True)
    finally:
        venv.close()


if __name__ == "__main__":
    main()
