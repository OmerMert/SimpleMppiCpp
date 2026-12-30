"""
train_beamng.py - PPO on the BeamNG weight task (beamng_rl_env.py), real time (Log/42).

8 cars in one headless BeamNG are the 8 parallel environments. They drive the training
tracks: by default our own 200 (data/beamng_rl/tracks/train) and the routes in the west half
of BeamNG's Johnson Valley (tracks/jv_train). The rounds take the two levels in turn (Log/91)
and every round each car gets a different track, drawn at random. The test tracks (tracks/test,
jv_test10, jv_test16) are never used here (Log/57). BeamNG is paused only while PPO updates its
network after each rollout (8 x 512 decisions = 256 s of driving = 2 rounds, one per level).

Usage:   python train_beamng.py --name beamng_ppo                (tracks: rl_config.json)
         the same command again: a run that stopped early goes on from its last checkpoint
         python train_beamng.py --name beamng_ppo_own --track data/beamng_rl/tracks/train
         python train_beamng.py --name beamng_ppo_t2003 --track t2003      (one track)
Track files from layout seeds: python rl_scenarios.py --seed N, or --seed a:b --out <folder>.

Everything else is set in rl_config.json: its train section (length, PPO's seed, start
weights, gSDE, the rate input) and its ppo section; RL_CONFIG=<file> reads another file.
Outputs in rl_runs/<name>/: rl_config.json (the settings this run used, the track in its
train section; eval_beamng.py evaluates with them), episodes_beamng.csv (one row per
episode), rounds.csv, progress.txt, a checkpoint ckpt_*.zip after every PPO update, final.zip,
vecnormalize.pkl, layouts/, MPPI logs.
"""
import argparse
import csv
import os
import re
import sys
import time
from collections import Counter

import numpy as np
import torch as th
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CallbackList
from stable_baselines3.common.vec_env import VecNormalize

import rl_settings
from beamng_rl_env import N_CARS, OWN_LEVEL, BeamNGVecEnv, to_weights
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


class SaveAfterUpdates(BaseCallback):
    """A checkpoint after every PPO update (2 rounds, about 6 min), while BeamNG still waits."""

    def __init__(self, run_dir):
        super().__init__()
        self.run_dir = run_dir

    def _on_rollout_start(self):
        if self.model.num_timesteps:
            self.training_env.save(os.path.join(self.run_dir, "vecnormalize.pkl"))
            self.model.save(os.path.join(self.run_dir, f"ckpt_{self.model.num_timesteps}_steps"))

    def _on_step(self):
        return True


class Progress(BaseCallback):
    """Per rollout one line for every level: recent episodes' outcomes, return and weights."""

    def __init__(self, benv, path, window=40):
        super().__init__()
        self.benv, self.path, self.window, self.t0 = benv, path, window, time.monotonic()

    def _on_step(self):
        return True

    def _on_rollout_end(self):
        for level in self.benv.sets:
            rec = [r for r in self.benv.recent if r["level"] == level][-self.window:]
            if not rec:
                continue
            done = [r for r in rec if r["outcome"] != "round_end"]
            fin = np.mean([r["outcome"] == "finished" for r in done]) if done else float("nan")
            line = (f"[{self.num_timesteps:7d} decisions | {(time.monotonic() - self.t0) / 60:6.1f} "
                    f"min | round {self.benv.round}] {level}, last {len(rec)} episodes: "
                    f"finished {100 * fin:.0f}% | return "
                    f"{np.mean([r['return'] for r in done]) if done else float('nan'):7.2f} | "
                    "weights " + "/".join(
                        f"{np.exp(np.mean(np.log([r[f'w_{n}_mean'] for r in rec]))):.3g}"
                        for n in W_NAMES))
            print(line, flush=True)
            with open(self.path, "a") as f:
                f.write(line + "\n")


def last_checkpoint(run_dir):
    """The newest checkpoint of a run that stopped early; None for a new or a finished run."""
    files = os.listdir(run_dir) if os.path.isdir(run_dir) else []
    steps = [int(m[1]) for m in (re.fullmatch(r"ckpt_(\d+)_steps\.zip", f) for f in files) if m]
    return f"ckpt_{max(steps)}_steps.zip" if steps and "final.zip" not in files else None


def main():
    D, P = RL["train"], RL["ppo"]
    ap = argparse.ArgumentParser(description="Every other setting: rl_config.json (train and "
                                             "ppo sections); RL_CONFIG=<file> reads another.")
    ap.add_argument("--name", required=True, help="the run's folder: rl_runs/<name>")
    ap.add_argument("--track", nargs="+", default=D["track"],
                    help="folders of track files (each round every car gets a different one; the "
                         "rounds take the levels they are on in turn) or one track file (path, or "
                         "a name in data/beamng_rl/tracks/) for all 8 ovals; default: "
                         "rl_config.json train.track")
    args = ap.parse_args()
    tracks = load_tracks(args.track)                   # a missing file stops here, not in BeamNG
    run_dir = os.path.join(WORK_DIR, args.name)
    settings, ckpt = os.path.join(run_dir, "rl_config.json"), last_checkpoint(run_dir)
    if ckpt:
        now = dict(RL, train=dict(D, track=args.track))
        if rl_settings.strip(rl_settings.read(settings)) != now:
            sys.exit(f"{run_dir} was started with other settings: RL_CONFIG={settings} goes on with "
                     "them; pick another --name for the new ones")
    elif os.path.isdir(run_dir) and os.listdir(run_dir):
        sys.exit(f"{run_dir} already exists: pick another --name")
    else:
        os.makedirs(run_dir, exist_ok=True)
        rl_settings.save_copy(run_dir, train=dict(track=args.track))
    start, sde = D["init_action"], bool(D["sde"])
    w0 = to_weights(start)
    sde_text = f"every {D['sde_freq']} decisions" if sde else "off"
    levels = Counter(t.get("level", OWN_LEVEL) for t in tracks)
    print(f"[train_beamng] {N_CARS} cars, tracks: "
          f"{' and '.join(f'{n} on {level}' for level, n in levels.items())}, "
          f"rounds of {D['round_s']:g} s, {D['steps']} decisions, "
          f"start {'/'.join(f'{x:.3g}' for x in w0)} ({'/'.join(W_NAMES)}), gSDE {sde_text}, "
          f"rate input {'on' if D['obs_hz'] else 'off'}, settings {rl_settings.PATH} "
          f"-> {run_dir}{f', goes on from {ckpt}' if ckpt else ''}", flush=True)
    benv = BeamNGVecEnv(run_dir, tracks, round_s=D["round_s"], start_action=start,
                        obs_hz=D["obs_hz"], seed=D["seed"])
    scale = os.path.join(run_dir, "vecnormalize.pkl")
    try:
        if ckpt:
            with open(benv.ep_csv, newline="") as f:           # the rounds go on, too
                benv.round = max(int(row["round"]) for row in csv.DictReader(f))
            venv = VecNormalize.load(scale, benv)
            model = PPO.load(os.path.join(run_dir, ckpt), env=venv, device=P["device"])
            model.set_random_seed(D["seed"] + model.num_timesteps)    # not the first exploration again
        else:
            venv = VecNormalize(benv, norm_obs=False, norm_reward=P["normalize_reward"],
                                gamma=P["gamma"])
            model = PPO("MlpPolicy", venv, n_steps=P["n_steps"], batch_size=P["batch_size"],
                        n_epochs=P["n_epochs"], learning_rate=P["learning_rate"],
                        gamma=P["gamma"], gae_lambda=P["gae_lambda"], clip_range=P["clip_range"],
                        use_sde=sde, sde_sample_freq=D["sde_freq"] if sde else -1,
                        policy_kwargs=dict(net_arch=list(P["net_arch"]),
                                           log_std_init=D["sde_log_std"] if sde
                                           else P["log_std_init"]),
                        seed=D["seed"], device=P["device"], verbose=0)
            # The mean action is action_net's output: its weights start near 0 (orthogonal init,
            # gain 0.01) and its bias at 0, so the bias sets where the policy starts.
            with th.no_grad():
                model.policy.action_net.bias.copy_(th.tensor(start, dtype=th.float32))
        model.learn(int(D["steps"]) - model.num_timesteps, reset_num_timesteps=False,
                    callback=CallbackList([
                        SaveAfterUpdates(run_dir), PauseForUpdates(benv),
                        Progress(benv, os.path.join(run_dir, "progress.txt"))]))
        model.save(os.path.join(run_dir, "final"))
        venv.save(scale)
        print(f"[train_beamng] done -> {run_dir}/final.zip", flush=True)
    finally:
        benv.close()


if __name__ == "__main__":
    main()
