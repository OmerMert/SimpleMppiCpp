# SimpleMppiCpp

MPPI path-tracking controller in C++/CUDA for a car driving among obstacles and over rough
ground. It drives a soft-body car in BeamNG.tech over UDP, and a reinforcement-learning
environment (PPO) around it tunes five of the controller's cost weights. It started as a C++
port of [python_simple_mppi](https://github.com/MizuhoAOKI/python_simple_mppi).

## How the RL part fits together

```
train_beamng.py   PPO: every 0.5 s five weights per car (obstacle, vibration, position, yaw, speed)
      |
beamng_rl_env.py  8 cars = 8 parallel environments; reward, observation and episode
      |           rules from rl_task.py, the tracks from rl_scenarios.py (every round
      |           each car drives a different training track)
      |           each car's thread, ~25 times a second:
      |             car state + the five weights  -->  MppiCpp.exe (one per car, UDP)
      |             steering + acceleration       <--
      v
BeamNG            8 etk800s, each on its own copy of the oval with the track's obstacles
                  and bumps (beamng_cars.py); position, speed and the measured vertical
                  acceleration come back to the environment
```

The MPPI does the driving; PPO only sets the weights of its cost: the obstacles' barrier (CBF), the
vibration, and the tracking of position, heading and speed.

The ground is one **elevation map**: the same heights that make BeamNG's terrain. The MPPI puts the
car's four wheels on it in every rollout, pays for the vibration it predicts and drops rollouts the
car cannot drive (its underside digs in, too steep, too much lean; limits measured in BeamNG). PPO
reads the map at 40 places ahead: how far each lies above or below the ground under the car. The
obstacles are a separate **list** of circles: the MPPI's barrier avoids them, and PPO sees at the same
40 places whether one stands there.

All RL settings are in `rl_config.json`; the command lines take only what changes from run to run
(a run's name, a track, a model). Policies trained before the elevation map (until Log/77: the
weights of a step and a roughness layer) need the code of commit `5452bb7`.

## Layout

**The controller**

| File | Role |
|------|------|
| `main.cpp`, `MPPIController.*`, `mppi_core.cu`, `UDP.*` | `MppiCpp.exe`: `beamng` mode for the bridge, `server` mode for the RL environment |
| `ground_model.h` | the elevation map and the car on it (wheels, underside, limits), shared by the controller and the CUDA code |
| `config.json` | the controller's configuration: MPPI parameters, cost weights, the car on the ground, file paths (each key is documented in its `_README` block) |
| `calibration/` | etk800 system identification behind the vehicle values in `config.json` |

**One car in BeamNG**

| File | Role |
|------|------|
| `beamng_bridge.py` | starts BeamNG and `MppiCpp.exe` and drives the run (still with the roughness and obstacle layers) |
| `beamng_frame.py` | which point of the car BeamNG reports and how big its cylinders come out, for the bridge and the RL environment |
| `data/beamng_rl/scenario.json` | the scenario: obstacle circles and roughness zones; edit this one |
| `make_beamng_scenario.py` | builds the controller's obstacle and roughness layers (CSV) from `scenario.json` |
| `roughness.py` | roughness zones → BeamNG heightmap |
| `analyze_run.py` | plots a BeamNG run log |

**RL in BeamNG** (in reading order)

| File | Role |
|------|------|
| `rl_config.json`, `rl_settings.py` | every RL setting, each key explained in the file's `_comments` block; every training keeps a copy in its run folder |
| `rl_task.py` | the task: decision period, reward, episode rules, collision check, observation grid, the MPPI's UDP protocol |
| `rl_scenarios.py`, `data/beamng_rl/tracks/` | the ground of a track (elevation map; also the older cost layers); track files and the generator that writes them: `train/` (200 training tracks: layout seeds 100–199 of profile `genis`, 300–399 of `yama`), `test/` (40 test tracks the training never sees: seeds 2000–2019 and 2100–2119); `yama` tracks have very rough patches on the road with smooth ground beside them, `t2014.json` (Log/50) |
| `beamng_cars.py` | BeamNG with 8 cars, each driven by its own `MppiCpp.exe`: cars, obstacles, heightmap, real time |
| `beamng_rl_env.py` | the environment: 8 cars = 8 parallel environments, reward and observation every 0.5 s |
| `train_beamng.py` | PPO training |
| `eval_beamng.py` | does the trained policy drive tracks it has never seen properly? |
| `plot_training.py` | a training's curves, round by round |

**Tests and finished measurements**

| File | Role |
|------|------|
| `kinematic_sim.py`, `stall_test.py` | the MPPI on a kinematic plant (no simulator, no RL): stall test cases |
| `experiments/` | measurements behind the logs: `beamng_speed_test.py` (how fast BeamNG runs the loop, Log/38, 40, 53), `beamng_headroom.py` and `headroom_analyze.py` (do per-layout weights pay off, Log/41) |

## Build

Needs CMake, Visual Studio 2022 and CUDA. `build.bat` makes a Release build of
`MppiCpp.exe` in the project folder.

## Run

BeamNG (set `BNG_HOME` / `BNG_USER` at the top of `beamng_bridge.py` and `beamng_cars.py`):

```sh
python beamng_bridge.py      # real time, rough ground; the controller sees both layers
python analyze_run.py        # plots the newest run in runs/beamng_rl/<timestamp>/
```

The bridge always runs in real time (the paused step mode was removed). `MPPI_ROUGH=0` gives flat ground.

RL in BeamNG:

```sh
python train_beamng.py --name beamng_ppo                      # PPO, 8 cars on the 200 training tracks (8 different per round), no window
python train_beamng.py --name beamng_ppo_t2003 --track t2003  # one track on all 8 ovals instead
python plot_training.py rl_runs/beamng_ppo                    # -> rl_runs/beamng_ppo/training.png
python eval_beamng.py --model rl_runs/beamng_ppo/final.zip    # test on the 40 unseen test tracks: one car, BeamNG window, path drawn, lap figures
python rl_scenarios.py --seed 2003 --profile genis             # writes data/beamng_rl/tracks/t2003.json
python rl_scenarios.py --seed 100:200 --out data/beamng_rl/tracks/train   # how the training set was written (test: 2000:2020, tracks/test)
python rl_scenarios.py --seed 300:400 --profile yama --out data/beamng_rl/tracks/train   # its tracks with rough patches (test: 2100:2120)
```

Everything else (training length, start weights, gSDE, the rate input, reward, PPO) is set
in `rl_config.json`; `RL_CONFIG=<file>` makes the scripts read another file.

PPO sets every weight as w = centre · 10^(d · a), a in [−1, 1]. The centres (`base_w_*`) are the
controller's own values in `config.json`: obstacle 200, vibration 100, position 5, yaw 40, speed
12.5. d is one decade either way for obstacle and vibration, two down and one up for the others.

The MPPI's stall test cases (kinematic plant, no simulator): `python stall_test.py [case] [--mismatch]`.

## MPPI parameters

| Parameter | Description                                | Effect of Increasing                                       | Effect of Decreasing                          |
|-----------|--------------------------------------------|------------------------------------------------------------|-----------------------------------------------|
| K         | Number of trajectories sampled per step.   | Smarter, smoother driving (Low FPS).                       | Faster calculation, but "blind" behavior.     |
| T         | Prediction steps into the future.          | Better foresight for curves.                               | late reactions.                               |
| lambda    | Selectivity of the algorithm.              | "Average" behavior, sluggish response.                     | "Greedy" behavior, jerky/unstable.            |
| Sigma     | Variance of the control noise.             | Explores wider paths (can be unstable).                    | Converges to local minima (stuck).            |
| alpha     | Balance between effort vs. tracking.       | (Near 1.0): Aggressive tracking.                           | (Near 0.0): Lazy, fuel-efficient driving.     |

## Reference

- https://github.com/MizuhoAOKI/python_simple_mppi/tree/master
- The TOK 2026 paper setup (four MPPI implementations compared in BeamNG) is commit `8d726bb`.
