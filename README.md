# SimpleMppiCpp

MPPI path-tracking controller in C++/CUDA for a car driving among obstacles and over rough
ground. It drives a soft-body car in BeamNG.tech over UDP, and a reinforcement-learning
environment (PPO) around it tunes two of the controller's cost weights. It started as a C++
port of [python_simple_mppi](https://github.com/MizuhoAOKI/python_simple_mppi).

## How the RL part fits together

```
train_beamng.py   PPO: every 0.5 s two weights per car (w_obs, w_rough)
      |
beamng_rl_env.py  8 cars = 8 parallel environments; reward, observation and episode
      |           rules from rl_task.py, the tracks from rl_scenarios.py (every round
      |           each car drives a different training track)
      |           each car's thread, ~25 times a second:
      |             car state + the two weights  -->  MppiCpp.exe (one per car, UDP)
      |             steering + acceleration      <--
      v
BeamNG            8 etk800s, each on its own copy of the oval with the track's obstacles
                  and bumps (beamng_cars.py); position, speed and the measured vertical
                  acceleration come back to the environment
```

The MPPI does the driving; PPO only scales two terms of its cost: the obstacle layer and the
roughness layer. All RL settings are in `rl_config.json`; the command lines take only what
changes from run to run (a run's name, a track, a model).

## Layout

**The controller**

| File | Role |
|------|------|
| `main.cpp`, `MPPIController.*`, `mppi_core.cu`, `UDP.*` | `MppiCpp.exe`: `beamng` mode for the bridge, `server` mode for the RL environment |
| `config.json` | the controller's configuration: MPPI parameters, layer weights, file paths (each key is documented in its `_README` block) |
| `calibration/` | etk800 system identification behind the vehicle values in `config.json` |

**One car in BeamNG**

| File | Role |
|------|------|
| `beamng_bridge.py` | starts BeamNG and `MppiCpp.exe` and drives the run |
| `data/beamng_rl/scenario.json` | the scenario: obstacle circles and roughness zones; edit this one |
| `make_beamng_scenario.py` | builds the controller's obstacle and roughness layers (CSV) from `scenario.json` |
| `roughness.py` | roughness zones → BeamNG heightmap |
| `analyze_run.py` | plots a BeamNG run log |

**RL in BeamNG** (in reading order)

| File | Role |
|------|------|
| `rl_config.json`, `rl_settings.py` | every RL setting, each key explained in the file's `_comments` block; every training keeps a copy in its run folder |
| `rl_task.py` | the task: decision period, reward, episode rules, collision check, observation grid, the MPPI's UDP protocol |
| `rl_scenarios.py`, `data/beamng_rl/tracks/` | the obstacle and roughness layers and their reference values; track files and the generator that writes them: `train/` (200 training tracks: layout seeds 100–199 of profile `genis`, 300–399 of `yama`), `test/` (40 test tracks the training never sees: seeds 2000–2019 and 2100–2119); `yama` tracks have very rough patches on the road with smooth ground beside them, `t2014.json` (Log/50) |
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

PPO sets the two layer weights as w = centre · 10^(span · a), a in [−1, 1]. The centre is `base_w`
per unit of the layer's reference value (`rl_scenarios.LAYER_REFERENCE`: the layer's value at an
obstacle's surface and inside the TOK paper's bump, both 1 today), so a layer written on another
scale moves the centre with it, while a rougher map on the same scale does not (Log/55).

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
