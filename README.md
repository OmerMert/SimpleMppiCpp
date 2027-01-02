# SimpleMppiCpp

MPPI path-tracking controller in C++/CUDA for a car driving among obstacles and over rough
ground. It drives a soft-body car in BeamNG.tech over UDP, and a reinforcement-learning
environment (PPO) around it tunes five of the controller's cost weights. It started as a C++
port of [python_simple_mppi](https://github.com/MizuhoAOKI/python_simple_mppi).

## How the RL part fits together

```
train_beamng.py   PPO: at every control step five weights per car (vibration, slope, position, yaw, speed)
      |
beamng_rl_env.py  8 cars = 8 parallel environments; reward, observation and episode
      |           rules from rl_task.py, the tracks from rl_scenarios.py (every round
      |           each car drives a different training track)
      |           each car's thread, ~25 times a second:
      |             car state + the five weights  -->  MppiCpp.exe (one per car, UDP)
      |             steering + acceleration       <--
      v
BeamNG            8 etk800s, each on its own copy of the oval with the track's obstacles
                  and bumps, or on its own route in BeamNG's Johnson Valley (beamng_cars.py;
                  the rounds take the two in turn); position, speed, the car's tilt and the
                  measured vertical acceleration come back to the environment
```

The MPPI does the driving; PPO only sets the weights of its cost: the vibration, the slope, and the
tracking of position, heading and speed. The obstacles' barrier (CBF) is the controller's own.

The ground is one **elevation map**: the same heights that make BeamNG's terrain. The MPPI puts the
car's four wheels on it in every rollout, pays for the vibration it predicts and for the slope it
stands on, and drops rollouts in which the car's underside digs into the ground. PPO reads the map at
40 places ahead: the general slope there as two numbers (uphill ahead, uphill to the left), and how
far each place lies above or below it. The obstacles are a separate **list** of circles: the MPPI's
barrier avoids them, and PPO sees at the same 40 places whether one stands there. The barrier has two
parts (`CBF_PARAMETERS` in `config.json`): the distance of the car's body to an obstacle, and its
direction, i.e. whether the car would hit it if it went on the way it is heading. The second one takes
the car past an obstacle in the middle of the path; with the distance alone it stopped there. Both
weights are fixed.

All RL settings are in `rl_config.json`; the command lines take only what changes from run to run
(a run's name, a track, a model). Older policies need older code: those that set the weights every
0.5 s, the barrier's among them (until Log/93), commit `b03438f`, those before the slope's weight
(until Log/91) `46cc1be`, those before the elevation map (until Log/77: the weights of a step and a roughness layer)
`5452bb7`; the layers themselves were last in commit `fe0b253`.

## Layout

**The controller**

| File | Role |
|------|------|
| `main.cpp`, `MPPIController.*`, `mppi_core.cu`, `UDP.*` | `MppiCpp.exe`: `beamng` mode for the bridge, `server` mode for the RL environment |
| `ground_model.h` | the elevation map and the car on it (wheels, underside), shared by the controller and the CUDA code |
| `config.json` | the controller's configuration: MPPI parameters, cost weights, the car on the ground, file paths (each key is documented in its `_README` block) |
| `calibration/` | etk800 system identification behind the vehicle values in `config.json` |

**One car in BeamNG**

| File | Role |
|------|------|
| `beamng_bridge.py` | starts BeamNG and `MppiCpp.exe` and drives the run with the weights of `config.json` (no PPO) |
| `beamng_frame.py` | which point of the car BeamNG reports and how big its cylinders come out, for the bridge and the RL environment |
| `beamng_pedal.py` | what the controller asks for, as BeamNG's steering, throttle and brake, for the bridge and the RL environment |
| `data/beamng_rl/scenario.json` | the scenario: obstacle circles and roughness zones; edit this one |
| `make_beamng_scenario.py` | builds the controller's scenario (obstacle list and elevation map) from `scenario.json` into the run's folder, and `preview.png` |
| `analyze_run.py` | plots a BeamNG run log |

**RL in BeamNG** (in reading order)

| File | Role |
|------|------|
| `rl_config.json`, `rl_settings.py` | every RL setting, each key explained in the file's `_comments` block; every training keeps a copy in its run folder |
| `rl_task.py` | the task: reward, episode rules, collision check, observation grid, the MPPI's UDP protocol |
| `rl_scenarios.py`, `data/beamng_rl/tracks/` | the ground of a track (BeamNG's terrain and the elevation map come from the same function); track files and the generator that writes them: `train/` (200 training tracks: layout seeds 100–199 of profile `genis`, 300–399 of `yama`), `test/` (40 test tracks the training never sees: seeds 2000–2019 and 2100–2119); `yama` tracks have very rough patches on the road with smooth ground beside them, `t2014.json` (Log/50); `jv_train/`: 162 training routes in the west half of BeamNG's Johnson Valley, `jv_test10/`, `jv_test16/`: 20 + 20 test routes in its east half, on ground up to 10° (`jv10…`) and 10–16° steep (`jv16…`), written by `beamng_level.py` (each file names the command) |
| `beamng_level.py` | the ground and the solid objects of a level that comes with BeamNG, read from its files; picks winding routes beside its rocks |
| `beamng_cars.py` | BeamNG with 8 cars, each driven by its own `MppiCpp.exe`: cars, obstacles, heightmap, real time |
| `beamng_rl_env.py` | the environment: 8 cars = 8 parallel environments; every car asks the policy for its weights at every control step |
| `train_beamng.py` | PPO training |
| `eval_beamng.py` | does the trained policy drive tracks it has never seen properly? |
| `plot_training.py` | a training's curves, round by round |

**Tests and finished measurements**

| File | Role |
|------|------|
| `kinematic_sim.py`, `stall_test.py` | the MPPI on a kinematic plant (no simulator, no RL): stall test cases |
| `experiments/` | a measurement behind the logs: `beamng_speed_test.py` (how fast BeamNG runs the loop, Log/38, 40, 53) |

## Build

Needs CMake, Visual Studio 2022 and CUDA. `build.bat` makes a Release build of
`MppiCpp.exe` in the project folder.

## Run

BeamNG (set `BNG_HOME` / `BNG_USER` at the top of `beamng_bridge.py` and `beamng_cars.py`):

```sh
python beamng_bridge.py      # real time, rough ground; the controller has its elevation map
python analyze_run.py        # plots the newest run in runs/beamng_rl/<timestamp>/
```

The bridge always runs in real time (the paused step mode was removed). `MPPI_ROUGH=0` gives flat ground.

RL in BeamNG:

```sh
python train_beamng.py --name beamng_ppo                      # PPO, 8 cars, no window; our 200 training tracks and the Johnson Valley routes in turn, 8 different per round
python train_beamng.py --name beamng_ppo                      # the same command again: goes on from the last checkpoint if it stopped early
python train_beamng.py --name beamng_ppo_own --track data/beamng_rl/tracks/train   # only our own tracks
python train_beamng.py --name beamng_ppo_t2003 --track t2003  # one track on all 8 ovals instead
python plot_training.py rl_runs/beamng_ppo                    # -> rl_runs/beamng_ppo/training.png
python eval_beamng.py --model rl_runs/beamng_ppo/final.zip    # test on the 40 unseen test tracks: one car, BeamNG window, path drawn, lap figures
python eval_beamng.py --model rl_runs/beamng_ppo/final.zip --track data/beamng_rl/tracks/jv_test10 data/beamng_rl/tracks/jv_test16   # the same in Johnson Valley
python rl_scenarios.py --seed 2003 --profile genis             # writes data/beamng_rl/tracks/t2003.json
python rl_scenarios.py --seed 100:200 --out data/beamng_rl/tracks/train   # how the training set was written (test: 2000:2020, tracks/test)
python rl_scenarios.py --seed 300:400 --profile yama --out data/beamng_rl/tracks/train   # its tracks with rough patches (test: 2100:2120)
```

Everything else (training length, reward, what the policy sees, PPO) is set in `rl_config.json`; `RL_CONFIG=<file>` makes the scripts read another file.

PPO sets every weight with a number a in [−1, 1]: −1 the lowest, 0 the centre, +1 the highest, in
between on a log scale. `rl_config.json` gives the three per weight (`action`); the centres are the
controller's own values in `config.json`.

| Weight | lowest | centre | highest | cost per step |
|--------|--------|--------|---------|---------------|
| vibration | 10 | 100 | 1000 | w · a_z², the predicted vertical acceleration [m/s²] |
| slope | 30 | 300 | 1000 | w · (pitch² + roll²) of the car on the ground [m per m] |
| position | 0.05 | 5 | 50 | w · distance² to the path [m] |
| yaw | 0.4 | 40 | 400 | w · heading error² [rad] |
| speed | 0.125 | 12.5 | 125 | w · (v − 2.5)² [m/s] |

The obstacles' weight is fixed (`config.json` `CBF_PARAMETERS`): 200 · exp(−20 h) per step within
h < 0.2 m of an obstacle, plus the barrier's direction part; a collision costs 1e9.

The MPPI's stall test cases (kinematic plant, no simulator): `python stall_test.py [case] [--mismatch]`.

## MPPI parameters

| Parameter | Description                                | Effect of Increasing                                       | Effect of Decreasing                          |
|-----------|--------------------------------------------|------------------------------------------------------------|-----------------------------------------------|
| K         | Number of trajectories sampled per step.   | Smarter, smoother driving (Low FPS).                       | Faster calculation, but "blind" behavior.     |
| T         | Prediction steps into the future.          | Better foresight for curves.                               | late reactions.                               |
| lambda    | Selectivity of the algorithm.              | "Average" behavior, sluggish response.                     | "Greedy" behavior, jerky/unstable.            |
| Sigma     | Variance of the control noise.             | Explores wider paths (can be unstable).                    | Converges to local minima (stuck).            |
| noise_correlation | How slowly a sample's noise changes along the horizon (0 = new at every step, < 1). | Samples go further to the side and find the way around. | Left and right cancel out, all samples stay near the last plan. |
| alpha     | Balance between effort vs. tracking.       | (Near 1.0): Aggressive tracking.                           | (Near 0.0): Lazy, fuel-efficient driving.     |

## Reference

- https://github.com/MizuhoAOKI/python_simple_mppi/tree/master
- The TOK 2026 paper setup (four MPPI implementations compared in BeamNG) is commit `8d726bb`.
