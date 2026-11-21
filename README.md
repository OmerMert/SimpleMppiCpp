# SimpleMppiCpp

MPPI path-tracking controller in C++/CUDA for a car driving among obstacles and over rough
ground. It drives a soft-body car in BeamNG.tech over UDP, and a reinforcement-learning
environment (PPO) around it tunes the controller's cost layers. It started as a C++ port of
[python_simple_mppi](https://github.com/MizuhoAOKI/python_simple_mppi).

## Layout

| File | Role |
|------|------|
| `main.cpp`, `MPPIController.*`, `mppi_core.cu`, `UDP.*` | the controller, `MppiCpp.exe`: `beamng` mode for the bridge, `server` mode for the RL environment |
| `config.json` | the one configuration: MPPI parameters, layer weights, file paths (each key is documented in its `_README` block) |
| `data/beamng_rl/scenario.json` | the scenario: obstacle circles and roughness zones; edit this one |
| `make_beamng_scenario.py` | builds the controller's obstacle and roughness layers (CSV) from `scenario.json` |
| `beamng_bridge.py` | starts BeamNG and `MppiCpp.exe` and drives the run |
| `roughness.py` | roughness zones → BeamNG heightmap |
| `analyze_run.py` | plots a BeamNG run log |
| `rl_scenarios.py`, `mppi_gym_env.py` | random scenarios and the RL environment (kinematic plant, no simulator) |
| `train_agent.py`, `eval_agent.py`, `rl_overnight.py`, `plot_rl_episode.py`, `plot_training.py` | PPO training, evaluation and figures |
| `calibration/` | etk800 system identification behind the vehicle values in `config.json` |

## Build

Needs CMake, Visual Studio 2022 and CUDA. `build.bat` makes a Release build of
`MppiCpp.exe` in the project folder.

## Run

BeamNG (set `BNG_HOME` / `BNG_USER` at the top of `beamng_bridge.py`):

```sh
python beamng_bridge.py      # realtime, rough ground; the controller sees both layers
python analyze_run.py        # plots the newest run in runs/beamng_rl/<timestamp>/
```

`MPPI_MODE=step` pauses the simulation during every solve, `MPPI_ROUGH=0` gives flat ground.

RL (no simulator needed):

```sh
python rl_overnight.py --steps 1000000 --envs 6 --name ppo_residual   # train, select, test
python eval_agent.py --fixed 100 1 --seeds 2000:2100                  # a constant-weight baseline
```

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
