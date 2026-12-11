"""rl_task.py - the RL weight task: what the agent controls, what it is paid, the MPPI protocol.

The agent does not drive. Every DECISION_STEPS control steps (0.5 s) it sets two weights,
one for the obstacle layer and one for the roughness layer, and our C++/CUDA MPPI drives
with them. beamng_rl_env.py runs the task in BeamNG (8 cars, real time); kinematic_sim.py
drives the same MPPI on a kinematic plant for the stall tests (stall_test.py).

Controller: MppiCpp.exe in server mode (main.cpp), over UDP:
  -> ResetPacket        "ii256s"     load scenario.json from a directory, restart MPPI
  <- ControlPacket      "ddddi"      reset = 2 when loaded
  -> StateWeightsPacket "dddddii4d"  state + [w_obstacle, w_roughness, 0, 0]
  <- ControlPacket      "ddddi"      steer, accel, solve_ms

Reward per control step (dt = 0.05 s):
  + progress along the path [m]
  - C_TIME * dt
  - C_ROUGH * (a_z / 1 m/s^2)^2 * dt    a_z: the vertical acceleration BeamNG measures (the
                                        kinematic stall tests: C_ROUGH_MODEL * (kappa v^2)^2)
  - C_NEAR * max(0, NEAR_MARGIN - clearance)       body-to-obstacle near miss
  - C_DEV * max(0, |lateral error| - DEV_FREE)^2 * dt
and per decision - C_SMOOTH * |a - a_prev|^2.
Episode ends: lap done (+R_FINISH), collision / stuck / off-track (-R_FAIL), time limit.
Collision and near miss: clearance() below, the car's footprint box against the obstacles.

The values come from rl_config.json (rl_settings.py; its _comments explain each one).
Until Log/52 this lived in mppi_gym_env.py, next to the kinematic RL environment.
"""
import json
import math
import os

import numpy as np

from rl_scenarios import LAYER_REFERENCE, path_arclength, path_normals
from rl_settings import RL

PROJ = os.path.dirname(os.path.abspath(__file__))
WORK_DIR = os.path.join(PROJ, "rl_runs")


def load_cfg():
    """The controller's config.json and its reference path (x, y, yaw, v per row)."""
    with open(os.path.join(PROJ, "config.json")) as f:
        cfg = json.load(f)
    path = np.genfromtxt(os.path.join(PROJ, cfg["REF_PATH_FILE"]), delimiter=",", skip_header=1)
    return cfg, path


# The controller's settings (config.json), the reference path it tracks and its control step
CFG, PATH = load_cfg()
S_PATH, NORMALS, N_PATH = path_arclength(PATH), path_normals(PATH), len(PATH)
DT = float(CFG["delta_t"])         # 0.05 s

STATE_W_FMT = "dddddii4d"          # StateWeightsPacket, 80 bytes
STATE_FMT = "dddddi"               # StatePacket, 44 bytes (shutdown)
CTRL_FMT = "ddddi"                 # ControlPacket, 36 bytes
RESET_FMT = "ii256s"               # ResetPacket, 264 bytes
RESET_MAGIC = 0x31545352

DECISION_STEPS = int(RL["timing"]["decision_steps"])         # control steps per RL decision
MAX_CONTROL_STEPS = int(RL["episode"]["max_control_steps"])  # episode time limit

# The layer weights at action 0, per unit of each layer's reference value (Log/55): the cost
# at an obstacle's surface (100) and per (m/s)^2 inside the TOK paper's bump (1); found by the
# kinematic grid search (Log/23). The centre actually used, W_CENTER, divides them by the
# layers' reference values (rl_scenarios.LAYER_REFERENCE; both 1 on today's layer scale), so a
# layer written on another scale moves the centre with it.
_A = RL["action"]
BASE_W_OBS, BASE_W_ROUGH = float(_A["base_w_obs"]), float(_A["base_w_rough"])
W_CENTER = (BASE_W_OBS / LAYER_REFERENCE["obstacle"], BASE_W_ROUGH / LAYER_REFERENCE["roughness"])

# Reward coefficients
_R = RL["reward"]
C_TIME, C_ROUGH, C_NEAR, C_DEV = (float(_R[k]) for k in ("c_time", "c_rough", "c_near", "c_dev"))
# Until Log/52 the measured acceleration's weight was c_rough (10) x train.comfort (10, every
# training since Log/42); now c_rough holds the product (100). Old run folders' settings
# copies still have both, so their product is taken.
C_ROUGH *= float(RL.get("train", {}).get("comfort", 1.0))
# The MODEL acceleration kappa * v^2 is ~3x the measured one (Log/41) and keeps the kinematic
# RL's weight: the stall tests' return and the env's logged rough_model column use it.
C_ROUGH_MODEL = 10.0
C_SMOOTH = float(_R["c_smooth"])   # per decision: C_SMOOTH * |a - a_prev|^2
NEAR_MARGIN, DEV_FREE = float(_R["near_margin_m"]), float(_R["dev_free_m"])
R_FINISH, R_FAIL = float(_R["r_finish"]), float(_R["r_fail"])
_EP = RL["episode"]
STUCK_WINDOW = int(_EP["stuck_window_steps"])   # < STUCK_PROGRESS m in STUCK_WINDOW steps -> stuck
STUCK_PROGRESS = float(_EP["stuck_progress_m"])
OFF_TRACK = float(_EP["off_track_m"])
EP_TIMEOUT_S = MAX_CONTROL_STEPS * DT          # 150 s
STUCK_S = STUCK_WINDOW * DT                    # 3 s
STUCK_AFTER_S = float(_EP["stuck_after_s"])    # no stuck check before: BeamNG starts from rest

# Collision and near miss: 9 points of the car's footprint box (config.json VEHICLE_FOOTPRINT,
# the box the MPPI checks, Log/32) against the obstacle circles.
_FP = CFG.get("VEHICLE_FOOTPRINT", {})
_M = float(_FP.get("safety_margin_rate", 1.0))
VW, VL = float(_FP.get("width", 1.9)) * _M, float(_FP.get("length", 4.5)) * _M
BX = 0.5 * VL * np.array([-1., -1., -1., 0., 0., 0., 1., 1., 1.])
BY = 0.5 * VW * np.array([-1., 0., 1., 1., -1., 0., 1., 0., -1.])


def clearance(x, y, yaw, circles):
    """Shortest distance [m] from the footprint's 9 points to an obstacle's surface (circles:
    rows x, y, r); below 0 = collision. As kinematic_sim's _clearance."""
    if not len(circles):
        return float("inf")
    c, s = math.cos(yaw), math.sin(yaw)
    px, py = x + BX * c - BY * s, y + BX * s + BY * c
    d = np.hypot(px[:, None] - circles[None, :, 0],
                 py[:, None] - circles[None, :, 1]) - circles[None, :, 2]
    return float(d.min())

# Observation: layer samples along the path ahead, in the path frame
S_AHEAD = np.array(RL["observation"]["s_ahead_m"], dtype=float)
LATERAL = np.array(RL["observation"]["lateral_m"], dtype=float)
SEARCH_FWD = 200                   # path points searched ahead for the car's nearest point
