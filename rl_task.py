"""rl_task.py - the RL weight task: what the agent controls, what it is paid, the MPPI protocol.

The agent does not drive. Every DECISION_STEPS control steps (0.5 s) it sets six weights of
the cost our C++/CUDA MPPI drives with (W_NAMES, Log/79, Log/92): the obstacles' barrier (CBF),
the vibration and the slope on the elevation map, and the tracking weights for position (x and
y), heading and speed (the terminal cost takes the same values). beamng_rl_env.py runs the task in BeamNG
(8 cars, real time); kinematic_sim.py drives the same MPPI on a kinematic plant for the stall
tests (stall_test.py).

Controller: MppiCpp.exe in server mode (main.cpp), over UDP:
  -> ResetPacket        "ii256s"     load scenario.json from a directory, restart MPPI
  <- ControlPacket      "ddddi"      reset = 2 when loaded
  -> StateWeightsPacket "dddddii6d"  state + the six weights in the order of W_NAMES
  <- ControlPacket      "ddddi"      steer, accel, solve_ms

Reward per control step (dt = 0.05 s):
  + progress along the path [m]
  - C_TIME * dt
  - C_ROUGH * (a_z / 1 m/s^2)^2 * dt    a_z: the car's upward acceleration as BeamNG measures it (the
                                        kinematic stall tests: C_ROUGH_MODEL * (kappa v^2)^2)
  - C_SLOPE * slope^2 * dt              slope: how steep the car stands [m per m], slope^2 =
                                        pitch^2 + roll^2 as in the MPPI's slope cost (Log/92)
  - C_NEAR * max(0, NEAR_MARGIN - clearance)       body-to-obstacle near miss
  - C_DEV * max(0, |lateral error| - DEV_FREE)^2 * dt
and per decision - C_SMOOTH * |a - a_prev|^2.
Episode ends: lap done (+R_FINISH), collision / stuck / off-track (-R_FAIL), time limit.
Collision and near miss: rl_scenarios.clearance, the car's body against the obstacles.

The values come from rl_config.json (rl_settings.py; its _comments explain each one).
Until Log/52 this lived in mppi_gym_env.py, next to the kinematic RL environment.
"""
import json
import math
import os

import numpy as np

import rl_settings
from rl_settings import RL

PROJ = os.path.dirname(os.path.abspath(__file__))
WORK_DIR = os.path.join(PROJ, "rl_runs")


# The controller's settings (config.json) and its control step
with open(os.path.join(PROJ, "config.json"), encoding="utf-8") as _f:
    CFG = json.load(_f)
DT = float(CFG["delta_t"])         # 0.05 s

STATE_W_FMT = "dddddii6d"          # StateWeightsPacket, 96 bytes
STATE_FMT = "dddddi"               # StatePacket, 44 bytes (shutdown)
CTRL_FMT = "ddddi"                 # ControlPacket, 36 bytes
RESET_FMT = "ii256s"               # ResetPacket, 264 bytes
RESET_MAGIC = 0x31545352

DECISION_STEPS = int(RL["timing"]["decision_steps"])         # control steps per RL decision
MAX_CONTROL_STEPS = int(RL["episode"]["max_control_steps"])  # episode time limit

# The six weights (Log/79, Log/92) and the action a in [-1, 1] that sets each: rl_config.json's
# action section gives [lowest, centre, highest] = a -1, 0, +1, in between on a log scale:
# weight = centre x 10^(d x a), d = the decades down (a < 0) or up (a > 0). The centres are the
# controller's own values in config.json.
#   obstacle: the barrier around the obstacles of the list (CBF_PARAMETERS cbf_weight), i.e. how
#     much distance the car keeps; a collision is ruled out whatever it is.
#   vibration: per a_z^2 predicted on the elevation map (VIBRATION_WEIGHT).
#   slope: per pitch^2 + roll^2 of the car standing on that map (SLOPE_WEIGHT).
#   position, yaw, speed: the tracking weights (stage_cost_weight); the terminal cost takes the
#     same values (the user's choice).
_A = RL["action"]
if "slope" not in _A:
    raise SystemExit(f"{rl_settings.PATH}: settings from before Log/92, when PPO set five weights "
                     "or fewer; such a model needs the code of commit 46cc1be, or of 5452bb7 if it "
                     "is from before Log/79")
W_NAMES = ("obstacle", "vibration", "slope", "position", "yaw", "speed")
N_W = len(W_NAMES)
W_LOW, W_CENTER, W_HIGH = np.array([_A[n] for n in W_NAMES], dtype=float).T
DEC_DOWN, DEC_UP = np.log10(W_CENTER / W_LOW), np.log10(W_HIGH / W_CENTER)


def to_weights(a):
    """Action (N_W numbers in [-1, 1]) -> the N_W weights."""
    a = np.clip(np.asarray(a, dtype=float), -1.0, 1.0)
    return W_CENTER * 10.0 ** (np.where(a < 0.0, DEC_DOWN, DEC_UP) * a)


def to_action(w):
    """The N_W weights -> the action that gives them (outside the range: beyond +-1)."""
    lg = np.log10(np.maximum(np.asarray(w, dtype=float), 1e-12) / W_CENTER)
    return np.where(lg < 0.0, lg / DEC_DOWN, lg / DEC_UP)


# Reward coefficients
_R = RL["reward"]
C_TIME, C_ROUGH, C_SLOPE, C_NEAR, C_DEV = (
    float(_R[k]) for k in ("c_time", "c_rough", "c_slope", "c_near", "c_dev"))
# The MODEL acceleration kappa * v^2 is ~3x the measured one (Log/41) and keeps the kinematic
# RL's weight: the stall tests' return uses it.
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

# Observation: the places along the path ahead (path frame) where the policy reads the elevation
# map and the obstacle list
S_AHEAD = np.array(RL["observation"]["s_ahead_m"], dtype=float)
LATERAL = np.array(RL["observation"]["lateral_m"], dtype=float)
SEARCH_FWD = 200                   # path points searched ahead for the car's nearest point
