"""rl_task.py - the RL weight task: what the agent controls, what it is paid, the MPPI protocol.

The agent does not drive. Every DECISION_STEPS control steps (0.5 s) it sets five weights of
the cost our C++/CUDA MPPI drives with (W_NAMES, Log/79): the obstacles' barrier (CBF), the
vibration on the elevation map, and the tracking weights for position (x and y), heading and
speed (the terminal cost takes the same values). beamng_rl_env.py runs the task in BeamNG
(8 cars, real time); kinematic_sim.py drives the same MPPI on a kinematic plant for the stall
tests (stall_test.py).

Controller: MppiCpp.exe in server mode (main.cpp), over UDP:
  -> ResetPacket        "ii256s"     load scenario.json from a directory, restart MPPI
  <- ControlPacket      "ddddi"      reset = 2 when loaded
  -> StateWeightsPacket "dddddii8d"  state + the weights in the order of packet_weights()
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

import rl_settings
from rl_scenarios import path_arclength, path_normals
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

STATE_W_FMT = "dddddii8d"          # StateWeightsPacket, 112 bytes (80, 4 weights, until Log/60)
STATE_FMT = "dddddi"               # StatePacket, 44 bytes (shutdown)
CTRL_FMT = "ddddi"                 # ControlPacket, 36 bytes
RESET_FMT = "ii256s"               # ResetPacket, 264 bytes
RESET_MAGIC = 0x31545352

DECISION_STEPS = int(RL["timing"]["decision_steps"])         # control steps per RL decision
MAX_CONTROL_STEPS = int(RL["episode"]["max_control_steps"])  # episode time limit

# The five weights (Log/79) and the action that sets them: weight = centre x 10^(d x a) for
# the action a in [-1, 1], with d = the decades down (a < 0) or up (a > 0). The centres
# (base_w_*) are the controller's own values in config.json.
#   obstacle: the barrier around the obstacles of the list (CBF_PARAMETERS cbf_weight), i.e. how
#     much distance the car keeps; a collision is ruled out whatever it is.
#   vibration: per a_z^2 predicted on the elevation map (VIBRATION_WEIGHT).
#   position, yaw, speed: the tracking weights (stage_cost_weight); the terminal cost takes the
#     same values (the user's choice).
# obstacle and vibration span span_decades either way, the tracking weights
# tracking_decades_down / _up. Until Log/77 the first two were the weights of two cost layers
# (steps, roughness), which the elevation map replaced.
_A = RL["action"]
if "base_w_obstacle" not in _A:
    raise SystemExit(f"{rl_settings.PATH}: settings from before Log/79, when PPO set the weights "
                     "of the step and roughness layers; such a model needs the code of commit 5452bb7")
W_NAMES = ("obstacle", "vibration", "position", "yaw", "speed")
N_W = len(W_NAMES)
W_CENTER = np.array([float(_A[f"base_w_{n}"]) for n in W_NAMES])
_SPAN, _TDN, _TUP = (float(_A[k]) for k in ("span_decades", "tracking_decades_down",
                                            "tracking_decades_up"))
DEC_DOWN = np.array([_SPAN, _SPAN, _TDN, _TDN, _TDN])
DEC_UP = np.array([_SPAN, _SPAN, _TUP, _TUP, _TUP])


def to_weights(a):
    """Action (N_W numbers in [-1, 1]) -> the N_W weights."""
    a = np.clip(np.asarray(a, dtype=float), -1.0, 1.0)
    return W_CENTER * 10.0 ** (np.where(a < 0.0, DEC_DOWN, DEC_UP) * a)


def to_action(w):
    """The N_W weights -> the action that gives them (outside the range: beyond +-1)."""
    lg = np.log10(np.maximum(np.asarray(w, dtype=float), 1e-12) / W_CENTER)
    return np.where(lg < 0.0, lg / DEC_DOWN, lg / DEC_UP)


def packet_weights(w):
    """The N_W weights in the order of the StateWeightsPacket (UDP.h). Its first two slots, the
    cost layers of the policies trained until Log/77, stay 0: off."""
    obstacle, vibration, position, yaw, speed = w
    return 0.0, 0.0, position, yaw, speed, vibration, obstacle


# Reward coefficients
_R = RL["reward"]
C_TIME, C_ROUGH, C_NEAR, C_DEV = (float(_R[k]) for k in ("c_time", "c_rough", "c_near", "c_dev"))
# Until Log/52 the measured acceleration's weight was c_rough (10) x train.comfort (10, every
# training since Log/42); now c_rough holds the product (100). Old run folders' settings
# copies still have both, so their product is taken.
C_ROUGH *= float(RL.get("train", {}).get("comfort", 1.0))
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

# Observation: the places along the path ahead (path frame) where the policy reads the elevation
# map and the obstacle list
S_AHEAD = np.array(RL["observation"]["s_ahead_m"], dtype=float)
LATERAL = np.array(RL["observation"]["lateral_m"], dtype=float)
SEARCH_FWD = 200                   # path points searched ahead for the car's nearest point
