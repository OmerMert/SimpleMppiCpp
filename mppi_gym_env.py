"""Gymnasium environment: an RL agent picks the cost-layer weights of our C++/CUDA MPPI.

The agent does not drive. Every DECISION_STEPS control steps (0.5 s) it sets two weights,
one for the obstacle layer and one for the roughness layer; the MPPI then drives with
them. That is the "combine the cost maps with RL" idea, done as a sequential decision
problem this time: the old version (Log/20) chose one fixed weight vector per run, on an
empty map, so it could only ever learn a constant.

Plant: the kinematic bicycle the MPPI assumes, plus per-episode randomisation of steering
gain, steering delay, speed lag and yaw noise. Without it model and plant are identical,
the hard collision check never fails and the agent would learn to switch the obstacle
layer off - which is exactly the kind of weight that did not survive BeamNG last time.

Controller: MppiCpp.exe in server mode (main.cpp), over the same UDP protocol the BeamNG
bridge uses, so a trained policy can drive the real simulator without changes:
  -> ResetPacket        "ii256s"     load scenario.json from a directory, restart MPPI
  <- ControlPacket      "ddddi"      reset = 2 when loaded
  -> StateWeightsPacket "dddddii4d"  state + [w_obstacle, w_roughness, 0, 0]
  <- ControlPacket      "ddddi"      steer, accel, solve_ms

Reward per control step (dt = 0.05 s):
  + progress along the path [m]
  - C_TIME * dt                         (no time pressure -> creeping is free)
  - C_ROUGH * (a_z / 1 m/s^2)^2 * dt    a_z = kappa(x, y) * v^2, see rl_scenarios.py
  - C_NEAR * max(0, NEAR_MARGIN - clearance)       body-to-obstacle near miss
  - C_DEV * max(0, |lateral error| - DEV_FREE)^2 * dt
Episode ends: lap done (+R_FINISH), collision / stuck / off-track (-R_FAIL), time limit.
"""
import json
import math
import os
import socket
import struct
import subprocess
import time
from collections import deque

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from rl_scenarios import GRID_RES, ScenarioGenerator, kappa_at, path_arclength, path_normals

PROJ = os.path.dirname(os.path.abspath(__file__))
WORK_DIR = os.path.join(PROJ, "rl_runs")

STATE_W_FMT = "dddddii4d"          # StateWeightsPacket, 80 bytes
STATE_FMT = "dddddi"               # StatePacket, 44 bytes (shutdown)
CTRL_FMT = "ddddi"                 # ControlPacket, 36 bytes
RESET_FMT = "ii256s"               # ResetPacket, 264 bytes
RESET_MAGIC = 0x31545352

DECISION_STEPS = 10                # control steps per RL decision (0.5 s at 20 Hz)
MAX_CONTROL_STEPS = 3000           # 150 s; a clean lap of the oval is ~1250 steps

# Action -> weights, log scale: w = 10 ** (centre + span * a), a in [-1, 1].
# "absolute": the pilot's mapping (Log/22), centred mid-range, 3 and 2.5 decades wide.
# "residual": centred on the best constant weights from the grid search, +-0.75 decade
#   (x0.18 .. x5.6). The untrained policy outputs a ~ 0, so it starts AT the baseline and
#   only has to learn where deviating pays; the pilot started mid-range and never got there.
W_OBS_LOG = (1.0, 1.5)             # absolute: 0.32 .. 316
W_ROUGH_LOG = (-0.25, 1.25)        # absolute: 0.03 .. 10
BASE_W_OBS, BASE_W_ROUGH = 100.0, 1.0   # best constant, CBF on (Log/23)
RESIDUAL_SPAN = 0.75

# Reward coefficients
C_TIME, C_ROUGH, C_NEAR, C_DEV = 1.0, 10.0, 2.0, 2.0
C_SMOOTH = 0.1                     # per decision: C_SMOOTH * |a - a_prev|^2 (residual mode)
NEAR_MARGIN, DEV_FREE = 0.25, 0.5
R_FINISH, R_FAIL = 20.0, 30.0
STUCK_WINDOW, STUCK_PROGRESS = 60, 0.5      # < 0.5 m in 3 s -> stuck
OFF_TRACK = 3.0

# Observation: layer samples along the path ahead, in the path frame
S_AHEAD = np.array([0.0, 2.0, 4.0, 6.0, 8.0, 11.0, 14.0, 18.0])
LATERAL = np.array([-2.0, -1.0, 0.0, 1.0, 2.0])
SEARCH_FWD = 200


def load_cfg():
    with open(os.path.join(PROJ, "config.json")) as f:
        cfg = json.load(f)
    path = np.genfromtxt(os.path.join(PROJ, cfg["REF_PATH_FILE"]), delimiter=",", skip_header=1)
    return cfg, path


def _log_maps(mode):
    if mode == "residual":
        return ((math.log10(BASE_W_OBS), RESIDUAL_SPAN), (math.log10(BASE_W_ROUGH), RESIDUAL_SPAN))
    return W_OBS_LOG, W_ROUGH_LOG


def action_to_weights(a, mode="absolute"):
    (co, so), (cr, sr) = _log_maps(mode)
    a = np.clip(np.asarray(a, dtype=float), -1.0, 1.0)
    return 10.0 ** (co + so * a[0]), 10.0 ** (cr + sr * a[1])


def weights_to_action(w_obs, w_rough, mode="absolute"):
    (co, so), (cr, sr) = _log_maps(mode)
    return np.array([(math.log10(max(w_obs, 1e-6)) - co) / so,
                     (math.log10(max(w_rough, 1e-6)) - cr) / sr])


class Plant:
    """Kinematic bicycle with optional model mismatch (drawn once per episode).

    Same model as the MPPI (mppi_core.cu update_state_gpu): the state point sits lr metres
    ahead of the no-slip point, so in a bend it also moves sideways at lr * yaw_rate
    (config rear_axle_to_ref_point; 0 = rear-axle model; Log/33).
    """

    def __init__(self, cfg, rng, randomize):
        self.dt = float(cfg["delta_t"])
        self.L = float(cfg["wheel_base"])
        self.lr = float(cfg.get("rear_axle_to_ref_point", 0.0))
        self.max_steer = float(cfg["max_steer_abs"])
        self.max_accel = float(cfg["max_accel_abs"])
        if randomize:
            self.steer_gain = rng.uniform(0.85, 1.15)
            self.delay = int(rng.integers(0, 3))          # steps of steering delay
            self.tau_v = rng.uniform(0.0, 0.3)            # speed response lag [s]
            self.yaw_noise = rng.uniform(0.0, 0.02)       # rad/s std
        else:
            self.steer_gain, self.delay, self.tau_v, self.yaw_noise = 1.0, 0, 0.0, 0.0
        self.rng = rng
        self.queue = deque([0.0] * self.delay)
        self.accel = 0.0

    def params(self):
        return {"steer_gain": self.steer_gain, "delay": self.delay,
                "tau_v": self.tau_v, "yaw_noise": self.yaw_noise}

    def step(self, s, steer, accel):
        x, y, yaw, v = s
        steer = max(-self.max_steer, min(self.max_steer, steer))
        accel = max(-self.max_accel, min(self.max_accel, accel))
        if self.delay:
            self.queue.append(steer)
            steer = self.queue.popleft()
        if self.tau_v > 0.0:
            self.accel += (accel - self.accel) * min(1.0, self.dt / self.tau_v)
        else:
            self.accel = accel
        delta = self.steer_gain * steer
        yaw_rate = v / self.L * math.tan(delta)
        if self.yaw_noise:
            yaw_rate += self.rng.normal(0.0, self.yaw_noise)
        x += v * math.cos(yaw) * self.dt - self.lr * yaw_rate * math.sin(yaw) * self.dt
        y += v * math.sin(yaw) * self.dt + self.lr * yaw_rate * math.cos(yaw) * self.dt
        yaw += yaw_rate * self.dt
        v = max(0.0, v + self.accel * self.dt)
        return (x, y, yaw, v)


class MPPICostMapEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, env_id=0, base_port=5100, randomize_plant=True, scenario_kwargs=None,
                 fixed_weights=None, exe=None, seed=None, action_mode="residual"):
        super().__init__()
        self.env_id = env_id
        self.action_mode = action_mode
        self.cfg, self.path = load_cfg()
        self.s_path = path_arclength(self.path)
        self.normals = path_normals(self.path)
        self.n_path = len(self.path)
        self.dt = float(self.cfg["delta_t"])
        fp = self.cfg.get("VEHICLE_FOOTPRINT", {})
        m = float(fp.get("safety_margin_rate", 1.0))
        self.vw, self.vl = float(fp.get("width", 1.9)) * m, float(fp.get("length", 4.5)) * m
        self.v_ref = float(np.median(self.path[:, 3]))
        self.randomize_plant = randomize_plant
        self.fixed_weights = fixed_weights          # (w_obs, w_rough): ignore the action
        self.gen = ScenarioGenerator(self.path, **(scenario_kwargs or {}))
        self.scn_dir = os.path.join(WORK_DIR, "scenarios", f"env{env_id}")

        n_obs = 5 + 2 * len(S_AHEAD) * len(LATERAL)
        self.observation_space = spaces.Box(-np.inf, np.inf, shape=(n_obs,), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)

        # controller process + socket
        self.port_cpp = base_port + 2 * env_id
        self.port_py = base_port + 2 * env_id + 1
        exe = exe or os.path.join(PROJ, "MppiCpp.exe")
        os.makedirs(os.path.join(WORK_DIR, "logs"), exist_ok=True)
        self._log = open(os.path.join(WORK_DIR, "logs", f"cpp_env{env_id}.log"), "w")
        self.proc = subprocess.Popen([exe, str(self.port_cpp), str(self.port_py), "server"],
                                     cwd=PROJ, stdout=self._log, stderr=subprocess.STDOUT)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", self.port_py))
        self.addr = ("127.0.0.1", self.port_cpp)
        # Unseeded resets continue this stream, so every training episode is a new
        # scenario; evaluation passes explicit seeds instead (eval_agent.py).
        self.rng = np.random.default_rng(seed)
        self.scenario = None
        self.record = False            # True: keep (x, y, v, w_obs, w_rough) per control step
        self.trace = []

    # --- UDP -----------------------------------------------------------------------------
    def _recv_ctrl(self, timeout, accept):
        """Next ControlPacket for which accept(pkt) holds; anything else is stale.

        Replies are matched rather than taken in order: a ResetPacket that is resent
        during start-up can be answered twice, and a stray second ack read as the next
        control would shift every later reply by one step.
        """
        self.sock.settimeout(timeout)
        while True:
            try:
                data, _ = self.sock.recvfrom(1024)
            except ConnectionResetError:          # ICMP from a port not yet bound (Windows)
                continue
            if len(data) == struct.calcsize(CTRL_FMT):
                pkt = struct.unpack(CTRL_FMT, data)
                if accept(pkt):
                    return pkt

    def _load_scenario(self, scn_dir):
        pkt = struct.pack(RESET_FMT, RESET_MAGIC, 0, scn_dir.replace("\\", "/").encode()[:255])
        deadline = time.time() + 30.0
        while time.time() < deadline:            # the exe may still be starting up
            self.sock.sendto(pkt, self.addr)
            try:
                reset = self._recv_ctrl(0.5, lambda p: p[4] in (2, -1))[4]
            except (socket.timeout, ConnectionResetError):
                continue
            if reset == 2:
                return
            raise RuntimeError(f"controller failed to load {scn_dir} (see rl_runs/logs)")
        raise RuntimeError("controller did not answer the ResetPacket")

    def _solve(self, t, s, w_obs, w_rough):
        x, y, yaw, v = s
        self.sock.sendto(struct.pack(STATE_W_FMT, t, x, y, yaw, v, 1, 2, w_obs, w_rough, 0.0, 0.0),
                         self.addr)
        _, steer, accel, solve_ms, _ = self._recv_ctrl(
            10.0, lambda p: p[4] in (0, 1) and abs(p[0] - t) < 1e-9)
        return steer, accel, solve_ms

    # --- geometry ------------------------------------------------------------------------
    def _nearest(self, x, y):
        seg = self.path[self.idx:min(self.n_path, self.idx + SEARCH_FWD), :2]
        self.idx += int(np.argmin((seg[:, 0] - x) ** 2 + (seg[:, 1] - y) ** 2))
        return self.idx

    def _clearance(self, x, y, yaw):
        if not self.circles.size:
            return float("inf")
        bx = 0.5 * self.vl * np.array([-1., -1., -1., 0., 0., 0., 1., 1., 1.])
        by = 0.5 * self.vw * np.array([-1., 0., 1., 1., -1., 0., 1., 0., -1.])
        c, s = math.cos(yaw), math.sin(yaw)
        px, py = x + bx * c - by * s, y + bx * s + by * c
        d = np.hypot(px[:, None] - self.circles[None, :, 0],
                     py[:, None] - self.circles[None, :, 1]) - self.circles[None, :, 2]
        return float(d.min())

    def _sample_layers(self):
        g = self.gen
        s0 = self.s_path[self.idx]
        j = np.searchsorted(self.s_path, np.minimum(s0 + S_AHEAD, self.s_path[-1]))
        j = np.minimum(j, self.n_path - 1)
        pts = self.path[j, None, :2] + LATERAL[None, :, None] * self.normals[j, None, :]
        c = np.clip(((pts[..., 0] - g.x_min) / GRID_RES).astype(int), 0, g.cols - 1)
        r = np.clip(((pts[..., 1] - g.y_min) / GRID_RES).astype(int), 0, g.rows - 1)
        return self.obs_layer[r, c].ravel(), self.rough_layer[r, c].ravel()

    def _obs(self):
        x, y, yaw, v = self.state
        p = self.path[self.idx]
        e_lat = float((x - p[0]) * self.normals[self.idx, 0] + (y - p[1]) * self.normals[self.idx, 1])
        e_yaw = (yaw - p[2] + math.pi) % (2.0 * math.pi) - math.pi
        o, r = self._sample_layers()
        head = [v / self.v_ref, e_lat / 2.0, e_yaw / 0.5,
                *weights_to_action(*self.weights, mode=self.action_mode)]
        return np.concatenate([head, o, 0.5 * r]).astype(np.float32), e_lat

    # --- gym API -------------------------------------------------------------------------
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self.scenario = dict((options or {}).get("scenario") or self.gen.sample(self.rng))
        # The MPPI's sampling noise is part of the episode too: drawn from the episode rng,
        # it makes a seeded episode fully repeatable, so strategies are compared on exactly
        # the same run conditions.
        self.scenario.setdefault("mppi_seed", int(self.rng.integers(0, 2**31 - 1)))
        self.gen.write(self.scenario, self.scn_dir)
        self.obs_layer = self.gen.obstacle_layer(self.scenario["obstacles"])
        self.rough_layer = self.gen.roughness_layer(self.scenario["roughness"])
        self.circles = np.array(self.scenario["obstacles"], dtype=float).reshape(-1, 3)
        self._load_scenario(self.scn_dir)

        self.plant = Plant(self.cfg, self.rng, self.randomize_plant)
        p = self.path[0]
        self.state = (float(p[0]), float(p[1]), float(p[2]), float(p[3]))
        self.idx, self.t, self.steps = 0, 0.0, 0
        self.weights = self.fixed_weights or action_to_weights([0.0, 0.0], self.action_mode)
        self.prev_action = np.zeros(2)
        self.progress_hist = deque([0.0], maxlen=STUCK_WINDOW + 1)
        self.trace = []
        self.ep = {"return": 0.0, "progress": 0.0, "rough_pen": 0.0, "near_pen": 0.0,
                   "dev_pen": 0.0, "smooth_pen": 0.0, "min_clear": float("inf"), "max_az": 0.0,
                   "solve_ms": [], "outcome": None, "w_obs": [], "w_rough": []}
        obs, _ = self._obs()
        return obs, {"plant": self.plant.params()}

    def step(self, action):
        reward, terminated, truncated = 0.0, False, False
        if self.fixed_weights is None:
            a = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
            self.weights = action_to_weights(a, self.action_mode)
            # Smoothness: switching the weights back and forth is what made the pilot's
            # policy stop in front of an obstacle (Log/22); a change has to pay for itself.
            if self.action_mode == "residual":
                r_smooth = C_SMOOTH * float(np.sum((a - self.prev_action) ** 2))
                reward -= r_smooth
                self.ep["smooth_pen"] += r_smooth
            self.prev_action = a
        w_obs, w_rough = self.weights
        self.ep["w_obs"].append(w_obs)
        self.ep["w_rough"].append(w_rough)

        for _ in range(DECISION_STEPS):
            steer, accel, solve_ms = self._solve(self.t, self.state, w_obs, w_rough)
            self.ep["solve_ms"].append(solve_ms)
            s_before = self.s_path[self.idx]
            self.state = self.plant.step(self.state, steer, accel)
            self.t += self.dt
            self.steps += 1
            x, y, yaw, v = self.state
            if self.record:
                self.trace.append((x, y, v, w_obs, w_rough))
            self._nearest(x, y)
            progress = self.s_path[self.idx] - s_before
            self.progress_hist.append(self.progress_hist[-1] + progress)

            a_z = kappa_at(x, y, self.scenario["roughness"]) * v * v
            clear = self._clearance(x, y, yaw)
            p = self.path[self.idx]
            e_lat = abs((x - p[0]) * self.normals[self.idx, 0] + (y - p[1]) * self.normals[self.idx, 1])
            r_rough = C_ROUGH * a_z ** 2 * self.dt
            r_near = C_NEAR * max(0.0, NEAR_MARGIN - clear)
            r_dev = C_DEV * max(0.0, e_lat - DEV_FREE) ** 2 * self.dt
            reward += progress - C_TIME * self.dt - r_rough - r_near - r_dev

            ep = self.ep
            ep["progress"] += progress
            ep["rough_pen"] += r_rough
            ep["near_pen"] += r_near
            ep["dev_pen"] += r_dev
            ep["min_clear"] = min(ep["min_clear"], clear)
            ep["max_az"] = max(ep["max_az"], a_z)

            outcome = None
            if clear < 0.0:
                outcome = "collision"
            elif e_lat > OFF_TRACK:
                outcome = "off_track"
            elif (len(self.progress_hist) > STUCK_WINDOW and
                  self.progress_hist[-1] - self.progress_hist[0] < STUCK_PROGRESS):
                outcome = "stuck"
            elif self.idx >= self.n_path - 4:
                outcome = "finished"
            if outcome:
                reward += R_FINISH if outcome == "finished" else -R_FAIL
                ep["outcome"] = outcome
                terminated = True
                break
            if self.steps >= MAX_CONTROL_STEPS:
                ep["outcome"] = "timeout"
                truncated = True
                break

        self.ep["return"] += reward
        obs, _ = self._obs()
        info = {}
        if terminated or truncated:
            ep = self.ep
            info["episode_stats"] = {
                "outcome": ep["outcome"], "return": ep["return"], "progress": ep["progress"],
                "time": self.t, "rough_pen": ep["rough_pen"], "near_pen": ep["near_pen"],
                "dev_pen": ep["dev_pen"], "smooth_pen": ep["smooth_pen"],
                "min_clear": ep["min_clear"], "max_az": ep["max_az"],
                "solve_ms_median": float(np.median(ep["solve_ms"])),
                "w_obs_mean": float(np.mean(ep["w_obs"])),
                "w_rough_mean": float(np.mean(ep["w_rough"]))}
            info.update(info["episode_stats"])        # flat keys for SB3's Monitor
        return obs, float(reward), terminated, truncated, info

    def close(self):
        try:
            self.sock.sendto(struct.pack(STATE_FMT, 0.0, 0.0, 0.0, 0.0, 0.0, 0), self.addr)
            time.sleep(0.2)
        except OSError:
            pass
        if self.proc.poll() is None:
            self.proc.terminate()
        self.sock.close()
        self._log.close()
