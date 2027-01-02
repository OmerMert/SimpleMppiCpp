"""kinematic_sim.py - our MPPI driving a kinematic plant, for the stall tests (stall_test.py).

No simulator and no RL: the C++ MPPI (server mode, rl_task.py's protocol) drives the
kinematic bicycle it assumes itself, optionally with model mismatch drawn once per run
(steering gain, steering delay, speed lag, yaw noise). The five weights are fixed for the
run. A run is repeatable: the layout, the mismatch and the MPPI's sampling noise all come
from its seed. Reward and episode rules are the RL task's (rl_task.py), so a run's return
means the same as in the RL evaluations.

Until Log/52 this was mppi_gym_env.MPPICostMapEnv, the kinematic RL environment of
Log/22-24. Its RL part (actions, observation, the PPO scripts) is gone; the driving, the
plant and the episode rules are unchanged.
"""
import math
import os
import socket
import struct
import subprocess
import time
from collections import deque

import numpy as np

import rl_task as E
from beamng_level import ground_under_car
from rl_scenarios import (OVAL, ScenarioGenerator, clearance, kappa_field, track_scene,
                          write_scenario)

# Model mismatch per run, drawn uniformly from these ranges (Log/22): steering gain [-],
# steering delay [control steps, both ends included], speed lag [s], yaw-rate noise [rad/s].
STEPS = 10      # control steps per call of KinematicSim.step() (0.5 s)
PLANT_RANGES = {"steer_gain": (0.85, 1.15), "delay_steps": (0, 2), "tau_v_s": (0.0, 0.3),
                "yaw_noise": (0.0, 0.02)}


class Plant:
    """Kinematic bicycle with optional model mismatch (drawn once per run).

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
            d0, d1 = PLANT_RANGES["delay_steps"]
            self.steer_gain = rng.uniform(*PLANT_RANGES["steer_gain"])
            self.delay = int(rng.integers(d0, d1 + 1))           # steps of steering delay
            self.tau_v = rng.uniform(*PLANT_RANGES["tau_v_s"])   # speed response lag [s]
            self.yaw_noise = rng.uniform(*PLANT_RANGES["yaw_noise"])   # rad/s std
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


class KinematicSim:
    """One MppiCpp.exe driving the kinematic plant around the reference path.

    reset(seed, scenario) starts a run: the scenario {'obstacles', 'roughness'} given, or
    the layout generator's draw for the seed (default profile). step() drives STEPS
    control steps with the fixed weights and returns (reward, terminated, truncated, info);
    info has the episode's statistics at the end.
    """

    def __init__(self, env_id=0, base_port=5100, randomize_plant=True, scenario_kwargs=None,
                 weights=E.W_CENTER, exe=None, seed=None):
        self.env_id = env_id
        self.cfg, self.dt, self.path = E.CFG, E.DT, OVAL
        self.randomize_plant = randomize_plant
        self.weights = tuple(weights)             # in the order of rl_task.W_NAMES
        self.gen = ScenarioGenerator(OVAL.rows, **(scenario_kwargs or {}))
        self.scn_dir = os.path.join(E.WORK_DIR, "scenarios", f"env{env_id}")

        # controller process + socket
        self.port_cpp = base_port + 2 * env_id
        self.port_py = base_port + 2 * env_id + 1
        exe = exe or os.path.join(E.PROJ, "MppiCpp.exe")
        os.makedirs(os.path.join(E.WORK_DIR, "logs"), exist_ok=True)
        self._log = open(os.path.join(E.WORK_DIR, "logs", f"cpp_env{env_id}.log"), "w")
        self.proc = subprocess.Popen([exe, str(self.port_cpp), str(self.port_py), "server"],
                                     cwd=E.PROJ, stdout=self._log, stderr=subprocess.STDOUT)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", self.port_py))
        self.addr = ("127.0.0.1", self.port_cpp)
        self.rng = np.random.default_rng(seed)
        self.scenario = None
        self.record = False            # True: keep (x, y, v) per control step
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
            if len(data) == struct.calcsize(E.CTRL_FMT):
                pkt = struct.unpack(E.CTRL_FMT, data)
                if accept(pkt):
                    return pkt

    def _load_scenario(self, scn_dir):
        pkt = struct.pack(E.RESET_FMT, E.RESET_MAGIC, 0, scn_dir.replace("\\", "/").encode()[:255])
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

    def _solve(self, t, s):
        x, y, yaw, v = s
        self.sock.sendto(struct.pack(E.STATE_W_FMT, t, x, y, yaw, v, 1, 0, *self.weights),
                         self.addr)
        _, steer, accel, solve_ms, _ = self._recv_ctrl(
            10.0, lambda p: p[4] in (0, 1) and abs(p[0] - t) < 1e-9)
        return steer, accel, solve_ms

    # --- geometry ------------------------------------------------------------------------
    def _nearest(self, x, y):
        seg = self.path.rows[self.idx:self.idx + E.SEARCH_FWD, :2]
        self.idx += int(np.argmin((seg[:, 0] - x) ** 2 + (seg[:, 1] - y) ** 2))
        return self.idx

    # --- runs ----------------------------------------------------------------------------
    def reset(self, seed=None, scenario=None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self.scenario = dict(scenario or self.gen.sample(self.rng))
        # The MPPI's sampling noise is part of the run too: drawn from the run's rng, it
        # makes a seeded run fully repeatable.
        self.scenario.setdefault("mppi_seed", int(self.rng.integers(0, 2**31 - 1)))
        self.path, self.ground = track_scene(self.scenario)
        write_scenario(self.scn_dir, self.path, self.ground, self.scenario["obstacles"],
                       self.scenario["mppi_seed"])
        self.circles = np.array(self.scenario["obstacles"], dtype=float).reshape(-1, 3)
        self._load_scenario(self.scn_dir)

        self.plant = Plant(self.cfg, self.rng, self.randomize_plant)
        p = self.path.rows[0]
        self.state = (float(p[0]), float(p[1]), float(p[2]), float(p[3]))
        self.idx, self.t, self.steps = 0, 0.0, 0
        self.progress_hist = deque([0.0], maxlen=E.STUCK_WINDOW + 1)
        self.trace = []
        self.ep = {"return": 0.0, "progress": 0.0, "rough_pen": 0.0, "slope_pen": 0.0, "near_pen": 0.0,
                   "dev_pen": 0.0, "min_clear": float("inf"), "max_az": 0.0,
                   "solve_ms": [], "outcome": None}
        return {"plant": self.plant.params()}

    def step(self):
        reward, terminated, truncated = 0.0, False, False
        for _ in range(STEPS):
            steer, accel, solve_ms = self._solve(self.t, self.state)
            self.ep["solve_ms"].append(solve_ms)
            s_before = self.path.s[self.idx]
            self.state = self.plant.step(self.state, steer, accel)
            self.t += self.dt
            self.steps += 1
            x, y, yaw, v = self.state
            if self.record:
                self.trace.append((x, y, v))
            self._nearest(x, y)
            progress = self.path.s[self.idx] - s_before
            self.progress_hist.append(self.progress_hist[-1] + progress)

            a_z = float(kappa_field(x, y, self.scenario["roughness"])) * v * v
            clear = float(clearance(x, y, yaw, self.circles))
            p, n = self.path.rows[self.idx], self.path.normals[self.idx]
            e_lat = abs((x - p[0]) * n[0] + (y - p[1]) * n[1])
            r_rough = E.C_ROUGH_MODEL * a_z ** 2 * self.dt
            stands = ground_under_car(self.ground, x, y, yaw)
            r_slope = E.C_SLOPE * float(stands["pitch"] ** 2 + stands["roll"] ** 2) * self.dt
            r_near = E.C_NEAR * max(0.0, E.NEAR_MARGIN - clear)
            r_dev = E.C_DEV * max(0.0, e_lat - E.DEV_FREE) ** 2 * self.dt
            reward += progress - E.C_TIME * self.dt - r_rough - r_slope - r_near - r_dev

            ep = self.ep
            ep["progress"] += progress
            ep["rough_pen"] += r_rough
            ep["slope_pen"] += r_slope
            ep["near_pen"] += r_near
            ep["dev_pen"] += r_dev
            ep["min_clear"] = min(ep["min_clear"], clear)
            ep["max_az"] = max(ep["max_az"], a_z)

            outcome = None
            if clear < 0.0:
                outcome = "collision"
            elif e_lat > E.OFF_TRACK:
                outcome = "off_track"
            elif (len(self.progress_hist) > E.STUCK_WINDOW and
                  self.progress_hist[-1] - self.progress_hist[0] < E.STUCK_PROGRESS):
                outcome = "stuck"
            elif self.idx >= self.path.n - 4:
                outcome = "finished"
            if outcome:
                reward += E.R_FINISH if outcome == "finished" else -E.R_FAIL
                ep["outcome"] = outcome
                terminated = True
                break
            if self.steps >= E.MAX_CONTROL_STEPS:
                ep["outcome"] = "timeout"
                truncated = True
                break

        self.ep["return"] += reward
        info = {}
        if terminated or truncated:
            ep = self.ep
            info = {"outcome": ep["outcome"], "return": ep["return"], "progress": ep["progress"],
                    "time": self.t, "rough_pen": ep["rough_pen"], "slope_pen": ep["slope_pen"],
                    "near_pen": ep["near_pen"],
                    "dev_pen": ep["dev_pen"], "min_clear": ep["min_clear"], "max_az": ep["max_az"],
                    "solve_ms_median": float(np.median(ep["solve_ms"]))}
        return float(reward), terminated, truncated, info

    def close(self):
        try:
            self.sock.sendto(struct.pack(E.STATE_FMT, 0.0, 0.0, 0.0, 0.0, 0.0, 0), self.addr)
            time.sleep(0.2)
        except OSError:
            pass
        if self.proc.poll() is None:
            self.proc.terminate()
        self.sock.close()
        self._log.close()
