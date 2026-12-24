"""
beamng_rl_env.py - the RL weight task in BeamNG, in real time (Log/42).

The RL task (rl_task.py) with BeamNG's etk800 as the car: every 0.5 s of simulated time
the agent sets the obstacle and roughness layer weights of our MPPI, and the MPPI drives
with them.

  * 8 cars in one BeamNG = 8 parallel environments (a stable-baselines3 VecEnv). Each car
    runs the bridge's realtime loop in its own thread (CarWorker: read state, solve, send
    control; Log/40). At every 0.5 s tick the main thread hands out the new weights and
    collects rewards and observations. Nothing steps the simulation. The BeamNG side
    (cars, their MPPIs, obstacles, heightmap) is in beamng_cars.py.
  * Tracks: a track file or a folder of them (rl_scenarios.load_tracks). One track goes on
    all 8 ovals. With a folder (tracks/train, Log/57) every round gives each oval a
    different track, drawn at random from the set, so PPO meets many tracks; the test then
    uses tracks it never saw (tracks/test). A car whose episode ends is put back on its
    start and goes again. Every round_s simulated seconds the scenario is loaded again
    (~45 s); episodes cut by that count as truncated, so PPO bootstraps them.
  * Reward: rl_task's terms. The roughness penalty uses the vertical acceleration BeamNG
    measures (GForces gz2 minus gravity), not the model kappa * v^2, which overestimates it
    ~3x (Log/41); the model value is logged next to it (weighted with C_ROUGH_MODEL).
  * Observation (OBS_DIM numbers): speed, lateral and heading error, the current weights
    (as actions), both layers sampled on a grid ahead (rl_task.S_AHEAD x LATERAL, in
    reference units, Log/55, times OBS_LAYER_SCALE), the measured vibration (RMS of that
    acceleration over the last 0.5 s) and, with obs_hz, the car's control rate (Log/45).
  * Layers (Log/60): the elevation map's step layer (rl_scenarios.step_layer; the obstacle
    layer until Log/59) and the roughness layer, both in the TOK bump's vertical-acceleration
    units; the controller weights both by v^2.
  * Action: rl_task.N_W = 5 numbers in [-1, 1] (Log/60): the step and roughness layer weights
    and the MPPI's tracking weights for position, heading and speed (rl_task.to_weights).
  * Time: simulated seconds throughout (BeamNG's Timer, sampled by the main thread). The
    simulation is paused only while PPO updates its network (pause() / resume()).
"""
import math
import os
import threading
import time
from collections import deque

import numpy as np
from beamngpy import BeamNGpy
from beamngpy.sensors import GForces, Timer
from gymnasium import spaces
from stable_baselines3.common.vec_env import VecEnv

import rl_task as E
from beamng_cars import (BNG_HOME, BNG_USER, FPS, N_CARS, SLOTS, WATCH, Car, Mppi, append_row,
                         build_heightmap_slots, ground_z, load_layout_scenario,
                         read_fps_settings, restore_fps_settings, set_nominal_frame,
                         set_realtime, setup_ground)
from rl_scenarios import (LAYER_REFERENCE, GRID_RES, ScenarioGenerator, dilate, kappa_at,
                          load_tracks)
from rl_settings import RL

# The settings come from rl_config.json (rl_settings.py; its _comments explain each one).
DECISION_S = E.DECISION_STEPS * E.DT             # 0.5 s
SETTLE_S = float(RL["timing"]["settle_s"])        # a restarted car drops ~0.5 m and settles
GRACE_S = float(RL["timing"]["grace_s"])          # no roughness penalty right after the start
ROUND_S = float(RL["train"]["round_s"])           # simulated seconds with the same 8 layouts
VIB_SCALE = float(RL["observation"]["vib_scale"])     # m/s^2 -> observation units
BASE_W = E.W_CENTER                               # the weights at action 0 (rl_task, Log/60)
LAYER_REF = (LAYER_REFERENCE["step"], LAYER_REFERENCE["roughness"])   # both 1 today
# Both layers in the observation, in reference units times this: a 8 cm curb's edge and
# 3 m bumps of 0.15 m (both ~6.5) read ~1.3; until Log/59 the roughness had 0.5, the
# obstacle layer (0..1) 1.
OBS_LAYER_SCALE = 0.2
OBS_DIM = 3 + E.N_W + 2 * len(E.S_AHEAD) * len(E.LATERAL) + 1
RATE_EMA = float(RL["observation"]["rate_ema"])   # obs_hz: weight of the newest 0.5 s window
PATH, S_PATH, NORMALS, N_PATH = E.PATH, E.S_PATH, E.NORMALS, E.N_PATH
V_REF = float(np.median(PATH[:, 3]))
FAIL = ("collision", "off_track", "stuck")
# (t, mx, my, myaw, v, gz2, clear, e_lat, prog, idx, az_model, solve_ms) at the start
START = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, float("inf"), 0.0, 0.0, 0, 0.0, 0.0)
EP_KEYS = ("round", "car", "track", "outcome", "return", "progress", "time",
           "rough_meas", "rough_model", "near_pen", "dev_pen", "smooth_pen", "e_max", "min_clear",
           "vib_max", *(f"w_{n}_mean" for n in E.W_NAMES), "decisions", "hz", "err")
to_weights, to_action = E.to_weights, E.to_action  # action <-> the N_W weights (rl_task)


def layer_samples(gen, layers, idx):
    """Both layers on a grid ahead of the car, in the path frame (rl_task.S_AHEAD x LATERAL)."""
    s0 = S_PATH[idx]
    j = np.minimum(np.searchsorted(S_PATH, np.minimum(s0 + E.S_AHEAD, S_PATH[-1])), N_PATH - 1)
    pts = PATH[j, None, :2] + E.LATERAL[None, :, None] * NORMALS[j, None, :]
    c = np.clip(((pts[..., 0] - gen.x_min) / GRID_RES).astype(int), 0, gen.cols - 1)
    r = np.clip(((pts[..., 1] - gen.y_min) / GRID_RES).astype(int), 0, gen.rows - 1)
    return layers[0][r, c].ravel(), layers[1][r, c].ravel()


class SimClock:
    """Simulated time for the car threads. The main thread samples BeamNG's Timer; the
    threads extrapolate with the measured rate. Frozen while the sim is paused."""

    def __init__(self):
        self.lock = threading.Lock()
        self.wall, self.sim, self.rate, self.frozen = time.perf_counter(), 0.0, 1.0, True

    def sample(self, wall, sim):
        with self.lock:
            if not self.frozen and wall - self.wall > 0.2:
                r = (sim - self.sim) / (wall - self.wall)
                self.rate = float(np.clip(0.7 * self.rate + 0.3 * r, 0.3, 1.2))
            self.wall, self.sim = wall, sim

    def anchor(self, wall, sim):
        with self.lock:
            self.wall, self.sim, self.frozen = wall, sim, False

    def freeze(self, sim):
        with self.lock:
            self.sim, self.frozen = sim, True

    def now(self):
        with self.lock:
            if self.frozen:
                return self.sim
            return self.sim + (time.perf_counter() - self.wall) * self.rate


class CarWorker(threading.Thread):
    """One car: the bridge's realtime loop plus the env's end-of-episode rules. Modes:
    start (MPPI reset, settle) -> drive -> done (parked; the main thread restarts it)."""

    def __init__(self, k, mppi, clock):
        super().__init__(daemon=True)
        self.k, self.mppi, self.clock = k, mppi, clock
        self.car, self.lay_dir, self.track = None, None, ""
        self.circles, self.zones, self.layers = np.zeros((0, 3)), [], None
        self.obs_layers = None        # what the policy samples: the step layer dilated (Log/62)
        self.rough_scale = None       # (grid, x_min, y_min): bump scale near curbs, blocks (Log/58)
        self.g_ref = -9.805
        self.weights = BASE_W
        self.mode, self.outcome, self.err = "idle", None, None
        self.lock = threading.Lock()
        self.buf, self.last, self.new_episode = [], START, False
        self.go, self.parked = threading.Event(), threading.Event()
        self.quit, self.seq, self.loops = False, 0, 0
        self.trace = None     # eval_beamng.py: a list, every control loop of the episode

    def run(self):
        while not self.quit:
            if not self.go.is_set():
                self.parked.set()
                self.go.wait()
                self.parked.clear()
                continue
            try:
                if self.mode == "start":
                    self._start()
                elif self.mode == "drive":
                    self._loop()
                else:
                    time.sleep(0.005)
            except Exception as e:                     # MPPI or BeamNG trouble: end it
                self.err = f"{type(e).__name__}: {e}"
                with self.lock:
                    self.mode, self.outcome = "done", "error"
        self.parked.set()

    def _rough_scale(self, mx, my):
        """The bumps' scale here: 0 on a curb or low block, fading in beside it (Log/58)."""
        if self.rough_scale is None:
            return 1.0
        grid, x_min, y_min = self.rough_scale
        c, r = int((mx - x_min) / GRID_RES), int((my - y_min) / GRID_RES)
        return float(grid[r, c]) if 0 <= r < grid.shape[0] and 0 <= c < grid.shape[1] else 1.0

    def _start(self):
        self.mppi.load(self.lay_dir)                  # this layout, MPPI state reset
        self.car.steer, self.car.integ = 0.0, 0.0
        self.car.veh.control(throttle=0.0, brake=0.0, steering=0.0, parkingbrake=0.0)
        t_end = self.clock.now() + SETTLE_S
        while self.clock.now() < t_end:
            if self.quit or not self.go.is_set():
                return                                 # paused: settle again afterwards
            time.sleep(0.01)
        self.idx, self.prog, self.hist, self.loops = 0, 0.0, deque(), 0
        self.t0 = self.clock.now()
        with self.lock:
            self.buf, self.last, self.new_episode = [], START, True
            self.mode = "drive"

    def _loop(self):
        car = self.car
        car.veh.sensors.poll("state", "gforces")
        t = self.clock.now() - self.t0
        s = car.mppi_state()
        gz2 = float(car.veh.sensors["gforces"]["gz2"])
        self.seq += 1
        wts = self.weights                            # the weights this solve uses
        r = self.mppi.solve(float(self.seq), s, wts)
        car.veh.control(**car.command(r[1], r[2], s[3]))
        mx, my, myaw, v = s
        seg = PATH[self.idx:min(N_PATH, self.idx + E.SEARCH_FWD), :2]
        new = self.idx + int(np.argmin((seg[:, 0] - mx) ** 2 + (seg[:, 1] - my) ** 2))
        self.prog += S_PATH[new] - S_PATH[self.idx]
        self.idx = new
        p = PATH[new]
        e_lat = (mx - p[0]) * NORMALS[new, 0] + (my - p[1]) * NORMALS[new, 1]
        clear = E.clearance(mx, my, myaw, self.circles)
        az_model = self._rough_scale(mx, my) * kappa_at(mx, my, self.zones) * v * v
        rec = (t, mx, my, myaw, v, gz2, clear, e_lat, self.prog, new, az_model, r[3])
        self.loops += 1
        if self.trace is not None:
            self.trace.append(rec + tuple(wts))
        self.hist.append((t, self.prog))
        while t - self.hist[0][0] > E.STUCK_S:
            self.hist.popleft()
        outcome = None
        if clear < 0.0:
            outcome = "collision"
        elif abs(e_lat) > E.OFF_TRACK:
            outcome = "off_track"
        elif (t > E.STUCK_AFTER_S and t - self.hist[0][0] > E.STUCK_S - 0.1
              and self.prog - self.hist[0][1] < E.STUCK_PROGRESS):
            outcome = "stuck"
        elif new >= N_PATH - 4:
            outcome = "finished"
        elif t > E.EP_TIMEOUT_S:
            outcome = "timeout"
        with self.lock:
            self.buf.append(rec)
            self.last = rec
            if outcome:
                self.mode, self.outcome = "done", outcome
        if outcome:
            car.veh.control(throttle=0.0, brake=0.5, steering=0.0, parkingbrake=1.0)


class BeamNGVecEnv(VecEnv):
    def __init__(self, run_dir, track, round_s=ROUND_S, start_action=None, obs_hz=False,
                 headless=True, seed=0):
        # obs_hz: one more observation, the car's control rate (Log/45). In real time the
        # machine's speed moves the reward more than the weights do (Log/44: 1 Hz ~ 5 points
        # per round); with the rate in its input PPO's value network can account for it.
        # Off by default: the Log/42 and Log/44 models see the observation they were trained on.
        self.obs_hz = bool(obs_hz)
        self.obs_dim = OBS_DIM + int(self.obs_hz)
        super().__init__(N_CARS, spaces.Box(-np.inf, np.inf, (self.obs_dim,), np.float32),
                         spaces.Box(-1.0, 1.0, (E.N_W,), np.float32))
        self.run_dir = run_dir
        os.makedirs(os.path.join(run_dir, "layouts"), exist_ok=True)
        # The layers' grid; the generator's random draw is not used here (Log/52).
        self.gen = ScenarioGenerator(PATH)
        # track: a track file or a folder of track files (path, name or layout seed;
        # rl_scenarios.load_tracks), a loaded track, or a list of loaded tracks. One track:
        # every round puts it on all 8 ovals. Several: every round draws 8 of them, one per
        # oval, with this seed (_draw_tracks).
        if isinstance(track, dict):
            self.tracks = [track]
        elif isinstance(track, (list, tuple)):
            self.tracks = list(track)
        else:
            self.tracks = load_tracks(track)
        self.rng = np.random.default_rng(seed)
        self.round_s = round_s
        # The weights every episode starts with: the first observation shows them and the
        # first decision's smoothness penalty is measured from them. 0 = BASE_W. A training
        # from a deliberately wrong start (Log/44) sets them to the policy's initial action,
        # so that it differs from the first training only in the start point.
        if start_action is None:
            start_action = np.zeros(E.N_W)
        self.start_action = np.clip(np.asarray(start_action, dtype=float), -1.0, 1.0)
        if self.start_action.shape != (E.N_W,):
            raise ValueError(f"start_action: {E.N_W} numbers ({', '.join(E.W_NAMES)}), "
                             f"not {list(self.start_action)} (two until Log/60)")
        self.w_start = to_weights(self.start_action)
        self.clock = SimClock()
        if os.name == "nt":                            # no standby while training (Log/41)
            import ctypes
            ctypes.windll.kernel32.SetThreadExecutionState(0x80000000 | 0x00000001 | 0x00000002)
        if not WATCH.is_alive():
            WATCH.start()
        WATCH.beat("BeamNG env start")
        self.fps_snap = read_fps_settings()
        self.mppis = [Mppi(k, run_dir) for k in range(N_CARS)]
        # headless: no window (training and evaluation). False only for screenshots (Log/46).
        self.bng = BeamNGpy("localhost", 25252, home=BNG_HOME, user=BNG_USER,
                            headless=headless)
        self.bng.open()
        if not headless:                               # the window's main menu pauses the sim when it
            time.sleep(8)                              # appears; during a scenario start the car then
                                                       # never moves (Log/77)
        WATCH.bng = self.bng
        self.bng.settings.set_particles_enabled(False)  # dust slowed every frame (Log/41)
        self.workers = [CarWorker(k, m, self.clock) for k, m in enumerate(self.mppis)]
        for w in self.workers:
            w.start()
        self.cars, self.hmap, self.round, self.started, self.paused = None, None, 0, False, True
        self.round_t0 = self.t_tick = 0.0
        self.actions = np.zeros((N_CARS, 2))
        self.prev_a = np.zeros((N_CARS, E.N_W))
        self.prev_rec = [START] * N_CARS
        self.vib = np.zeros(N_CARS)
        self.rate = np.full(N_CARS, 25.0)              # control loops per sim second, smoothed
        self.ep = [self._new_ep() for _ in range(N_CARS)]
        self.recent = deque(maxlen=200)                # finished episodes, for progress lines
        self.ep_csv = os.path.join(run_dir, "episodes_beamng.csv")
        self.rounds_csv = os.path.join(run_dir, "rounds.csv")
        self.round_wall0 = time.perf_counter()
        self.load_s = 0.0
        self.n_errors = np.zeros(N_CARS, dtype=int)
        # eval_beamng.py: a car drives its layout once, then waits parked ("hold") until
        # the evaluation starts the next round. Training restarts it at once.
        self.restart_cars = True
        self.hold = np.zeros(N_CARS, dtype=bool)

    # ------------------------------------------------------------ BeamNG clock and pausing
    def _poll_sim(self):
        w0 = time.perf_counter()
        self.cars[0].veh.sensors.poll("timer")
        return (w0 + time.perf_counter()) / 2.0, float(self.cars[0].veh.sensors["timer"]["time"])

    def _park_all(self):
        for w in self.workers:
            w.go.clear()
        for w in self.workers:
            w.parked.wait(timeout=15)
        if self.cars is not None:
            self.bng.control.pause()
            self.clock.freeze(self._poll_sim()[1])

    def pause(self):
        """Called before PPO trains on a rollout: no car drives without decisions."""
        if not self.paused:
            self._park_all()
            self.paused = True
            self.pause_wall0 = time.perf_counter()

    def resume(self):
        if self.paused and self.cars is not None:
            self.paused_wall += time.perf_counter() - getattr(self, "pause_wall0", time.perf_counter())
            self.bng.control.resume()
            self.clock.anchor(*self._poll_sim())
            for w in self.workers:
                w.go.set()
            self.paused = False

    def paused_wall_excluded(self):
        """Wall seconds of this round's driving (PPO-update pauses left out)."""
        return time.perf_counter() - self.round_wall0 - getattr(self, "paused_wall", 0.0)

    def _wait_until(self, target):
        while True:
            WATCH.beat()
            wall, sim = self._poll_sim()
            self.clock.sample(wall, sim)
            if sim >= target - 0.005:
                return sim
            time.sleep(min(0.02, max(0.0, 0.5 * (target - sim))))

    # ------------------------------------------------------------ rounds and restarts
    def _draw_tracks(self):
        """The 8 ovals' tracks for a new round: the one track everywhere, or 8 different ones
        drawn from the set (repeats only if it holds fewer than 8)."""
        if len(self.tracks) == 1:
            return self.tracks * N_CARS
        idx = self.rng.choice(len(self.tracks), N_CARS, replace=len(self.tracks) < N_CARS)
        return [self.tracks[i] for i in idx]

    def _new_round(self, tracks=None):
        """Loads the scenario: tracks = the 8 cars' tracks (loaded track dicts; the
        evaluation passes them), by default _draw_tracks()."""
        if self.cars is not None:                      # how the round that ends went
            sim = self.clock.now() - self.round_t0
            wall = self.paused_wall_excluded()
            append_row(self.rounds_csv, dict(round=self.round, load_s=round(self.load_s, 1),
                                               sim_s=round(sim, 1), wall_s=round(wall, 1),
                                               sim_per_wall=round(sim / max(wall, 1e-6), 4)))
        t_load = time.perf_counter()
        self._park_all()
        self.paused = True
        self.round += 1
        WATCH.beat(f"round {self.round}")
        lay = []
        for k, trk in enumerate(tracks or self._draw_tracks()):
            scn = {"obstacles": trk["obstacles"], "roughness": trk["roughness"],
                   "mppi_seed": int(trk["mppi_seed"])}
            if trk.get("elevation"):                   # curbs and low blocks (Log/58)
                scn["elevation"] = trk["elevation"]
            d = self.gen.write(scn, os.path.join(self.run_dir, "layouts",
                                                 f"r{self.round:04d}_c{k}"))
            lay.append((trk["name"], scn, d))
        circles = [np.array(s["obstacles"], dtype=float).reshape(-1, 3) for _, s, _ in lay]
        zones = [[tuple(z) for z in s["roughness"]] for _, s, _ in lay]
        feats = [s.get("elevation", []) for _, s, _ in lay]
        cars = [Car(k, *SLOTS[k]) for k in range(N_CARS)]
        for c in cars:
            c.veh.sensors.attach("gforces", GForces())
        load_layout_scenario(self.bng, f"rl_r{self.round}", cars, circles)
        cars[0].veh.sensors.attach("timer", Timer())
        self.hmap = build_heightmap_slots(zones, feats)
        setup_ground(self.bng, cars, self.hmap)      # import, every car on its start
        for c in cars:
            set_nominal_frame(c)
        self.cars = cars
        for k, w in enumerate(self.workers):
            c = cars[k]
            c.veh.sensors.poll("gforces")
            g = float(c.veh.sensors["gforces"]["gz2"])
            w.car, w.track, w.lay_dir = c, lay[k][0], lay[k][2]
            w.circles, w.zones = circles[k], zones[k]
            w.layers = (self.gen.step_layer(feats[k], lay[k][1]["obstacles"]),
                        self.gen.roughness_layer(lay[k][1]["roughness"], feats[k]))
            # the policy sees the step layer widened by one cell (rl_scenarios.dilate, Log/62)
            w.obs_layers = (dilate(w.layers[0]), w.layers[1])
            w.rough_scale = ((self.gen.roughness_fade(self.gen.gx, self.gen.gy, feats[k]),
                              self.gen.x_min, self.gen.y_min) if feats[k] else None)
            w.g_ref = g if abs(g + 9.805) < 0.3 else -9.805
            self._arm(k)
        set_realtime(self.bng, FPS)                # 50 fps, own clock, resumed
        self.clock.anchor(*self._poll_sim())
        self.round_t0 = self.t_tick = self.clock.now()
        self.load_s = time.perf_counter() - t_load
        self.round_wall0, self.paused_wall = time.perf_counter(), 0.0
        self.hold[:] = False
        for w in self.workers:
            w.go.set()
        self.paused = False

    def _arm(self, k):
        """Car k starts a new episode on its oval (its thread resets the MPPI and settles)."""
        w = self.workers[k]
        with w.lock:
            w.weights, w.mode, w.outcome, w.buf, w.last = self.w_start, "start", None, [], START
        w.err = None
        if w.trace is not None:
            w.trace = []
        self.prev_a[k] = self.start_action
        self.prev_rec[k] = START
        self.vib[k] = 0.0
        self.ep[k] = self._new_ep()

    def _restart(self, k):
        x0, y0 = SLOTS[k]
        self.workers[k].car.veh.teleport(pos=(x0, y0, ground_z(self.hmap, x0, y0) + 0.5),
                                         rot_quat=(0.0, 0.0, 0.0, 1.0), reset=True)
        self._arm(k)

    # ------------------------------------------------------------ reward and observation
    @staticmethod
    def _new_ep():
        return dict(ret=0.0, rough_meas=0.0, rough_model=0.0, near=0.0, dev=0.0, smooth=0.0,
                    e_max=0.0,
                    min_clear=float("inf"), vib_max=0.0, w=[], n=0, progress=0.0, time=0.0)

    def _window(self, k, recs, new_episode):
        """The env reward over this 0.5 s window, from the car's own control loops."""
        w, ep = self.workers[k], self.ep[k]
        prev = START if new_episode else self.prev_rec[k]
        total, a2 = 0.0, []
        for rec in recs:
            t, _, _, _, _, gz2, clear, e_lat, prog, _, az_model, _ = rec
            dt = max(0.0, t - prev[0])
            az = (gz2 - w.g_ref) if t > GRACE_S else 0.0
            rough = E.C_ROUGH * az * az * dt
            near = E.C_NEAR * max(0.0, E.NEAR_MARGIN - clear) * dt / E.DT
            dev = E.C_DEV * max(0.0, abs(e_lat) - E.DEV_FREE) ** 2 * dt
            total += (prog - prev[8]) - E.C_TIME * dt - rough - near - dev
            ep["rough_meas"] += rough
            ep["rough_model"] += E.C_ROUGH_MODEL * az_model ** 2 * dt
            ep["near"] += near
            ep["dev"] += dev
            ep["e_max"] = max(ep["e_max"], abs(e_lat))    # how far it strayed (Log/61)
            ep["min_clear"] = min(ep["min_clear"], clear)
            if t > GRACE_S:
                a2.append(az * az)
            prev = rec
        self.prev_rec[k] = prev
        self.vib[k] = math.sqrt(sum(a2) / len(a2)) if a2 else 0.0
        ep["vib_max"] = max(ep["vib_max"], self.vib[k])
        ep["progress"], ep["time"] = prev[8], prev[0]
        return total

    def _obs(self, k):
        w = self.workers[k]
        with w.lock:
            last, weights = w.last, w.weights
        _, mx, my, myaw, v, _, _, e_lat, _, idx, _, _ = last
        idx = int(idx)
        e_yaw = (myaw - PATH[idx, 2] + math.pi) % (2.0 * math.pi) - math.pi
        o, r = layer_samples(self.gen, w.obs_layers, idx)
        o, r = o / LAYER_REF[0], r / LAYER_REF[1]      # in reference units (Log/55)
        o, r = OBS_LAYER_SCALE * o, OBS_LAYER_SCALE * r
        head = [v / V_REF, e_lat / 2.0, e_yaw / 0.5, *to_action(weights)]
        tail = [min(self.vib[k], 5.0) / VIB_SCALE]
        if self.obs_hz:                                # 25 Hz -> +1, 15 Hz -> -1
            tail.append((self.rate[k] - 20.0) / 5.0)
        return np.concatenate([head, o, r, tail]).astype(np.float32)

    def _finish(self, k, outcome, err=""):
        ep, w = self.ep[k], self.workers[k]
        ws = np.array(ep["w"]) if ep["w"] else np.array([self.w_start])
        row = dict(round=self.round, car=k, track=w.track, outcome=outcome,
                   **{"return": round(ep["ret"], 3)}, progress=round(ep["progress"], 2),
                   time=round(ep["time"], 2), rough_meas=round(ep["rough_meas"], 3),
                   rough_model=round(ep["rough_model"], 3), near_pen=round(ep["near"], 3),
                   dev_pen=round(ep["dev"], 3), smooth_pen=round(ep["smooth"], 3),
                   e_max=round(ep["e_max"], 3),
                   min_clear=round(ep["min_clear"], 3), vib_max=round(ep["vib_max"], 3),
                   **{f"w_{n}_mean": round(float(np.exp(np.log(ws[:, j]).mean())), 4)
                      for j, n in enumerate(E.W_NAMES)},
                   decisions=ep["n"], hz=round(w.loops / max(ep["time"], 1e-6), 1), err=err)
        append_row(self.ep_csv, row)
        self.recent.append(row)
        return row

    # ------------------------------------------------------------ VecEnv interface
    def reset(self):
        if not self.started:
            self._new_round()
            self.started = True
        return np.stack([self._obs(k) for k in range(N_CARS)])

    def step_async(self, actions):
        self.actions = np.clip(np.asarray(actions, dtype=float).reshape(N_CARS, E.N_W), -1.0, 1.0)

    def step_wait(self):
        self.resume()
        rewards = np.zeros(N_CARS, dtype=np.float32)
        dones = np.zeros(N_CARS, dtype=bool)
        infos = [{} for _ in range(N_CARS)]
        for k, w in enumerate(self.workers):           # weights for the next 0.5 s
            if self.hold[k]:
                continue
            a = self.actions[k]
            w.weights = to_weights(a)
            smooth = E.C_SMOOTH * float(np.sum((a - self.prev_a[k]) ** 2))
            self.prev_a[k] = a
            rewards[k] -= smooth
            self.ep[k]["smooth"] += smooth
            self.ep[k]["w"].append(w.weights)
            self.ep[k]["n"] += 1
        self.t_tick += DECISION_S
        now = self._wait_until(self.t_tick)
        round_over = now - self.round_t0 >= self.round_s
        restart = []
        obs = np.zeros((N_CARS, self.obs_dim), dtype=np.float32)
        for k, w in enumerate(self.workers):
            if self.hold[k]:                           # evaluation: done, parked
                obs[k] = self._obs(k)
                continue
            with w.lock:
                recs, w.buf = w.buf, []
                mode, outcome, new_ep = w.mode, w.outcome, w.new_episode
                w.new_episode = False
            rewards[k] += self._window(k, recs, new_ep)
            if len(recs) >= 3 and recs[-1][0] > recs[0][0]:
                hz = (len(recs) - 1) / (recs[-1][0] - recs[0][0])
                self.rate[k] = (1.0 - RATE_EMA) * self.rate[k] + RATE_EMA * hz
            obs[k] = self._obs(k)
            if mode == "done" or round_over:
                end = outcome if mode == "done" else "round_end"
                if end in FAIL:
                    rewards[k] -= E.R_FAIL
                elif end == "finished":
                    rewards[k] += E.R_FINISH
                self.ep[k]["ret"] += float(rewards[k])
                dones[k] = True
                infos[k]["terminal_observation"] = obs[k].copy()
                if end in ("timeout", "round_end", "error"):
                    infos[k]["TimeLimit.truncated"] = True
                infos[k].update(self._finish(k, end, w.err or ""))
                self.n_errors[k] = self.n_errors[k] + 1 if end == "error" else 0
                if self.n_errors[k] > 3:
                    raise RuntimeError(f"car {k} keeps failing: {w.err}")
                restart.append(k)
            else:
                self.ep[k]["ret"] += float(rewards[k])
        if round_over:
            self._new_round()
        elif self.restart_cars:
            for k in restart:
                self._restart(k)
        else:
            self.hold[restart] = True
        for k in restart:
            obs[k] = self._obs(k)
        return obs, rewards, dones, infos

    def close(self):
        for w in self.workers:
            w.quit = True
            w.go.set()
        for m in self.mppis:
            m.close()
        try:
            self.bng.settings.set_particles_enabled(True)
            self.bng.settings.set_deterministic(20)
            self.bng.settings.set_steps_per_second(50)
        except Exception:
            pass
        try:
            self.bng.close()
        except Exception:
            pass
        restore_fps_settings(self.fps_snap)
        if os.name == "nt":
            import ctypes
            ctypes.windll.kernel32.SetThreadExecutionState(0x80000000)

    def get_attr(self, attr_name, indices=None):
        return [getattr(self, attr_name, None)] * len(self._get_indices(indices))

    def set_attr(self, attr_name, value, indices=None):
        setattr(self, attr_name, value)

    def env_method(self, method_name, *method_args, indices=None, **method_kwargs):
        return [getattr(self, method_name)(*method_args, **method_kwargs)]

    def env_is_wrapped(self, wrapper_class, indices=None):
        return [False] * len(self._get_indices(indices))
