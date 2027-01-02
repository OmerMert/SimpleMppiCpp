"""
beamng_rl_env.py - the RL weight task in BeamNG, in real time (Log/42).

The RL task (rl_task.py) with BeamNG's etk800 as the car: at every control step (25 Hz) the
policy sets the five weights of our MPPI's cost, and the MPPI drives with them (Log/94).

  * 8 cars in one BeamNG = 8 parallel environments (a stable-baselines3 VecEnv). Each car
    runs the bridge's realtime loop in its own thread (CarWorker: read state, ask the policy
    for the weights, solve, send control; Log/40). Nothing steps the simulation. The BeamNG
    side (cars, their MPPIs, obstacles, heightmap) is in beamng_cars.py.
  * Exploration and PPO's samples: in training a random offset is added to the policy's action.
    It stays the same for SAMPLE_S = 2 s, while the policy itself goes on choosing at every
    control step; then PPO draws the next one. Each such stretch is one sample for PPO: what
    the policy saw at its start, the action drawn there, and the reward until its end. 2 s,
    because the car takes 1.5-2 s to answer a change of the weights (measured, Log/94): offsets
    drawn anew at every control step would average out before that. Until Log/94 one offset
    stayed for 8 s and counted as 16 samples: a car was then often slow because of its own
    offset, and from the later samples PPO learnt that raising a slow car's speed weight is bad.
  * Tracks: track files or folders of them (rl_scenarios.load_tracks). One track goes on
    all 8 ovals. With a folder (tracks/train, Log/57) every round gives each oval a
    different track, drawn at random from the set, so PPO meets many tracks; the test then
    uses tracks it never saw (tracks/test). A car whose episode ends is put back on its
    start and goes again. Every round_s simulated seconds the scenario is loaded again
    (~45 s); episodes cut by that count as truncated, so PPO bootstraps them.
    A track can also be a route on a level of BeamNG, driven as it is (Log/82): then
    every car starts at its own route's start, and the level stays loaded. BeamNG holds one
    level at a time: with tracks of several levels (our own are on tech_ground) the rounds
    take the levels in turn (Log/91).
  * Reward: rl_task's terms. The roughness penalty uses the vertical acceleration BeamNG
    measures along the car's upward axis (GForces gz2) without gravity's part, which on a slope
    is not all of it; the slope penalty (Log/92) the tilt of that axis.
  * The ground is one elevation map (rl_scenarios.track_scene, Log/78), the same heights as
    BeamNG's terrain: the MPPI puts its rollouts on it, the policy reads it. The obstacles are
    a separate list: the MPPI's barrier (CBF) and the policy take them from there.
  * Observation (OBS_DIM numbers, Log/79, Log/92): speed, lateral and heading error, the ground
    at the 40 places ahead (rl_task.S_AHEAD x LATERAL) from the map: its general slope as two
    numbers and how far each place lies above or below it (ground_ahead), whether an obstacle of
    the list stands at those places, the measured vibration (RMS of that acceleration over the
    last VIB_S = 0.5 s) and the car's control rate (Log/45). Not the weights in use: the policy
    sets them anew at every control step, so its own last answer would come straight back as
    its input (until Log/94 it was one, and doubled every offset).
  * Action: rl_task.N_W = 5 numbers in [-1, 1]: the weights of the vibration, the slope, and
    the tracking of position, heading and speed (rl_task.to_weights).
  * Time: simulated seconds throughout (BeamNG's Timer, sampled by the main thread). The
    simulation is paused only while PPO updates its network (pause() / resume()).
"""
import math
import os
import threading
import time
from collections import deque

import numpy as np
from scipy.spatial.distance import cdist
from beamngpy import BeamNGpy
from beamngpy.sensors import Damage, GForces, Timer
from gymnasium import spaces
from stable_baselines3.common.vec_env import VecEnv

import rl_task as E
from beamng_cars import (BNG_HOME, BNG_USER, FPS, N_CARS, SLOTS, WATCH, Car, Mppi, append_row,
                         check_ground, import_ground, keep_fine_timer, load_scene,
                         read_fps_settings, restore_fps_settings, set_realtime, to_start)
from beamng_pedal import send_controls
from rl_scenarios import (BODY_L, BODY_W, OVAL, V_REF, clearance, height_at, highest_near_start,
                          load_tracks, track_scene, write_scenario)
from rl_settings import RL

# The settings come from rl_config.json (rl_settings.py; its _comments explain each one).
SAMPLE_S = float(RL["timing"]["sample_s"])        # one exploration offset, one PPO sample [s]
SETTLE_S = float(RL["timing"]["settle_s"])        # a restarted car drops ~0.5 m and settles
GRACE_S = float(RL["timing"]["grace_s"])          # no roughness penalty right after the start
ROUND_S = float(RL["train"]["round_s"])           # simulated seconds with the same 8 layouts
VIB_S = float(RL["observation"]["vib_window_s"])      # the measured vibration: RMS over so long
VIB_SCALE = float(RL["observation"]["vib_scale"])     # m/s^2 -> observation units
HEIGHT_SCALE = float(RL["observation"]["height_scale"])   # m -> observation units
SLOPE_SCALE = float(RL["observation"]["slope_scale"])     # m per m -> observation units
BASE_W = E.W_CENTER                               # the weights at action 0 (rl_task)
OBS_DIM = 3 + 2 + 2 * len(E.S_AHEAD) * len(E.LATERAL) + 2
RATE_EMA = float(RL["observation"]["rate_ema"])   # control rate: weight of the newest step
# Two cars this far from each other's path cannot touch: each strays at most OFF_TRACK, and half
# of its body reaches further [m]
ROUTES_APART = 2.0 * E.OFF_TRACK + math.hypot(BODY_L, BODY_W)
OWN_LEVEL = "tech_ground"                         # where our own tracks are built
FAIL = ("collision", "off_track", "stuck")
to_weights, to_action = E.to_weights, E.to_action  # action <-> the N_W weights (rl_task)


def at_start(path):
    """A control loop's record (CarWorker._loop) for the car at rest on the path's start:
    (t, x, y, yaw, v, a_z, clearance, lateral error, progress, path index, solve_ms, slope)."""
    return (0.0, 0.0, 0.0, float(path.rows[0, 2]), 0.0, 0.0, float("inf"), 0.0, 0.0, 0, 0.0, 0.0)


def slope_of(up_z):
    """How steep the car stands [m per m], from the vertical part of its upward axis: the tangent
    of the axis' tilt, i.e. sqrt(pitch^2 + roll^2) as the MPPI's slope cost has them. A car on its
    side or its roof counts as 60 degrees."""
    return math.tan(math.acos(min(1.0, max(0.5, up_z))))


def places_ahead(path, idx, x, y):
    """The places where the policy looks from a car at x, y (idx = its nearest path point):
    rl_task.S_AHEAD metres ahead along the path x LATERAL metres to its left. Exact, between the
    path points: rounding to them (0.13 m apart) moved a steep bump's height by over 10 cm."""
    p, n = path.rows, path.normals
    along = (x - p[idx, 0]) * n[idx, 1] - (y - p[idx, 1]) * n[idx, 0]
    s = np.minimum(path.s[idx] + along + E.S_AHEAD, path.s[-1])
    cx, cy, nx, ny = (np.interp(s, path.s, c)[:, None] for c in (p[:, 0], p[:, 1], n[:, 0], n[:, 1]))
    return (cx + E.LATERAL * nx).ravel(), (cy + E.LATERAL * ny).ravel()


def ground_ahead(ground, px, py, x, y, yaw):
    """The ground at the places ahead (px, py) for a car at x, y, yaw: its general slope, i.e. that
    of the plane through the places (uphill ahead, uphill to the left) [m per m], and how far each
    place lies above or below that plane [m]. On the slopes of Johnson Valley the heights alone
    were mostly the slope's, up to 20 times those of our own bumps (Log/91)."""
    c, s = math.cos(yaw), math.sin(yaw)
    at = np.column_stack([np.ones(len(px)), (px - x) * c + (py - y) * s, (py - y) * c - (px - x) * s])
    h = height_at(ground, px, py) - height_at(ground, x, y)
    plane = np.linalg.lstsq(at, h, rcond=None)[0]
    return plane[1:], h - at @ plane


def obstacle_marks(circles, px, py):
    """1 at the places where the obstacle list (rows x, y, r) keeps the car's middle away, i.e.
    within half the car's width of an obstacle, else 0. Places 2-4 m apart miss an obstacle
    marked only where it stands in 20 % of the moments, with that width in 1 % (Log/79)."""
    d = np.hypot(px[:, None] - circles[None, :, 0], py[:, None] - circles[None, :, 1])
    return (d - circles[None, :, 2] <= 0.5 * BODY_W).any(axis=1).astype(float)


def policy_function(model):
    """The policy's own choice, without exploration: observation -> action, a copy in numpy of the
    PPO model's network as it is now. The car threads ask it at every control step (0.02 ms)."""
    layers = [m for m in model.policy.mlp_extractor.policy_net if hasattr(m, "weight")]
    net = [(m.weight.detach().numpy().T.astype(float), m.bias.detach().numpy().astype(float))
           for m in (*layers, model.policy.action_net)]

    def choose(obs, s=None):
        h = obs
        for weight, bias in net[:-1]:
            h = np.tanh(h @ weight + bias)
        return h @ net[-1][0] + net[-1][1]
    return choose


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
    """One car: the bridge's realtime loop, in which the policy sets the weights at every step,
    plus the env's end-of-episode rules. Modes: start (MPPI reset, settle) -> drive -> done
    (parked; the main thread restarts it)."""

    def __init__(self, k, mppi, clock):
        super().__init__(daemon=True)
        self.k, self.mppi, self.clock = k, mppi, clock
        self.car, self.lay_dir, self.track, self.level = None, None, "", ""
        self.path, self.ground = OVAL, None     # the track's (rl_scenarios.track_scene)
        self.circles = np.zeros((0, 3))
        self.g_ref = -9.805                     # gz2 of the car at rest on flat ground
        self.damage = float("nan")              # what the lap added to BeamNG's damage value
        self.damage0 = 0.0                      # the value at its start: being dropped there can dent
                                                # the car (a bumper in a hollow: 4046, Log/102)
        # the policy: (observation, metres driven along the path) -> action (policy_function;
        # eval_beamng.py's constants and scripts have the same form), and the exploration's offset
        self.policy, self.offset = None, np.zeros(E.N_W)
        self.interval = 1.0 / 25.0              # seconds per control step, smoothed
        self.mode, self.outcome, self.err = "idle", None, None
        self.lock = threading.Lock()
        self.go, self.parked = threading.Event(), threading.Event()
        self.quit, self.seq = False, 0
        self.new_episode = False
        self.clear_episode()
        self.trace = None     # eval_beamng.py: a list, every control loop of the episode

    def clear_episode(self):
        """Nothing driven yet: the car stands on its start."""
        self.idx, self.prog, self.hist, self.loops = 0, 0.0, deque(), 0
        self.a2, self.vib, self.vib_max, self.t_last = deque(), 0.0, 0.0, None
        self.log_w = np.zeros(E.N_W)            # sum over the control steps, for their mean
        self.buf, self.last, self.obs = [], at_start(self.path), None
        if self.ground is not None:
            self.obs = self.observe(self.last)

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

    def _start(self):
        self.mppi.load(self.lay_dir)                  # this layout, MPPI state reset
        self.car.reset_controls()
        self.car.veh.control(throttle=0.0, brake=0.0, steering=0.0, parkingbrake=0.0)
        t_end = self.clock.now() + SETTLE_S
        while self.clock.now() < t_end:
            if self.quit or not self.go.is_set():
                return                                 # paused: settle again afterwards
            time.sleep(0.01)
        self.damage0 = self.read_damage()
        self.t0 = self.clock.now()
        with self.lock:
            self.clear_episode()
            self.new_episode, self.mode = True, "drive"

    def read_damage(self):
        self.car.veh.sensors.poll("damage")
        return float(self.car.veh.sensors["damage"]["damage"])

    def observe(self, rec):
        """What the policy sees (OBS_DIM numbers) with the car as in a control loop's record."""
        _, mx, my, myaw, v, _, _, e_lat, _, idx, _, _ = rec
        e_yaw = (myaw - self.path.rows[idx, 2] + math.pi) % (2.0 * math.pi) - math.pi
        px, py = places_ahead(self.path, idx, mx, my)
        slope, heights = ground_ahead(self.ground, px, py, mx, my, myaw)
        # the heights without the sign: a rough patch goes up and down, and from signed heights
        # the policy had not learned to see one after an hour (Log/79). The rate: 25 Hz -> +1,
        # 15 Hz -> -1; in real time the machine's speed moves the reward more than the weights do
        # (Log/44), and with it PPO's value network can account for that (Log/45)
        return np.concatenate([
            [v / V_REF, e_lat / 2.0, e_yaw / 0.5], slope / SLOPE_SCALE, np.abs(heights) / HEIGHT_SCALE,
            obstacle_marks(self.circles, px, py),
            [min(self.vib, 5.0) / VIB_SCALE, (1.0 / self.interval - 20.0) / 5.0]])

    def _loop(self):
        car, path = self.car, self.path
        car.veh.sensors.poll("state", "gforces")
        t = self.clock.now() - self.t0
        s = car.mppi_state()
        # the acceleration along the car's upward axis; gravity's part shrinks as the car tilts
        up_z = float(car.veh.sensors["state"]["up"][2])
        a_z = float(car.veh.sensors["gforces"]["gz2"]) - self.g_ref * up_z
        mx, my, myaw, v = s
        seg = path.rows[self.idx:self.idx + E.SEARCH_FWD, :2]
        new = self.idx + int(np.argmin((seg[:, 0] - mx) ** 2 + (seg[:, 1] - my) ** 2))
        self.prog += path.s[new] - path.s[self.idx]
        self.idx = new
        p, n = path.rows[new], path.normals[new]
        e_lat = (mx - p[0]) * n[0] + (my - p[1]) * n[1]
        clear = float(clearance(mx, my, myaw, self.circles))
        if t > GRACE_S:
            self.a2.append((t, a_z * a_z))
        while self.a2 and t - self.a2[0][0] >= VIB_S:
            self.a2.popleft()
        self.vib = math.sqrt(sum(a2 for _, a2 in self.a2) / len(self.a2)) if self.a2 else 0.0
        self.vib_max = max(self.vib_max, self.vib)
        if self.t_last is not None:
            self.interval += RATE_EMA * (max(0.0, t - self.t_last) - self.interval)
        self.t_last = t
        now = (t, mx, my, myaw, v, a_z, clear, e_lat, self.prog, new)
        slope = slope_of(up_z)
        obs = self.observe((*now, 0.0, slope))
        wts = to_weights(self.policy(obs, self.prog) + self.offset)
        self.seq += 1
        r = self.mppi.solve(float(self.seq), s, wts)
        send_controls(car.veh, **car.command(r[1], r[2], v, t))
        rec = (*now, r[3], slope)
        if self.trace is not None:
            self.trace.append(rec + tuple(wts) + (r[1], r[2]))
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
        elif new >= path.n - 4:
            outcome = "finished"
        elif t > E.EP_TIMEOUT_S:
            outcome = "timeout"
        if outcome:
            car.veh.control(throttle=0.0, brake=0.5, steering=0.0, parkingbrake=1.0)
            self.damage = self.read_damage() - self.damage0
        with self.lock:
            self.buf.append(rec)
            self.last, self.obs = rec, obs
            self.loops += 1
            self.log_w = self.log_w + np.log(wts)
            if outcome:
                self.mode, self.outcome = "done", outcome


class BeamNGVecEnv(VecEnv):
    """The 8 cars. set_policy() first: the cars ask it for their weights from the first metre on."""

    def __init__(self, run_dir, track, round_s=ROUND_S, sample_s=SAMPLE_S, headless=True, seed=0):
        # The action's own range is -1..1 (rl_task.to_weights clips to it). The box is wider so
        # that PPO's draws arrive as drawn: cut to the range, the offset of a policy near its end
        # would be too small for the rest of its SAMPLE_S.
        super().__init__(N_CARS, spaces.Box(-np.inf, np.inf, (OBS_DIM,), np.float32),
                         spaces.Box(-10.0, 10.0, (E.N_W,), np.float32))
        self.run_dir, self.sample_s = run_dir, sample_s
        # track: a track file or a folder of track files (path, name or layout seed;
        # rl_scenarios.load_tracks), a loaded track, or a list of loaded tracks. One track:
        # every round puts it on all 8 ovals. Several: every round draws 8 of them, one per
        # car, with this seed (_draw_tracks).
        if isinstance(track, dict):
            tracks = [track]
        elif isinstance(track, (list, tuple)):
            tracks = list(track)
        else:
            tracks = load_tracks(track)
        self.sets = {}                                 # level -> its tracks
        for t in tracks:
            self.sets.setdefault(t.get("level", OWN_LEVEL), []).append(t)
        self.track_seed = seed
        self.round_s = round_s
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
        keep_fine_timer()
        if not headless:                               # the window's main menu pauses the sim when it
            time.sleep(8)                              # appears; during a scenario start the car then
                                                       # never moves (Log/77)
        WATCH.bng = self.bng
        self.bng.settings.set_particles_enabled(False)  # dust slowed every frame (Log/41)
        self.workers = [CarWorker(k, m, self.clock) for k, m in enumerate(self.mppis)]
        for w in self.workers:
            w.start()
        self.cars, self.round, self.started, self.paused = None, 0, False, True
        self.world, self.z0 = None, 0.0                # what BeamNG has loaded (_load_world)
        self.round_t0 = self.t_tick = 0.0
        self.actions = None                            # what PPO drew (step_async)
        self.obs = np.zeros((N_CARS, OBS_DIM), dtype=np.float32)       # what it drew them for
        self.prev_rec = [at_start(OVAL)] * N_CARS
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

    def set_policy(self, policy, k=None):
        """The policy that sets car k's (default: every car's) weights: policy_function(model), or
        any function (observation, metres driven along the path) -> action. While the cars stand."""
        for w in self.workers if k is None else [self.workers[k]]:
            w.policy = policy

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
        """Called before PPO trains on a rollout: no car drives while its policy changes."""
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
        """The 8 cars' tracks for a new round, all of one level: the rounds take the levels in turn.
        Our own: the one track everywhere, or 8 different ones drawn from the set (repeats only if
        it holds fewer than 8). Routes: 8 different ones where no car can meet another."""
        level = list(self.sets)[(self.round - 1) % len(self.sets)]
        tracks = self.sets[level]
        # by the round's number: a run that goes on after a stop draws what it would have drawn
        rng = np.random.default_rng([self.track_seed, self.round])
        if level != OWN_LEVEL:
            drawn = []
            for i in rng.permutation(len(tracks)):
                if all(cdist(tracks[i]["path"], t["path"]).min() > ROUTES_APART for t in drawn):
                    drawn.append(tracks[i])
                if len(drawn) == N_CARS:
                    return drawn
            raise ValueError(f"{level}: no {N_CARS} routes that lie {ROUTES_APART:.0f} m apart")
        if len(tracks) == 1:
            return tracks * N_CARS
        idx = rng.choice(len(tracks), N_CARS, replace=len(tracks) < N_CARS)
        return [tracks[i] for i in idx]

    def _new_round(self, tracks=None):
        """Loads the scenario: tracks = the 8 cars' tracks (loaded track dicts; the
        evaluation passes them), by default _draw_tracks()."""
        if self.cars is not None:                      # how the round that ends went
            sim = self.clock.now() - self.round_t0
            wall = self.paused_wall_excluded()
            append_row(self.rounds_csv, dict(round=self.round, level=self.workers[0].level,
                                               load_s=round(self.load_s, 1),
                                               sim_s=round(sim, 1), wall_s=round(wall, 1),
                                               sim_per_wall=round(sim / max(wall, 1e-6), 4)))
        t_load = time.perf_counter()
        self._park_all()
        self.paused = True
        self.round += 1
        WATCH.beat(f"round {self.round}")
        tracks = list(tracks or self._draw_tracks())
        scenes = [track_scene(t) for t in tracks]      # every car's (path, elevation map)
        self._load_world(tracks, scenes)
        for k, (w, trk, (path, ground)) in enumerate(zip(self.workers, tracks, scenes)):
            c = w.car = self.cars[k]
            w.track, w.level = trk["name"], trk.get("level", OWN_LEVEL)
            w.path, w.ground = path, ground._replace(z0=ground.z0 + self.z0)
            w.circles = np.array(trk["obstacles"], dtype=float).reshape(-1, 3)
            w.lay_dir = write_scenario(os.path.join(self.run_dir, "layouts",
                                                    f"r{self.round:04d}_c{k}"),
                                       path, ground, trk["obstacles"], trk["mppi_seed"])
            if "level" in trk:
                check_ground(self.bng, c, path, w.ground)
            c.veh.sensors.poll("state", "gforces")
            g = float(c.veh.sensors["gforces"]["gz2"]) / float(c.veh.sensors["state"]["up"][2])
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

    def _load_world(self, tracks, scenes):
        """What the tracks need in BeamNG, and every car on its start: our own tracks' obstacles and
        ground on the ovals of tech_ground, or the level the routes are on, as it is. Nothing is
        loaded again while the rounds stay on the same level or the same tracks."""
        level = tracks[0].get("level")
        if any(t.get("level") != level for t in tracks):
            raise ValueError("the tracks of a round must all be on the same level")
        if level and len({tuple(t["path"][0]) for t in tracks}) < len(tracks):
            raise ValueError(f"on {level} every car needs a route of its own")
        starts = [(*(t["path"][0] if level else SLOTS[k]), highest_near_start(ground), path.rows[0, 2])
                  for k, (t, (path, ground)) in enumerate(zip(tracks, scenes))]
        world = level or [(t["obstacles"], t["roughness"]) for t in tracks]
        if world != self.world:
            cars = [Car(k, *s) for k, s in enumerate(starts)]
            for c in cars:
                c.veh.sensors.attach("gforces", GForces())
                c.veh.sensors.attach("damage", Damage())
            if level:                                  # the first time its shaders are compiled
                WATCH.beat(f"loading {level}", extra=360)
                load_scene(self.bng, f"rl_r{self.round}", level, cars)
                self.z0 = 0.0
            else:
                load_scene(self.bng, f"rl_r{self.round}", OWN_LEVEL, cars,
                           [t["obstacles"] for t in tracks])
                self.z0 = import_ground(self.bng, [t["roughness"] for t in tracks])
            cars[0].veh.sensors.attach("timer", Timer())
            self.cars, self.world = cars, world
            WATCH.beat(f"round {self.round}")
        for c, (x0, y0, z, yaw0) in zip(self.cars, starts):
            c.set_start(x0, y0, z + self.z0, yaw0)
        to_start(self.bng, self.cars)

    def _arm(self, k):
        """Car k starts a new episode on its track (its thread resets the MPPI and settles)."""
        w = self.workers[k]
        with w.lock:
            w.clear_episode()
            w.mode, w.outcome = "start", None
        self.prev_rec[k] = w.last
        w.err, w.damage = None, float("nan")
        if w.trace is not None:
            w.trace.clear()
        self.ep[k] = self._new_ep()

    def _restart(self, k):
        self.cars[k].veh.teleport(**self.cars[k].start, reset=True)
        self._arm(k)

    # ------------------------------------------------------------ reward and observation
    @staticmethod
    def _new_ep():
        return dict(ret=0.0, rough_meas=0.0, slope=0.0, near=0.0, dev=0.0, e_max=0.0,
                    min_clear=float("inf"), progress=0.0, time=0.0)

    def _window(self, k, recs, new_episode):
        """The env reward over the last SAMPLE_S, from the car's own control loops."""
        ep = self.ep[k]
        prev = at_start(OVAL) if new_episode else self.prev_rec[k]
        total = 0.0
        for rec in recs:
            t, _, _, _, _, a_z, clear, e_lat, prog, _, _, slope = rec
            dt = max(0.0, t - prev[0])
            az = a_z if t > GRACE_S else 0.0
            rough = E.C_ROUGH * az * az * dt
            tilt = E.C_SLOPE * slope * slope * dt
            near = E.C_NEAR * max(0.0, E.NEAR_MARGIN - clear) * dt / E.DT
            dev = E.C_DEV * max(0.0, abs(e_lat) - E.DEV_FREE) ** 2 * dt
            total += (prog - prev[8]) - E.C_TIME * dt - rough - tilt - near - dev
            ep["rough_meas"] += rough
            ep["slope"] += tilt
            ep["near"] += near
            ep["dev"] += dev
            ep["e_max"] = max(ep["e_max"], abs(e_lat))    # how far it strayed (Log/61)
            ep["min_clear"] = min(ep["min_clear"], clear)
            prev = rec
        self.prev_rec[k] = prev
        ep["progress"], ep["time"] = prev[8], prev[0]
        return total

    def _finish(self, k, outcome, err=""):
        ep, w = self.ep[k], self.workers[k]
        with w.lock:                                   # the weights' geometric mean over the drive
            loops, mean_w = w.loops, np.exp(w.log_w / w.loops) if w.loops else BASE_W
        row = dict(round=self.round, car=k, level=w.level, track=w.track, outcome=outcome,
                   **{"return": round(ep["ret"], 3)}, progress=round(ep["progress"], 2),
                   time=round(ep["time"], 2), rough_meas=round(ep["rough_meas"], 3),
                   slope_pen=round(ep["slope"], 3),
                   near_pen=round(ep["near"], 3),
                   dev_pen=round(ep["dev"], 3), e_max=round(ep["e_max"], 3),
                   min_clear=round(ep["min_clear"], 3), vib_max=round(w.vib_max, 3),
                   **{f"w_{n}_mean": round(float(mean_w[j]), 4) for j, n in enumerate(E.W_NAMES)},
                   hz=round(loops / max(ep["time"], 1e-6), 1),
                   damage=round(w.damage, 1), err=err)
        append_row(self.ep_csv, row)
        self.recent.append(row)
        return row

    # ------------------------------------------------------------ VecEnv interface
    def reset(self):
        if not self.started:
            self._new_round()
            self.started = True
        self.obs = np.stack([w.obs for w in self.workers]).astype(np.float32)
        return self.obs.copy()

    def step_async(self, actions):
        """actions: PPO's draws, one row per car, each for the observation the car's row of the
        last reset() or step() showed. Their distance from the policy's own choice there is the
        offset the car drives with until the next call. None: no exploration (evaluation)."""
        self.actions = None if actions is None else np.asarray(actions, dtype=float)

    def step_wait(self):
        self.resume()
        rewards = np.zeros(N_CARS, dtype=np.float32)
        dones = np.zeros(N_CARS, dtype=bool)
        infos = [{} for _ in range(N_CARS)]
        if self.actions is not None:
            for k, w in enumerate(self.workers):
                w.offset = self.actions[k] - w.policy(self.obs[k])
        self.t_tick += self.sample_s
        self._wait_until(self.t_tick)
        # by the samples, not by the clock's few ms: PPO's updates then keep step with the rounds
        round_over = self.t_tick - self.round_t0 > self.round_s - 1e-6
        restart = []
        for k, w in enumerate(self.workers):
            if self.hold[k]:                           # evaluation: done, parked
                continue
            with w.lock:
                recs, w.buf = w.buf, []
                mode, outcome, new_ep = w.mode, w.outcome, w.new_episode
                w.new_episode = False
                self.obs[k] = w.obs
            rewards[k] = self._window(k, recs, new_ep)
            if mode == "done" or round_over:
                end = outcome if mode == "done" else "round_end"
                if end in FAIL:
                    rewards[k] -= E.R_FAIL
                elif end == "finished":
                    rewards[k] += E.R_FINISH
                self.ep[k]["ret"] += float(rewards[k])
                dones[k] = True
                infos[k]["terminal_observation"] = self.obs[k].copy()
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
        for k in restart:                              # the first of the next episode
            self.obs[k] = self.workers[k].obs
        return self.obs.copy(), rewards, dones, infos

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
