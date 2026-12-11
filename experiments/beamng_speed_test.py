"""
beamng_speed_test.py - how fast can BeamNG run the RL training loop?  (Log/38)

Each of N etk800s drives the oval under its own MppiCpp (server mode, config.json as is).
Car 0 starts at the bridge's spawn among the master's obstacles; the others start on clear
spots of the tech_ground level, far apart (their MPPI still avoids the master's obstacles
in its own frame, which costs the same). Every control step does exactly the BeamNG
traffic a training env needs - read every car's state, solve every car's MPPI, send every
car's control, advance one 0.05 s tick - and the script times each part.

BeamNG answers API requests once per frame (techCore.lua onPreRender, vehicle Lua
onDebugDraw), so the frame rate sets the price of every request. Clock settings:
  now      : the bridge's step mode. set_deterministic(20) = 0.05 s of physics per frame
             AND a 20 fps limit, so pause, poll, control and step each wait for a 50 ms
             frame. Requests one after another.
  fast     : speed factor 1 (still 0.05 s of physics per frame) and no frame limit, so
             frames run as fast as the PC can; the N polls and the N controls are sent in
             parallel.
  fast_seq : fast, but the BeamNG requests one after another (what the parallel part buys).
Every step must stay 0.05 s of simulated time in every setting; the script checks that from
the cars' own motion (driven distance / sum of speed x 0.05 should be 1).

Realtime (Log/39; the bridge has no step mode any more):
  rt         : the bridge's realtime loop for every car, each in its own thread: read state,
               solve, send control, repeat. Nothing steps or pauses the sim; 50 fps limit
               like the bridge. Measures how fast the sim really runs (Timer sensor), each
               car's control rate and how well it still tracks the path.
  rt_nolimit : the same without the frame limit (requests answered sooner, more rendering).

Then what an episode reset costs (1 car, fast): teleport back to the start, scenario
restart, a new obstacle layout (scenario reload), and importing the roughness heightmap
(255 px = +-64 m like the bridge, 511 px = +-128 m, room for several cars).

Usage:   python experiments/beamng_speed_test.py rendered|headless|nogpu [item ...]
         item = now:N | fast:N | fast_seq:N | rt:N | rt_nolimit:N | resets
         (a bare N means fast:N)
         default: now:1 fast:1 fast:2 fast:4 fast:8 fast_seq:4 resets
         nogpu (-gfx null) crashes BeamNG when a level is loaded a second time
         (loadLevelJsonObjects), so there run one item per call.
Output:  runs/speed_test/loop.csv, realtime.csv and reset.csv (one row per measurement,
         appended), runs/speed_test/<stamp>_<launch>.json (every per-step time + car traces).
After BeamNG closes, the frame-limit keys of its settings.json are written back as they were
before the run (beamng_cars.restore_fps_settings).
In experiments/ since Log/56; the car, the watchdog and the settings helpers it shares with the
RL environment are in beamng_cars.py.
"""
import importlib.util
import json
import math
import os
import socket
import struct
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import beamngpy
import numpy as np
import psutil
from beamngpy import BeamNGpy, ProceduralCylinder, Scenario
from beamngpy.sensors import Timer

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # the project
from beamng_cars import (BNG_HOME, BNG_USER, CFG, EXE, PROJ, WATCH, Car,  # noqa: E402
                         append_row, read_fps_settings, restore_fps_settings, set_realtime)
from make_beamng_scenario import master_path, read_master  # noqa: E402
from roughness import load_roughness_zones, terrain_height  # noqa: E402

OUT = os.path.join(PROJ, "runs", "speed_test")
DT = CFG["delta_t"]
OBSTACLES, ROUGHNESS = read_master(master_path())

# World start spots. At the identity quaternion the etk800 faces world -y, so a car's oval
# covers x in [x0, x0+30], y in [y0-30, y0+30]. (0, 0) is the bridge's spot; the others are
# >= 8 m from every tree, wall and building of tech_ground along the oval (bushes have no
# collision: the bridge's own oval runs through them).
SLOTS = [(0, 0), (50, 30), (110, 20), (-120, 40), (-50, -130), (50, -130), (-60, 160),
         (110, -140), (70, 170),
         # 12- and 16-car test (2026-12-07): >= 8 m from every tree, pole, rock and debris
         # item of the level's forest data (bushes and vines left out), >= 20 m from the
         # other ovals.
         (-50, 10), (-5, 110), (-135, -55), (-185, -40), (-150, 120), (170, 0), (160, -90)]
WARMUP = 20
STEPS = {"now": 150, "fast": 400, "fast_seq": 400}
RT_CLOCKS = {"rt": 50, "rt_nolimit": None}      # realtime clock -> fps limit
RT_WARMUP_S = 8.0     # realtime: driving before the measured window (start, acceleration)
RT_WINDOW_S = 40.0    # measured window, well inside one lap (~65 s of sim time)

STATE_FMT, CTRL_FMT = "dddddi", "ddddi"   # bridge <-> MppiCpp packets (main.cpp)
CTRL_SIZE = struct.calcsize(CTRL_FMT)


def pct(xs, p):
    s = sorted(xs)
    return s[min(len(s) - 1, int(round(p * (len(s) - 1))))] if s else float("nan")


def mean(xs):
    return sum(xs) / len(xs) if xs else float("nan")


# ---------------------------------------------------------------- the MPPI
class Mppi:
    """MppiCpp.exe in server mode on its own UDP port pair."""

    def __init__(self, k):
        self.port_cpp, self.port_py = 5300 + 2 * k, 5301 + 2 * k
        self.log = open(os.path.join(OUT, f"mppi_car{k}.log"), "w")
        self.proc = subprocess.Popen([EXE, str(self.port_cpp), str(self.port_py), "server"],
                                     cwd=PROJ, stdout=self.log, stderr=subprocess.STDOUT)
        WATCH.procs.append(self.proc)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", self.port_py))
        self.addr = ("127.0.0.1", self.port_cpp)

    def handshake(self, deadline_s=60.0):
        """Resend a dummy state until the exe (CUDA start-up) answers it."""
        pkt = struct.pack(STATE_FMT, -1.0, 0.0, 0.0, 0.0, 0.0, 1)
        end = time.time() + deadline_s
        self.sock.settimeout(0.5)
        while time.time() < end:
            if self.proc.poll() is not None:
                return False
            self.sock.sendto(pkt, self.addr)
            try:
                data, _ = self.sock.recvfrom(1024)
                if len(data) == CTRL_SIZE:
                    return True
            except (socket.timeout, ConnectionResetError):
                pass
        return False

    def send(self, t, x, y, yaw, v):
        self.sock.sendto(struct.pack(STATE_FMT, float(t), x, y, yaw, max(0.0, v), 1),
                         self.addr)

    def recv(self, t, timeout=10.0):
        """The reply to state t (stale handshake replies are skipped)."""
        self.sock.settimeout(timeout)
        while True:
            try:
                data, _ = self.sock.recvfrom(1024)
            except ConnectionResetError:
                continue
            except socket.timeout:
                raise RuntimeError(f"MPPI on port {self.port_cpp} did not answer")
            if len(data) == CTRL_SIZE:
                pkt = struct.unpack(CTRL_FMT, data)
                if abs(pkt[0] - t) < 1e-9:
                    return pkt                # (t, steer, accel, solve_ms, reset)

    def close(self):
        try:
            self.sock.sendto(struct.pack(STATE_FMT, 0.0, 0.0, 0.0, 0.0, 0.0, 0), self.addr)
            self.proc.wait(5)
        except Exception:
            self.proc.kill()
        self.sock.close()
        self.log.close()


# ---------------------------------------------------------------- BeamNG helpers
def make_scenario(bng, name, cars, obstacles):
    """Like the bridge: cars at the identity quaternion, obstacles as cylinders at the
    bridge's MPPI -> world mapping for the (0, 0) spot, deterministic 20 Hz while loading."""
    scn = Scenario("tech_ground", name)
    for c in cars:
        scn.add_vehicle(c.veh, pos=c.spawn, rot_quat=(0.0, 0.0, 0.0, 1.0))
    for oi, (ox, oy, r) in enumerate(obstacles):
        scn.add_procedural_mesh(ProceduralCylinder(pos=(oy, -ox, 1.0), radius=r, height=2.0,
                                                   name=f"obstacle_{oi}"))
    scn.make(bng)
    bng.settings.set_deterministic(20)
    bng.scenario.load(scn)
    bng.scenario.start()
    for c in cars:
        c.veh.control(throttle=0.0, brake=0.0, steering=0.0)
    bng.control.step(10, wait=True)
    return scn


def set_clock(bng, clock):
    if clock == "now":
        bng.settings.set_deterministic(20)               # speed factor -1, 20 fps limit
    else:
        bng.settings.set_deterministic(speed_factor=1)   # 0.05 s of physics per frame
        bng.settings.remove_step_limit()                 # frames as fast as possible


def gpu_usage():
    try:
        r = subprocess.run(["nvidia-smi", "--query-gpu=memory.used,utilization.gpu",
                            "--format=csv,noheader,nounits"],
                           capture_output=True, text=True, timeout=10)
        return r.stdout.strip().replace(", ", "/")
    except Exception:
        return ""


# ---------------------------------------------------------------- the control loop
def drive(bng, cars, mppis, clock, pool):
    par = clock == "fast"
    keys = ("pause", "poll", "mppi", "ctrl", "step", "iter")
    rec = {k: [] for k in keys}
    rec["solve"] = []
    trace = [[] for _ in cars]
    if clock != "now":
        bng.control.pause()
    n_total = WARMUP + STEPS[clock]
    for i in range(n_total):
        WATCH.beat()
        ta = time.perf_counter()
        if clock == "now":
            bng.control.pause()              # the bridge pauses every step
        tb = time.perf_counter()
        if par:
            list(pool.map(lambda c: c.veh.sensors.poll("state"), cars))
        else:
            for c in cars:
                c.veh.sensors.poll("state")
        tc = time.perf_counter()
        st = [c.mppi_state() for c in cars]
        for m, s in zip(mppis, st):           # all MPPIs solve at the same time
            m.send(i, *s)
        rep = [m.recv(i) for m in mppis]
        td = time.perf_counter()
        cmd = [c.command(r[1], r[2], s[3]) for c, r, s in zip(cars, rep, st)]
        if par:
            list(pool.map(lambda cu: cu[0].veh.control(**cu[1]), zip(cars, cmd)))
        else:
            for c, u in zip(cars, cmd):
                c.veh.control(**u)
        te = time.perf_counter()
        bng.control.step(1, wait=True)
        tf = time.perf_counter()
        if i >= WARMUP:
            for k, (a, b) in zip(keys, ((ta, tb), (tb, tc), (tc, td), (td, te), (te, tf),
                                        (ta, tf))):
                rec[k].append((b - a) * 1000.0)
            rec["solve"].append(max(r[3] for r in rep))
            for tr, s in zip(trace, st):
                tr.append(s)
        if (i + 1) % 100 == 0:
            print(f"  step {i + 1}/{n_total}: {mean(rec['iter'][-80:]):.1f} ms/step")
    return rec, trace


def motion_check(trace):
    """Per car: driven distance / sum(v * DT) (1 = every step is 0.05 s) and mean speed."""
    out = []
    for tr in trace:
        dist = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(tr, tr[1:]))
        vint = sum(max(0.0, a[3]) * DT for a in tr[:-1])
        out.append((dist / vint if vint > 1e-6 else float("nan"),
                    mean([max(0.0, a[3]) for a in tr])))
    return out


def run_loop(bng, launch, clock, n, stamp, raw, pool):
    name = f"{clock}_n{n}"
    print(f"\n=== {launch} | {name} ===", flush=True)
    WATCH.beat(name)
    row = dict(stamp=stamp, launch=launch, clock=clock, n_cars=n, steps=STEPS[clock],
               iter_ms_mean="", iter_ms_p50="", iter_ms_p95="", pause_ms="", poll_ms="",
               mppi_ms="", solve_ms="", ctrl_ms="", step_ms="", rt_factor_per_car="",
               car_s_per_s="", dt_check_min="", dt_check_max="", speed_min="",
               speed_max="", load_s="", mppi_start_s="", gpu_mem_mb_util_pct="", note="")
    mppis = []
    try:
        t0 = time.perf_counter()
        cars = [Car(k, *SLOTS[k]) for k in range(n)]
        make_scenario(bng, f"speed_{name}", cars, OBSTACLES)
        for c in cars:
            c.veh.sensors.poll("state")
            c.calibrate()
        row["load_s"] = round(time.perf_counter() - t0, 1)
        WATCH.beat()
        t1 = time.perf_counter()
        mppis = [Mppi(k) for k in range(n)]
        if not all(m.handshake() for m in mppis):
            raise RuntimeError("an MPPI process did not start (GPU memory?)")
        row["mppi_start_s"] = round(time.perf_counter() - t1, 1)
        WATCH.beat()
        set_clock(bng, clock)
        rec, trace = drive(bng, cars, mppis, clock, pool)
        row["gpu_mem_mb_util_pct"] = gpu_usage()
        it = rec["iter"]
        row.update(iter_ms_mean=round(mean(it), 2), iter_ms_p50=round(pct(it, 0.5), 2),
                   iter_ms_p95=round(pct(it, 0.95), 2))
        for k in ("pause", "poll", "mppi", "solve", "ctrl", "step"):
            row[f"{k}_ms"] = round(mean(rec[k]), 2)
        rtf = DT * 1000.0 / mean(it)
        row.update(rt_factor_per_car=round(rtf, 3), car_s_per_s=round(n * rtf, 3))
        mc = motion_check(trace)
        row.update(dt_check_min=round(min(r for r, _ in mc), 3),
                   dt_check_max=round(max(r for r, _ in mc), 3),
                   speed_min=round(min(v for _, v in mc), 2),
                   speed_max=round(max(v for _, v in mc), 2))
        raw["loops"][name] = dict(row=row, rec=rec,
                                  trace=[[list(map(lambda q: round(q, 3), s))
                                          for s in tr[::5]] for tr in trace])
    except Exception as e:
        row["note"] = f"{type(e).__name__}: {e}"
        print(f"  FAILED: {row['note']}")
    finally:
        for m in mppis:
            m.close()
        WATCH.procs.clear()
    append_row(os.path.join(OUT, "loop.csv"), row)
    print("  " + ", ".join(f"{k}={row[k]}" for k in (
        "iter_ms_mean", "pause_ms", "poll_ms", "mppi_ms", "solve_ms", "ctrl_ms", "step_ms",
        "rt_factor_per_car", "car_s_per_s", "dt_check_min", "dt_check_max", "speed_min",
        "speed_max", "load_s", "mppi_start_s", "gpu_mem_mb_util_pct")), flush=True)


# ---------------------------------------------------------------- realtime (Log/39)
def car_loop(car, mppi, stop, out):
    """One car, the bridge's realtime loop: read state, solve, send control, repeat.
    Nothing waits for the other cars and nothing steps the sim."""
    i = 0
    try:
        while not stop.is_set():
            ta = time.perf_counter()
            car.veh.sensors.poll("state")
            tb = time.perf_counter()
            s = car.mppi_state()
            mppi.send(i, *s)
            r = mppi.recv(i)
            tc = time.perf_counter()
            car.veh.control(**car.command(r[1], r[2], s[3]))
            td = time.perf_counter()
            # (wall start, poll ms, mppi ms, control ms, solve ms, mx, my, myaw, v)
            out["rec"].append((ta, (tb - ta) * 1e3, (tc - tb) * 1e3, (td - tc) * 1e3, r[3])
                              + tuple(s))
            i += 1
    except Exception as e:
        out["err"] = f"{type(e).__name__}: {e}"


def gpu_pair():
    """(GPU memory used MB, GPU utilisation %) from nvidia-smi."""
    try:
        r = subprocess.run(["nvidia-smi", "--query-gpu=memory.used,utilization.gpu",
                            "--format=csv,noheader,nounits"],
                           capture_output=True, text=True, timeout=10)
        mem, util = (float(x) for x in r.stdout.strip().split(","))
        return mem, util
    except Exception:
        return float("nan"), float("nan")


def drive_realtime(bng, cars, mppis):
    """Every car's loop in its own thread on the sim's own clock. The main thread samples
    the sim time (Timer sensor on car 0; only this thread uses the GE connection), CPU and
    GPU load every ~4 s. Returns the per-car records and the samples."""
    cars[0].veh.sensors.attach("timer", Timer())
    samples = []                     # (wall, sim time, cpu % since last, gpu MB, gpu %)

    def sample():
        w0 = time.perf_counter()
        cars[0].veh.sensors.poll("timer")
        w1 = time.perf_counter()
        gm, gu = gpu_pair()
        samples.append(((w0 + w1) / 2.0, float(cars[0].veh.sensors["timer"]["time"]),
                        psutil.cpu_percent(None), gm, gu))

    stop = threading.Event()
    outs = [dict(rec=[], err=None) for _ in cars]
    threads = [threading.Thread(target=car_loop, args=(c, m, stop, o), daemon=True)
               for c, m, o in zip(cars, mppis, outs)]
    psutil.cpu_percent(None)
    t0 = time.perf_counter()
    for th in threads:
        th.start()
    while time.perf_counter() - t0 < RT_WARMUP_S:
        time.sleep(0.5)
        WATCH.beat()
    sample()                                                  # window start
    while samples[-1][0] - samples[0][0] < RT_WINDOW_S:
        time.sleep(4.0)
        WATCH.beat()
        sample()
    stop.set()
    for th in threads:
        th.join(timeout=30)
    bng.control.pause()
    return outs, samples


def summarize_realtime(row, n, outs, samples):
    """Fill the realtime.csv row; returns per-car summaries for the raw JSON."""
    w0, w1 = samples[0][0], samples[-1][0]
    wall = w1 - w0
    rtf = (samples[-1][1] - samples[0][1]) / wall           # sim seconds per wall second
    path = np.loadtxt(os.path.join(PROJ, CFG["REF_PATH_FILE"]), delimiter=",",
                      skiprows=1)[:, :2]
    per = []
    for o in outs:
        rec = [r for r in o["rec"] if w0 <= r[0] <= w1]
        if len(rec) < 2:
            per.append(None)
            continue
        xy = np.array([[r[5], r[6]] for r in rec])
        dev = np.sqrt(((xy[:, None, :] - path[None, :, :]) ** 2).sum(-1)).min(1)
        dist = float(np.hypot(*np.diff(xy, axis=0).T).sum())
        vdt = sum(max(0.0, a[8]) * (b[0] - a[0]) for a, b in zip(rec, rec[1:]))
        per.append(dict(loops=len(rec),
                        period=[(b[0] - a[0]) * 1e3 for a, b in zip(rec, rec[1:])],
                        poll=[r[1] for r in rec], mppi=[r[2] for r in rec],
                        ctrl=[r[3] for r in rec], solve=[r[4] for r in rec],
                        dev_mean=float(dev.mean()), dev_max=float(dev.max()),
                        rtf_motion=dist / vdt if vdt > 1e-6 else float("nan"),
                        speed=float(np.mean([max(0.0, r[8]) for r in rec]))))
    ok = [p for p in per if p]

    def pooled(k):
        return [x for p in ok for x in p[k]]

    hz = [p["loops"] / wall for p in ok]
    row.update(
        window_s=round(wall, 1), rtf=round(rtf, 3), car_s_per_s=round(n * rtf, 3),
        rtf_motion_min=round(min(p["rtf_motion"] for p in ok), 3),
        rtf_motion_max=round(max(p["rtf_motion"] for p in ok), 3),
        hz_wall_min=round(min(hz), 1), hz_wall_max=round(max(hz), 1),
        hz_sim_mean=round(mean(hz) / rtf, 1),
        loop_ms_mean=round(mean(pooled("period")), 1),
        loop_ms_p95=round(pct(pooled("period"), 0.95), 1),
        poll_ms=round(mean(pooled("poll")), 1), mppi_ms=round(mean(pooled("mppi")), 1),
        ctrl_ms=round(mean(pooled("ctrl")), 1),
        solve_ms_p50=round(pct(pooled("solve"), 0.5), 1),
        solve_ms_p95=round(pct(pooled("solve"), 0.95), 1),
        dev_mean_m=round(mean([p["dev_mean"] for p in ok]), 3),
        dev_max_m=round(max(p["dev_max"] for p in ok), 3),
        speed_mean=round(mean([p["speed"] for p in ok]), 2),
        cpu_pct=round(mean([s[2] for s in samples[1:]]), 1),
        gpu_util_pct=round(mean([s[4] for s in samples[1:]]), 1),
        gpu_mem_mb=max(s[3] for s in samples),
        note="; ".join(f"car{k}: {o['err']}" for k, o in enumerate(outs) if o["err"]))
    return [{k: v for k, v in p.items() if k in ("loops", "dev_mean", "dev_max",
                                                 "rtf_motion", "speed")} if p else None
            for p in per]


def run_realtime(bng, launch, clock, n, stamp, raw):
    name = f"{clock}_n{n}"
    print(f"\n=== {launch} | {name} ===", flush=True)
    WATCH.beat(name)
    row = dict(stamp=stamp, launch=launch, clock=clock, n_cars=n,
               fps_limit=RT_CLOCKS[clock] or "none", window_s="", rtf="", car_s_per_s="",
               rtf_motion_min="", rtf_motion_max="", hz_wall_min="", hz_wall_max="",
               hz_sim_mean="", loop_ms_mean="", loop_ms_p95="", poll_ms="", mppi_ms="",
               ctrl_ms="", solve_ms_p50="", solve_ms_p95="", dev_mean_m="", dev_max_m="",
               speed_mean="", cpu_pct="", gpu_util_pct="", gpu_mem_mb="", load_s="",
               note="")
    mppis = []
    try:
        t0 = time.perf_counter()
        cars = [Car(k, *SLOTS[k]) for k in range(n)]
        make_scenario(bng, f"rt_{name}", cars, OBSTACLES)
        for c in cars:
            c.veh.sensors.poll("state")
            c.calibrate()
        row["load_s"] = round(time.perf_counter() - t0, 1)
        WATCH.beat()
        mppis = [Mppi(k) for k in range(n)]
        if not all(m.handshake() for m in mppis):
            raise RuntimeError("an MPPI process did not start (GPU memory?)")
        WATCH.beat()
        set_realtime(bng, RT_CLOCKS[clock])
        outs, samples = drive_realtime(bng, cars, mppis)
        raw["realtime"][name] = dict(                 # raw first, the summary fills row
            row=row, samples=samples,
            recs=[[[round(x, 4) for x in r] for r in o["rec"]] for o in outs])
        raw["realtime"][name]["per_car"] = summarize_realtime(row, n, outs, samples)
    except Exception as e:
        row["note"] = f"{type(e).__name__}: {e}"
        print(f"  FAILED: {row['note']}")
    finally:
        for m in mppis:
            m.close()
        WATCH.procs.clear()
    append_row(os.path.join(OUT, "realtime.csv"), row)
    print("  " + ", ".join(f"{k}={row[k]}" for k in (
        "rtf", "car_s_per_s", "rtf_motion_min", "rtf_motion_max", "hz_wall_min",
        "hz_wall_max", "hz_sim_mean", "loop_ms_mean", "loop_ms_p95", "poll_ms", "mppi_ms",
        "ctrl_ms", "solve_ms_p50", "solve_ms_p95", "dev_mean_m", "dev_max_m", "speed_mean",
        "cpu_pct", "gpu_util_pct", "gpu_mem_mb", "load_s", "note")), flush=True)


# ---------------------------------------------------------------- resets
def height_grid(n_px, scale):
    """The bridge's heightmap for the (0, 0) spot: world (wx, wy) -> MPPI (-wy, wx)."""
    zclamp = float(CFG.get("TERRAIN", {}).get("z_max", 1.0))
    bmp = 128
    while bmp <= n_px:
        bmp *= 2
    half = 0.5 * bmp * scale
    zones = load_roughness_zones(ROUGHNESS)
    grid, zmin, zmax = {}, 1e9, -1e9
    for i in range(n_px):
        wx = -half + i * scale
        row = {}
        for j in range(n_px):
            wy = -half + j * scale
            h = max(-zclamp, min(zclamp, terrain_height(-wy, wx, zones)))
            row[j] = h
            zmin, zmax = min(zmin, h), max(zmax, h)
        grid[i] = row
    return grid, zmin, zmax, half


def import_terrain(bng, grid, n_px, scale, zmin, zmax, half):
    p = os.path.join(os.path.dirname(beamngpy.__file__), "tools", "terrain_import.py")
    spec = importlib.util.spec_from_file_location("bng_terrain_import", p)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)             # beamngpy.tools/__init__ needs fastapi
    mod.Terrain_Importer.import_heightmap(bng, grid, n_px, n_px, scale=scale, zMin=zmin,
                                          zMax=zmax, isYFlipped=True)
    bng.control.queue_lua_command(
        "if core_terrain.getTerrain() then "
        f"core_terrain.getTerrain():setPosition(vec3({-half},{-half},0)); "
        "be:reloadCollision() end")


def measure_resets(bng, launch, stamp, raw):
    print(f"\n=== {launch} | resets (1 car, fast) ===", flush=True)

    def log(item, seconds, note=""):
        raw["resets"][item] = seconds
        append_row(os.path.join(OUT, "reset.csv"),
                   dict(stamp=stamp, launch=launch, item=item,
                        seconds=round(seconds, 3), note=note))
        print(f"  {item}: {seconds:.3f} s {note}", flush=True)

    def timed(item, fn):
        WATCH.beat(item)
        t = time.perf_counter()
        try:
            fn()
            log(item, time.perf_counter() - t)
        except Exception as e:
            log(item, time.perf_counter() - t, f"FAILED {type(e).__name__}: {e}")

    def settle(n=10):
        bng.control.pause()
        bng.control.step(n, wait=True)

    car = Car(0, *SLOTS[0])

    def load_first():
        make_scenario(bng, "speed_reset", [car], OBSTACLES)
        set_clock(bng, "fast")
        settle()
    timed("scenario_load_1car", load_first)
    try:                                                          # drive off a little
        car.veh.control(throttle=0.3, brake=0.0, steering=0.2)
        bng.control.step(40, wait=True)
    except Exception as e:
        print(f"  drive-off failed: {e}")

    def teleport():
        car.veh.teleport(pos=car.spawn, rot_quat=(0.0, 0.0, 0.0, 1.0), reset=True)
        settle()
    timed("teleport_reset+10steps", teleport)

    def restart():
        bng.scenario.restart()
        set_clock(bng, "fast")
        settle()
    timed("scenario_restart+10steps", restart)

    for n_px in (255, 511):
        WATCH.beat(f"terrain {n_px}")
        t = time.perf_counter()
        grid, zmin, zmax, half = height_grid(n_px, 0.5)
        log(f"terrain_{n_px}px_grid_python", time.perf_counter() - t)

        def imp():
            import_terrain(bng, grid, n_px, 0.5, zmin, zmax, half)
            car.veh.teleport(pos=(car.spawn[0], car.spawn[1], 0.5 + zmax + 1.0),
                             rot_quat=(0.0, 0.0, 0.0, 1.0), reset=True)
            settle(30)
        timed(f"terrain_{n_px}px_import+30steps", imp)

    # Last, because a second level load crashes BeamNG under -gfx null.
    car2 = Car(0, *SLOTS[0])
    moved = [[o[0] + 1.0, o[1], o[2]] for o in OBSTACLES]

    def new_layout():
        make_scenario(bng, "speed_reset2", [car2], moved)
        set_clock(bng, "fast")
        settle()
    timed("new_layout_reload+10steps", new_layout)


# ---------------------------------------------------------------- main
def main():
    launch = (sys.argv[1] if len(sys.argv) > 1 else "rendered").lower()
    if launch not in ("rendered", "headless", "nogpu"):
        sys.exit("usage: python experiments/beamng_speed_test.py rendered|headless|nogpu [item ...]")
    items = sys.argv[2:] or ["now:1", "fast:1", "fast:2", "fast:4", "fast:8", "fast_seq:4",
                             "resets"]
    configs = []
    for it in items:
        if it == "resets":
            continue
        clock, _, n = it.rpartition(":")
        configs.append((clock or "fast", int(n)))
    if any(c not in STEPS and c not in RT_CLOCKS for c, _ in configs):
        sys.exit("clock must be now, fast, fast_seq, rt or rt_nolimit")
    ns = [n for _, n in configs] or [1]
    if max(ns) > len(SLOTS):
        sys.exit(f"at most {len(SLOTS)} cars")
    stamp = time.strftime("%Y%m%d_%H%M%S")
    os.makedirs(OUT, exist_ok=True)
    raw = {"launch": launch, "stamp": stamp, "loops": {}, "realtime": {}, "resets": {}}
    raw_path = os.path.join(OUT, f"{stamp}_{launch}.json")
    WATCH.start()
    WATCH.beat("launch")
    pool = ThreadPoolExecutor(max_workers=max(ns))
    fps_snap = read_fps_settings()
    bng = BeamNGpy("localhost", 25252, home=BNG_HOME, user=BNG_USER,
                   headless=(launch != "rendered"), nogpu=(launch == "nogpu"))
    t = time.perf_counter()
    bng.open()
    WATCH.bng = bng
    # As in the training env (Log/41: dust from many cars on dirt slowed every frame). In
    # Log/53 it made no difference here: 8 cars ran at 16.5 Hz with and without it.
    bng.settings.set_particles_enabled(False)
    t_open = time.perf_counter() - t
    append_row(os.path.join(OUT, "reset.csv"), dict(stamp=stamp, launch=launch,
               item="beamng_launch", seconds=round(t_open, 3), note=""))
    print(f"[speed_test] {launch}: BeamNG up in {t_open:.1f} s; items {items}", flush=True)
    try:
        for clock, n in configs:
            if clock in RT_CLOCKS:
                run_realtime(bng, launch, clock, n, stamp, raw)
            else:
                run_loop(bng, launch, clock, n, stamp, raw, pool)
            with open(raw_path, "w") as f:
                json.dump(raw, f)
        if "resets" in items:
            measure_resets(bng, launch, stamp, raw)
    finally:
        with open(raw_path, "w") as f:
            json.dump(raw, f)
        WATCH.beat("close")
        try:
            bng.settings.set_particles_enabled(True)
            bng.settings.set_deterministic(20)
            bng.settings.set_steps_per_second(50)    # = settings.json before (bridge realtime)
        except Exception:
            pass
        try:
            bng.close()
        except Exception:
            pass
        restore_fps_settings(fps_snap)
        print(f"[speed_test] done -> {os.path.relpath(OUT, PROJ)}", flush=True)


if __name__ == "__main__":
    main()
