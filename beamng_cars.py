"""
beamng_cars.py - BeamNG with several cars, each driven by its own MPPI.

The BeamNG side of the RL environment (beamng_rl_env.py):
  * BeamNG: where it is installed, its frame-limit settings (put back after a run), and a
    watchdog that kills everything if BeamNG stops answering (beamngpy has no timeouts).
  * Car: one etk800 with the bridge's frame transform and steering (beamng_bridge.py), and the pedal
    both use (beamng_pedal.py, which also hands the controls to BeamNG).
  * Mppi: one MppiCpp.exe per car, in server mode on its own UDP port pair. A ResetPacket
    loads a layout (scenario.json + its elevation map); every control step sends the state and
    the cost weights and gets steering and acceleration back (protocol: rl_task.py).
  * The scene. Our own tracks: every car on its own copy of the oval on the tech_ground level
    (SLOTS, rl_config.json beamng section), the obstacles as cylinders, the roughness zones as
    one heightmap under all ovals. Routes on another level (Log/82): only the cars; the level
    stays as it is.
  * Realtime: a 50 fps limit like the bridge and the simulation on its own clock.

Until Log/56 these parts lived in the measurement scripts of Log/38 and Log/41;
experiments/beamng_speed_test.py uses them from here.
"""
import csv
import ctypes
import glob
import json
import math
import os
import socket
import struct
import subprocess
import threading
import time

import numpy as np
import psutil
from PIL import Image
from beamngpy import Scenario, Vehicle

import rl_task as E
from beamng_frame import cylinder, middle_state, reported_node
from beamng_level import BNG_HOME, BNG_USER, to_mppi
from beamng_pedal import Pedal
from rl_scenarios import TER_RES, TER_ZCLAMP, V_REF, ground_height
from rl_settings import RL

PROJ = os.path.dirname(os.path.abspath(__file__))
EXE = os.path.join(PROJ, "MppiCpp.exe")
CFG = E.CFG                               # the controller's config.json
MAX_STEER = CFG["max_steer_abs"]

N_CARS = int(RL["beamng"]["n_cars"])
# Start spots, all inside one +-128 m heightmap (a 1024-px map for a wider spread halved the
# control rate to 16 Hz: rendering). Each oval (x in [x0, x0+30], y in [y0-30, y0+30]) is
# >= 10 m inside the map, >= 20 m from the next oval and >= 7.5 m from every tree, pole, rock
# and debris item of tech_ground. Bushes and ground vines are left out: the cars drive
# through them without contact (bridge oval; Log/41 test).
SLOTS = [tuple(s) for s in RL["beamng"]["slots"]]
if len(SLOTS) < N_CARS:
    raise ValueError(f"rl_config.json: {N_CARS} cars but only {len(SLOTS)} slots")
BASE_PORT = int(RL["beamng"]["base_port"])   # car k: MppiCpp on BASE_PORT + 2k, Python on +2k+1
FPS = 50                                      # the bridge's realtime frame limit (Log/40)

TER_N = 511                          # 511 px of data in a 512 square: +-128 m at 0.5 m
TER_BMP = 512
TER_HALF = 0.5 * TER_BMP * TER_RES
# Own folder for BeamNG's terrain generator. Its layer maps must have the heightmap's size,
# and terrain/ (beamngpy's importer, the bridge) holds 256-px ones: a 512- or 1024-px import
# there comes out broken (a 256 m block, 512 m high; Log/41). The generator makes fresh
# layer maps of the right size in an empty folder.
TER_DIR_BNG = "terrain_headroom"
TER_DIR = os.path.join(BNG_USER, "current", TER_DIR_BNG)


# ---------------------------------------------------------------- watchdog
class Watchdog(threading.Thread):
    """beamngpy requests have no timeout: kill everything if nothing moves for LIMIT s.
    Measured on the monotonic clock: a wall-clock jump (the PC's clock jumped ~19 h forward on
    2026-12-15, Log/69) made it kill a healthy BeamNG start."""
    LIMIT = 240

    def __init__(self):
        super().__init__(daemon=True)
        self.last, self.what, self.bng, self.procs = time.monotonic(), "start", None, []

    def beat(self, what=None, extra=0):
        """Something moved. extra: the next step may take so many seconds more than LIMIT."""
        self.last = time.monotonic() + extra
        if what:
            self.what = what

    def run(self):
        while True:
            time.sleep(5)
            if time.monotonic() - self.last > self.LIMIT:
                print(f"\n[WATCHDOG] no progress for {self.LIMIT} s during '{self.what}' "
                      "-> killing BeamNG and the MPPIs", flush=True)
                for p in self.procs:
                    try:
                        p.kill()
                    except Exception:
                        pass
                try:
                    self.bng.process.kill()
                except Exception:
                    pass
                subprocess.run(["taskkill", "/F", "/IM", "beamng.tech.x64.exe"],
                               capture_output=True)
                os._exit(3)


WATCH = Watchdog()


# ---------------------------------------------------------------- BeamNG's frame limit
# BeamNG may not save the last API change before it closes (2026-11-28: a run left the
# limit off at 20 instead of on at 50), so a run snapshots these keys of its settings.json
# and writes them back after BeamNG has closed.
SETTINGS_JSON = os.path.join(BNG_USER, "current", "settings", "settings.json")
FPS_KEYS = ("fpsLimit", "fpsLimitEnabled", "fpsLimitBackgroundEnabled")


def read_fps_settings():
    """The frame-limit keys of BeamNG's settings.json (None = key absent = BeamNG default)."""
    try:
        with open(SETTINGS_JSON, encoding="utf-8") as f:
            d = json.load(f)
        return {k: d.get(k) for k in FPS_KEYS}
    except Exception as e:
        print(f"[beamng] WARNING: cannot read {SETTINGS_JSON}: {e}")
        return None


def restore_fps_settings(snap):
    """Write the frame-limit keys back as they were before the run (BeamNG closed)."""
    if not snap:
        return
    for _ in range(30):                      # let the closing BeamNG finish its own writes
        r = subprocess.run(["tasklist", "/FI", "IMAGENAME eq BeamNG.tech.x64.exe", "/NH"],
                           capture_output=True, text=True)
        if "BeamNG.tech" not in r.stdout:
            break
        time.sleep(0.5)
    try:
        with open(SETTINGS_JSON, encoding="utf-8") as f:
            d = json.load(f)
        if all(d.get(k) == v for k, v in snap.items()):
            return
        for k, v in snap.items():
            if v is None:
                d.pop(k, None)
            else:
                d[k] = v
        with open(SETTINGS_JSON, "w", encoding="utf-8", newline="\n") as f:
            f.write(json.dumps(d, indent=2, separators=(",", ":"), sort_keys=True) + "\n")
        print(f"[beamng] frame-limit settings put back: {snap}", flush=True)
    except Exception as e:
        print(f"[beamng] WARNING: could not put the frame-limit settings back: {e}")


def keep_fine_timer():
    """Call after BeamNG has opened: Windows is to honour its timer request even when nobody sees
    its window (training has none). Windows 11 may ignore it then, hours into a run too: the frame
    limiter oversleeps, a frame takes 28-31 ms instead of 20, and the control rate falls from 25
    to 16-18 Hz while the computer idles (Log/100). Lasts as long as this BeamNG runs."""
    k = ctypes.WinDLL("kernel32")
    k.OpenProcess.restype = ctypes.c_void_p
    k.SetProcessInformation.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p,
                                        ctypes.c_ulong]
    k.CloseHandle.argtypes = [ctypes.c_void_p]
    # PROCESS_POWER_THROTTLING_STATE: version 1, IGNORE_TIMER_RESOLUTION (4) set by us, to off
    state = (ctypes.c_ulong * 3)(1, 4, 0)
    for p in psutil.process_iter(["name"]):
        if (p.info["name"] or "").lower().startswith("beamng"):
            h = k.OpenProcess(0x0200, False, p.pid)                # PROCESS_SET_INFORMATION
            if not h or not k.SetProcessInformation(h, 4, state, ctypes.sizeof(state)):
                print("[beamng] WARNING: Windows may ignore BeamNG's timer request; the control "
                      "rate can fall to 16 Hz", flush=True)
            if h:
                k.CloseHandle(h)


def set_realtime(bng, fps_limit):
    """The bridge's realtime switch: frame limit (50 like the bridge, or none), the sim on
    its own clock, resumed. BeamNG still answers requests once per frame."""
    if fps_limit:
        bng.settings.set_steps_per_second(fps_limit)
    else:
        bng.settings.remove_step_limit()
    bng.settings.set_nondeterministic()
    bng.control.resume()


def append_row(path, row):
    """One row (a dict) appended to a CSV file; the header is written with the first row."""
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)


# ---------------------------------------------------------------- the car
def quat_to_yaw(qx, qy, qz, qw):
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


class Car:
    """One etk800 with the bridge's frame transform and control mapping."""

    def __init__(self, k, x0, y0, z0=0.0, yaw0=0.0):
        self.k = k
        self.veh = Vehicle(f"car{k}", model="etk800", license=f"RL{k}")
        self.pedal = Pedal(V_REF)
        self.set_start(x0, y0, z0, yaw0)

    def set_start(self, x0, y0, z0=0.0, yaw0=0.0):
        """Where the car starts (self.start: BeamNG's position and rotation): its middle at the world
        point (x0, y0), 0.5 m above the height z0 (a higher drop dents it, Log/41), with MPPI
        heading yaw0. (x0, y0) is the origin of the car's MPPI frame, in which its obstacles and
        its ground are given; heading 0 is the identity quaternion, and BeamNG's quaternions turn
        the other way round."""
        self.x0, self.y0, self.yaw0 = float(x0), float(y0), float(yaw0)
        self.start = dict(pos=(*to_world(x0, y0, *reported_node(0.0, 0.0, yaw0)), z0 + 0.5),
                          rot_quat=(0.0, 0.0, -math.sin(0.5 * yaw0), math.cos(0.5 * yaw0)))
        self.reset_controls()

    def reset_controls(self):
        self.steer = 0.0
        self.pedal.reset()

    def mppi_state(self):                    # beamng_bridge.py world_to_mppi + signed v
        """(x, y, yaw, v) of the car's middle, the MPPI's state point."""
        s = self.veh.sensors["state"]
        mx, my = to_mppi((self.x0, self.y0), *s["pos"][:2])
        vmx, vmy = to_mppi((0.0, 0.0), *s["vel"][:2])
        myaw = -quat_to_yaw(*s["rotation"])
        myaw = (myaw + math.pi) % (2 * math.pi) - math.pi
        mx, my, myaw, v = middle_state(mx, my, myaw, vmx * math.cos(myaw) + vmy * math.sin(myaw),
                                       vmy * math.cos(myaw) - vmx * math.sin(myaw))
        return mx, my, myaw, (0.0 if abs(v) < 0.1 else v)

    def command(self, steer_rad, accel, v, t):         # bridge: steer sign + slew, pedal
        raw = max(-1.0, min(1.0, -steer_rad / MAX_STEER))
        self.steer += max(-0.30, min(0.30, raw - self.steer))
        throttle, brake = self.pedal(accel, v, t)
        return dict(steering=self.steer, throttle=throttle, brake=brake)


def to_world(x0, y0, mx, my):
    """The world point of MPPI (mx, my) for a car whose start is at (x0, y0): the bridge's nominal
    transform (its inverse: beamng_level.to_mppi)."""
    return x0 + my, y0 - mx


# ---------------------------------------------------------------- the car's controller
class Mppi:
    """MppiCpp.exe in server mode: layouts by ResetPacket, controls by StateWeightsPacket."""

    def __init__(self, k, log_dir):
        self.port_cpp, self.port_py = BASE_PORT + 2 * k, BASE_PORT + 2 * k + 1
        self.log = open(os.path.join(log_dir, f"mppi_car{k}.log"), "w")
        self.proc = subprocess.Popen([EXE, str(self.port_cpp), str(self.port_py), "server"],
                                     cwd=PROJ, stdout=self.log, stderr=subprocess.STDOUT)
        WATCH.procs.append(self.proc)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", self.port_py))
        self.addr = ("127.0.0.1", self.port_cpp)

    def _recv(self, timeout, accept):
        """Next ControlPacket for which accept(pkt) holds (stale acks are skipped)."""
        self.sock.settimeout(timeout)
        while True:
            try:
                data, _ = self.sock.recvfrom(1024)
            except ConnectionResetError:          # ICMP from a port not bound yet
                continue
            if len(data) == struct.calcsize(E.CTRL_FMT):
                pkt = struct.unpack(E.CTRL_FMT, data)
                if accept(pkt):
                    return pkt

    def load(self, scn_dir, deadline_s=60.0):
        """Load a layout (scenario.json + its elevation map); also waits out the CUDA start-up."""
        pkt = struct.pack(E.RESET_FMT, E.RESET_MAGIC, 0,
                          scn_dir.replace("\\", "/").encode()[:255])
        end = time.monotonic() + deadline_s
        while time.monotonic() < end:
            if self.proc.poll() is not None:
                raise RuntimeError(f"MppiCpp on port {self.port_cpp} exited")
            self.sock.sendto(pkt, self.addr)
            try:
                flag = self._recv(0.5, lambda p: p[4] in (2, -1))[4]
            except socket.timeout:
                continue
            if flag == 2:
                return
            raise RuntimeError(f"MppiCpp could not load {scn_dir}")
        raise RuntimeError(f"MppiCpp on port {self.port_cpp} did not answer the ResetPacket")

    def solve(self, t, s, w):
        """State s = (x, y, yaw, v) and the five weights w (rl_task.W_NAMES) -> ControlPacket
        (t, steer, accel, solve_ms, flag)."""
        x, y, yaw, v = s
        self.sock.sendto(struct.pack(E.STATE_W_FMT, t, x, y, yaw, max(0.0, v), 1, 0, *w),
                         self.addr)
        return self._recv(10.0, lambda p: p[4] in (0, 1) and abs(p[0] - t) < 1e-9)

    def close(self):
        try:
            self.sock.sendto(struct.pack(E.STATE_FMT, 0.0, 0.0, 0.0, 0.0, 0.0, 0), self.addr)
            self.proc.wait(5)
        except Exception:
            self.proc.kill()
        self.sock.close()
        self.log.close()


# ---------------------------------------------------------------- the scene
def load_scene(bng, name, level, cars, circles=()):
    """The cars at their starts on a level of BeamNG, and for our own tracks the obstacle
    cylinders of every car's track (circles: one array per car); deterministic 20 Hz while
    loading, as the bridge."""
    scn = Scenario(level, name)
    for c in cars:
        scn.add_vehicle(c.veh, **c.start)
    for c, mine in zip(cars, circles):
        for oi, (ox, oy, r) in enumerate(mine):
            scn.add_procedural_mesh(cylinder(*to_world(c.x0, c.y0, ox, oy), r, f"obs_{c.k}_{oi}"))
    scn.make(bng)
    bng.settings.set_deterministic(20)
    bng.scenario.load(scn)
    bng.scenario.start()
    for c in cars:
        c.veh.control(throttle=0.0, brake=0.0, steering=0.0)
    bng.control.step(10, wait=True)


def build_heightmap_slots(zone_lists):
    """One heightmap for all ovals: under oval k the ground of zone_lists[k], from the function
    that also makes the MPPI's elevation map (rl_scenarios.ground_height, Log/78). Every cell
    takes its nearest oval, in that car's MPPI frame. None if no oval has a rough zone (flat
    ground)."""
    if not any(zone_lists):
        return None
    w = -TER_HALF + np.arange(TER_N) * TER_RES
    H = np.zeros((TER_N, TER_N))
    slots = SLOTS[:N_CARS]
    centres = np.array([(x0 + 15.0, y0) for x0, y0 in slots])      # oval centres, world
    for k, (x0, y0) in enumerate(slots):
        if not zone_lists[k]:
            continue
        i0, i1 = [int(np.clip((v + TER_HALF) / TER_RES, 0, TER_N)) for v in (x0 - 25, x0 + 55)]
        j0, j1 = [int(np.clip((v + TER_HALF) / TER_RES, 0, TER_N)) for v in (y0 - 55, y0 + 55)]
        WX, WY = np.meshgrid(w[i0:i1], w[j0:j1], indexing="ij")
        dk = (WX - centres[k, 0]) ** 2 + (WY - centres[k, 1]) ** 2
        dmin = np.min([(WX - cx) ** 2 + (WY - cy) ** 2 for cx, cy in centres], axis=0)
        h = ground_height(-(WY - y0), WX - x0, zone_lists[k])       # in its MPPI frame
        H[i0:i1, j0:j1] = np.where(dk <= dmin, h, H[i0:i1, j0:j1])
    H = np.clip(H, -TER_ZCLAMP, TER_ZCLAMP)
    zmin, zmax = float(H.min()), float(H.max())
    if zmax - zmin < 1e-6:
        return None
    return H, zmin, zmax


def import_heightmap(bng, H, zmin, zmax):
    """What beamngpy's Terrain_Importer does (tech/terrainImporter.lua), but the 16-bit PNG
    is written here and the generator runs on TER_DIR: pixel (x, y) = (H[x][y] - zmin)
    scaled to 0..65535, Y flipped, height range zmax - zmin, block moved to -+TER_HALF."""
    os.makedirs(TER_DIR, exist_ok=True)
    for f in glob.glob(os.path.join(TER_DIR, "*_layerMap_*.png")):
        os.remove(f)                 # the generator remakes them at this heightmap's size
    img = np.zeros((TER_BMP, TER_BMP), dtype=np.uint16)
    val = np.floor((H - zmin) * (65535.0 / (zmax - zmin)))
    img[:TER_N, :TER_N] = np.clip(val, 0, 65535).astype(np.uint16).T     # row y, column x
    im = Image.fromarray(img)
    assert im.mode == "I;16", im.mode
    im.save(os.path.join(TER_DIR, "temp_heightmap.png"))
    r = bng.control.queue_lua_command(
        "local tg = extensions.util_terrainGenerator.new() "
        f"tg:setUserDir('{TER_DIR_BNG}') "
        f"tg:setPngData('{TER_DIR_BNG}/temp_heightmap.png', {TER_BMP}, {zmax - zmin}, {TER_RES}, true) "
        "tg:setMaterials({filePath = 'levels/tech_ground/art/terrains/main.materials.json'}) "
        "tg:createTerrain() "
        "local t = core_terrain.getTerrain() "
        f"if not t then return 'no terrain' end "
        f"t:setPosition(vec3({-TER_HALF},{-TER_HALF},0)) be:reloadCollision() "
        "local out = {string.format('%.1f', t:getWorldBlockSize())} "
        f"for _, q in ipairs({{{','.join(f'{{{x},{y}}}' for x, y in SLOTS)}}}) do "
        "table.insert(out, string.format('%.3f', core_terrain.getTerrainHeight(vec3(q[1], q[2], 0)) or -999)) end "
        "return table.concat(out, ',')", response=True)
    # A failed import still builds a block (256 m wide, ground at 512 m), so check the
    # block size AND the ground under every start spot.
    vals = [float(v) for v in str(r).split(",")]
    expect = [float(H[int(round((x + TER_HALF) / TER_RES)), int(round((y + TER_HALF) / TER_RES))]
                    - zmin) for x, y in SLOTS]
    if abs(vals[0] - 2 * TER_HALF) > 0.1 or max(abs(a - b) for a, b in zip(vals[1:], expect)) > 0.02:
        raise RuntimeError(f"heightmap import failed: block {vals[0]} m (expected {2 * TER_HALF}), "
                           f"ground at the starts {vals[1:]} (expected {expect})")


def import_ground(bng, zone_lists):
    """The ground of our own tracks: the bumps of zone_lists[k] under oval k. Returns the world
    height of the elevation maps' 0: the imported terrain sits at H - zmin; without a rough zone
    the level's own flat ground stays, at 0."""
    hmap = build_heightmap_slots(zone_lists)
    if hmap is None:
        return 0.0
    H, zmin, zmax = hmap
    import_heightmap(bng, H, zmin, zmax)
    material = CFG["TERRAIN"].get("material")
    if material and material != "Grass":                # as the bridge
        bng.control.queue_lua_command(
            "local t = core_terrain.getTerrain(); "
            "if t then local ms = t:getMaterials(); "
            "for i = 1, #ms do "
            f"if ms[i]:getInternalName() == 'Grass' then t:updateMaterial(i-1, '{material}') end "
            "end end")
    bng.control.step(10, wait=True)
    return -zmin


def check_ground(bng, car, path, ground, n=20):
    """Does BeamNG's terrain have the elevation map's heights? Asks for n corners of the map along
    the path; a map that is turned, shifted or of another level would drive the car blind."""
    p = path.rows[np.linspace(0, path.n - 1, n).astype(int)]
    c = np.round((p[:, 0] - ground.x_min) / ground.res).astype(int)
    r = np.round((p[:, 1] - ground.y_min) / ground.res).astype(int)
    wx, wy = to_world(car.x0, car.y0, ground.x_min + c * ground.res, ground.y_min + r * ground.res)
    z = bng.control.queue_lua_command(
        "local out = {} "
        f"for _, q in ipairs({{{','.join(f'{{{x:.4f},{y:.4f}}}' for x, y in zip(wx, wy))}}}) do "
        "table.insert(out, string.format('%.4f', core_terrain.getTerrainHeight(vec3(q[1], q[2], 0)) or -999)) end "
        "return table.concat(out, ',')", response=True)
    off = np.abs(np.array([float(v) for v in str(z).split(",")]) - ground.z0 - ground.h[r, c])
    if off.max() > 0.02:
        raise RuntimeError(f"BeamNG's ground differs from the elevation map by up to {off.max():.3f} m")


def to_start(bng, cars):
    """Every car on its start, undamaged and at rest (paused clock). Standing still without
    throttle BeamNG's automatic holds the car with the brake, on a slope too."""
    bng.settings.set_deterministic(20)
    for c in cars:
        c.veh.teleport(**c.start, reset=True)
    for c in cars:
        c.veh.control(throttle=0.0, brake=0.0, steering=0.0)
    bng.control.step(40, wait=True)
    for c in cars:
        c.veh.sensors.poll("state")
        x, y, yaw, _ = c.mppi_state()
        turn = math.degrees(abs((yaw - c.yaw0 + math.pi) % (2.0 * math.pi) - math.pi))
        # On flat ground at most 2 cm and 0.2 deg; 14 cm and 5.8 deg where the start lay on a slope
        # of 7 deg ahead and 9 deg sideways (Log/101). The MPPI starts from where the car stands.
        if math.hypot(x, y) > 0.5 or turn > 15.0:
            raise RuntimeError(f"car {c.k} stands {math.hypot(x, y):.2f} m and {turn:.1f} deg "
                               "from its start")
