"""
beamng_cars.py - BeamNG with several cars, each driven by its own MPPI.

The BeamNG side of the RL environment (beamng_rl_env.py):
  * BeamNG: where it is installed, its frame-limit settings (put back after a run), and a
    watchdog that kills everything if BeamNG stops answering (beamngpy has no timeouts).
  * Car: one etk800 with the bridge's frame transform and control mapping (beamng_bridge.py).
  * Mppi: one MppiCpp.exe per car, in server mode on its own UDP port pair. A ResetPacket
    loads a layout (scenario.json + layer CSVs); every control step sends the state and the
    two layer weights and gets steering and acceleration back (protocol: rl_task.py).
  * The scene: every car on its own copy of the oval on the tech_ground level (SLOTS,
    rl_config.json beamng section), the obstacles as cylinders, the roughness zones and the
    elevation features (curbs, low blocks; Log/58) as one heightmap under all ovals.
  * Realtime: a 50 fps limit like the bridge and the simulation on its own clock.

Until Log/56 these parts lived in two measurement scripts, beamng_speed_test.py (Log/38) and
beamng_headroom.py (Log/41); both are in experiments/ now and use this module.
"""
import csv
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
from PIL import Image
from beamngpy import ProceduralCylinder, Scenario, Vehicle

import rl_task as E
from rl_settings import RL

PROJ = os.path.dirname(os.path.abspath(__file__))
BNG_HOME = r"D:\BeamNG.tech.v0.38.5.0"   # as in beamng_bridge.py
BNG_USER = r"D:\BeamNg"
EXE = os.path.join(PROJ, "MppiCpp.exe")
CFG = E.CFG                               # the controller's config.json
DT = E.DT                                 # control step [s]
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

TER = CFG.get("TERRAIN", {})
TER_RES = float(TER.get("resolution", 0.5))
TER_ZCLAMP = float(TER.get("z_max", 1.0))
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

    def beat(self, what=None):
        self.last = time.monotonic()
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

    def __init__(self, k, x0, y0):
        self.k, self.spawn = k, (float(x0), float(y0), 0.5)
        self.veh = Vehicle(f"car{k}", model="etk800", license=f"RL{k}")
        self.steer, self.integ = 0.0, 0.0

    def calibrate(self):                     # beamng_bridge.py "Spawn calibration"
        s = self.veh.sensors["state"]
        self.x0, self.y0, _ = s["pos"]
        yaw0 = quat_to_yaw(*s["rotation"])
        self.yaw_off = -yaw0
        pr = -(-math.pi / 2 + yaw0)
        self.c, self.s = math.cos(pr), math.sin(pr)

    def mppi_state(self):                    # beamng_bridge.py world_to_mppi + signed v
        s = self.veh.sensors["state"]
        px, py, _ = s["pos"]
        vx, vy, _ = s["vel"]
        dx, dy = px - self.x0, py - self.y0
        mx, my = self.c * dx - self.s * dy, self.s * dx + self.c * dy
        myaw = -(quat_to_yaw(*s["rotation"]) + self.yaw_off)
        myaw = (myaw + math.pi) % (2 * math.pi) - math.pi
        vmx, vmy = self.c * vx - self.s * vy, self.s * vx + self.c * vy
        v = vmx * math.cos(myaw) + vmy * math.sin(myaw)
        return mx, my, myaw, (0.0 if abs(v) < 0.1 else v)

    def command(self, steer_rad, accel, v):  # bridge: steer sign + slew, accel -> PI
        raw = max(-1.0, min(1.0, -steer_rad / MAX_STEER))
        self.steer += max(-0.30, min(0.30, raw - self.steer))
        v_meas = max(0.0, v)
        err = max(0.0, min(v_meas + accel * 0.25, 5.0)) - v_meas
        self.integ = max(-1.0, min(1.0, self.integ + err * DT))
        u = 0.35 * err + 0.10 * self.integ
        thr, brk = (min(u, 0.40), 0.0) if u >= 0 else (0.0, min(-u, 1.0))
        return dict(steering=self.steer, throttle=thr, brake=brk)


def set_nominal_frame(car):
    """MPPI frame = the car's slot (identity quaternion), the frame the physical obstacles
    and bumps were built in. Returns the measured spawn offset for the log."""
    car.veh.sensors.poll("state")
    px, py, _ = car.veh.sensors["state"]["pos"]
    yaw = quat_to_yaw(*car.veh.sensors["state"]["rotation"])
    car.x0, car.y0 = car.spawn[0], car.spawn[1]
    car.yaw_off = 0.0
    pr = math.pi / 2                       # -(VEHICLE_FORWARD_OFFSET + 0)
    car.c, car.s = math.cos(pr), math.sin(pr)
    car.steer, car.integ = 0.0, 0.0
    return px - car.x0, py - car.y0, math.degrees(yaw)


def to_world(x0, y0, mx, my):
    """The bridge's nominal transform for a car spawned at (x0, y0), identity quaternion."""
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
        """Load a layout (scenario.json + layer CSVs); also waits out the CUDA start-up."""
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
        """State s = (x, y, yaw, v) and the weights w (rl_task.W_NAMES: step and roughness
        layer, tracking position, yaw, speed; or only the first two) -> ControlPacket
        (t, steer, accel, solve_ms, flag)."""
        x, y, yaw, v = s
        w = [float(c) for c in w]
        self.sock.sendto(struct.pack(E.STATE_W_FMT, t, x, y, yaw, max(0.0, v), 1, len(w),
                                     *w, *[0.0] * (8 - len(w))), self.addr)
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
def load_layout_scenario(bng, name, cars, circles):
    """Cars at their slots (identity quaternion), the layout's obstacle cylinders at every
    oval (circles: one array per car, or one shared); deterministic 20 Hz while loading,
    as the bridge."""
    scn = Scenario("tech_ground", name)
    for c in cars:
        scn.add_vehicle(c.veh, pos=c.spawn, rot_quat=(0.0, 0.0, 0.0, 1.0))
    for c in cars:
        mine = circles[c.k] if isinstance(circles, list) else circles    # per car or shared
        for oi, (ox, oy, r) in enumerate(mine):
            wx, wy = to_world(c.spawn[0], c.spawn[1], ox, oy)
            scn.add_procedural_mesh(ProceduralCylinder(pos=(wx, wy, 1.0), radius=float(r),
                                                       height=2.0, name=f"obs_{c.k}_{oi}"))
    scn.make(bng)
    bng.settings.set_deterministic(20)
    bng.scenario.load(scn)
    bng.scenario.start()
    for c in cars:
        c.veh.control(throttle=0.0, brake=0.0, steering=0.0)
    bng.control.step(10, wait=True)


def terrain_height_np(mx, my, zones):
    """roughness.terrain_height on arrays (same formula: windowed sum of ripples)."""
    z = np.zeros_like(mx)
    for (cx, cy, R, amp, wl) in zones:
        d = np.hypot(mx - cx, my - cy)
        w = np.where(d < R, 0.5 * (1.0 + np.cos(np.pi * np.minimum(d, R) / R)), 0.0)
        z += amp * w * 0.5 * (np.sin(2.0 * np.pi * mx / wl) + np.sin(2.0 * np.pi * my / wl))
    return z


_PATH_GEN = []                     # a ScenarioGenerator on the reference path, made on first use


def ground_height_np(mx, my, zones, features=()):
    """The ground of one oval in its MPPI frame: the bumps of its rough zones, and where an
    elevation feature (a curb or low block, Log/58) stands, its flat top instead; beside a
    feature the bumps fade in (rl_scenarios.fade_from_distance), as the roughness layer the
    MPPI gets. The impassable obstacles are not in it: they are the 2 m cylinders of
    load_layout_scenario."""
    h = terrain_height_np(mx, my, zones)
    if features:
        from rl_scenarios import ScenarioGenerator, fade_from_distance
        if not _PATH_GEN:
            _PATH_GEN.append(ScenarioGenerator(E.PATH))
        top, dist = _PATH_GEN[0].features_at(mx, my, features)
        h = np.where(top > 0.0, top, h * fade_from_distance(dist))
    return h


def build_heightmap_slots(zone_lists, feature_lists=None):
    """One heightmap for all ovals: under oval k the ground of zone_lists[k] and
    feature_lists[k] (ground_height_np). Every cell takes its nearest oval, in that car's
    MPPI frame. None if no oval has a rough zone or a feature (flat ground)."""
    feature_lists = feature_lists or [[] for _ in zone_lists]
    if not any(zone_lists) and not any(feature_lists):
        return None
    w = -TER_HALF + np.arange(TER_N) * TER_RES
    H = np.zeros((TER_N, TER_N))
    slots = SLOTS[:N_CARS]
    centres = np.array([(x0 + 15.0, y0) for x0, y0 in slots])      # oval centres, world
    for k, (x0, y0) in enumerate(slots):
        if not zone_lists[k] and not feature_lists[k]:
            continue
        i0, i1 = [int(np.clip((v + TER_HALF) / TER_RES, 0, TER_N)) for v in (x0 - 25, x0 + 55)]
        j0, j1 = [int(np.clip((v + TER_HALF) / TER_RES, 0, TER_N)) for v in (y0 - 55, y0 + 55)]
        WX, WY = np.meshgrid(w[i0:i1], w[j0:j1], indexing="ij")
        dk = (WX - centres[k, 0]) ** 2 + (WY - centres[k, 1]) ** 2
        dmin = np.min([(WX - cx) ** 2 + (WY - cy) ** 2 for cx, cy in centres], axis=0)
        h = ground_height_np(-(WY - y0), WX - x0, zone_lists[k], feature_lists[k])  # MPPI frame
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


def ground_z(hmap, x, y, r=3.0):
    """Highest ground [m, world z] within r of (x, y): the imported terrain sits at
    H - zmin; without a heightmap the level's own flat ground is at 0."""
    if hmap is None:
        return 0.0
    H, zmin, _ = hmap
    i0, i1 = [int(np.clip((v + TER_HALF) / TER_RES, 0, TER_N)) for v in (x - r, x + r + TER_RES)]
    j0, j1 = [int(np.clip((v + TER_HALF) / TER_RES, 0, TER_N)) for v in (y - r, y + r + TER_RES)]
    return float(H[i0:i1, j0:j1].max() - zmin)


def setup_ground(bng, cars, hmap):
    """Bumps (if any) under every oval, then put every car back on its start, 0.5 m above
    the ground like the original spawn (a higher drop dents the car; paused clock)."""
    bng.settings.set_deterministic(20)
    if hmap is not None:
        H, zmin, zmax = hmap
        import_heightmap(bng, H, zmin, zmax)
        material = TER.get("material")
        if material and material != "Grass":            # as the bridge
            bng.control.queue_lua_command(
                "local t = core_terrain.getTerrain(); "
                "if t then local ms = t:getMaterials(); "
                "for i = 1, #ms do "
                f"if ms[i]:getInternalName() == 'Grass' then t:updateMaterial(i-1, '{material}') end "
                "end end")
        bng.control.step(10, wait=True)
    for c in cars:
        c.veh.teleport(pos=(c.spawn[0], c.spawn[1], ground_z(hmap, *c.spawn[:2]) + 0.5),
                       rot_quat=(0.0, 0.0, 0.0, 1.0), reset=True)
    for c in cars:
        c.veh.control(throttle=0.0, brake=0.0, steering=0.0)
    bng.control.step(40, wait=True)
