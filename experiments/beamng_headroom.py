"""
beamng_headroom.py - the headroom check in BeamNG, in real time (Log/41).

Question: does adapting the obstacle / roughness layer weights to the layout pay off in
BeamNG? In the kinematic env the best constant per layout beat the single best constant
by only +0.25 points (Log/24), so weight-scheduling RL had nothing to learn there.

How:
  * 8 etk800s drive the SAME layout at the same time in one BeamNG, each on its own copy
    of the oval on tech_ground (SLOTS below, >= 20 m apart, Log/41 figure).
  * Each car has its own MppiCpp (server mode) and a different CONSTANT weight pair, and
    runs the bridge's realtime loop in its own thread: read state, solve, send control.
  * The layout is copied physically onto every oval: obstacle cylinders, and one
    heightmap whose bumps come from the same zones as the MPPI's roughness layer.
  * Every layout is driven twice (realtime runs do not repeat exactly). The weight-to-car
    assignment rotates between runs, so no weight is tied to one spot.
  * Score: the RL task's reward (rl_task.py), per control loop with the loop's real
    duration; roughness from BeamNG's vertical acceleration (GForces gz2) and, for
    comparison, from the env's model a_z = kappa * v^2 along the driven path.
  * Episode ends as in the env: finished, collision (9-point box vs circles), off track
    (> 3 m), stuck (< 0.5 m in 3 s), timeout (150 s).

Usage:   python experiments/beamng_headroom.py [--seeds 1000:1015] [--repeats 2] [--test]
Output:  runs/headroom/<stamp>/episodes.csv (one row per car and run), runs.csv,
         trace_<seed>_<rep>.npz (every control loop of every car), layouts/, mppi logs.
In experiments/ since Log/56; its cars, MPPIs and ground are beamng_cars.py's.
"""
import argparse
import os
import sys
import threading
import time
from collections import deque

import numpy as np
from beamngpy import BeamNGpy
from beamngpy.sensors import Damage, GForces, Timer

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # the project
import rl_settings  # noqa: E402
import rl_task as E  # noqa: E402  reward constants and episode rules
from beamng_cars import (BNG_HOME, BNG_USER, FPS, N_CARS, PROJ, SLOTS, WATCH, Car, Mppi,  # noqa: E402
                         append_row, build_heightmap_slots, load_layout_scenario,
                         read_fps_settings, restore_fps_settings, set_nominal_frame,
                         set_realtime, setup_ground)
from rl_scenarios import PROFILES, ScenarioGenerator, kappa_at  # noqa: E402
from rl_task import (EP_TIMEOUT_S, N_PATH, NORMALS, PATH, S_PATH, STUCK_AFTER_S,  # noqa: E402
                     STUCK_S, clearance)

# This check's 8 constant weight pairs [w_obs, w_rough]: a cross around the kinematic best
# constant 100 / 1 (Log/23), each axis varied alone. In rl_config.json from Log/48 to Log/52.
WEIGHTS = [(100.0, 1.0), (10.0, 1.0), (30.0, 1.0), (300.0, 1.0),
           (100.0, 0.1), (100.0, 0.3), (100.0, 3.0), (100.0, 10.0)]
# Layout generator profiles (rl_scenarios.PROFILES; --profile below):
#   default : the generator's own (Log/22): 2-6 obstacles, 0-3 rough zones, A 0.05-0.40 m,
#             wavelength 6-14 m. In BeamNG one constant was best everywhere (Log/41).
#   genis   : wider terrain ("a place we know nothing about"): always 1-3 rough zones,
#             bumps up to 0.5 m high and down to 5 m long (slopes up to ~17 deg), so the
#             right roughness weight can differ from place to place.
DT_NOM = E.DT


# ---------------------------------------------------------------- the physical layout
def build_heightmap(zones):
    """One heightmap for all ovals, the same zones under every oval."""
    return build_heightmap_slots([zones] * N_CARS)


def poll_damage(cars):
    out = []
    for c in cars:
        try:
            c.veh.sensors.poll("damage")
            out.append(float(c.veh.sensors["damage"]["damage"] or 0.0))
        except Exception:
            out.append(float("nan"))
    return out


# ---------------------------------------------------------------- one car's episode
def drive_car(car, mppi, w, circles, run_id, stop, out):
    """The bridge's realtime loop + the env's end-of-episode rules, until one fires."""
    idx, prog, i = 0, 0.0, 0
    hist = deque()                               # (t, cumulative progress), last 3 s
    rec = []
    outcome = None
    t0 = time.perf_counter()
    out["t0"] = t0
    try:
        while not stop.is_set():
            car.veh.sensors.poll("state", "gforces")
            t = time.perf_counter() - t0
            s = car.mppi_state()
            g = car.veh.sensors["gforces"]
            r = mppi.solve(run_id * 1e5 + i, s, w)
            car.veh.control(**car.command(r[1], r[2], s[3]))
            mx, my, myaw, v = s
            seg = PATH[idx:min(N_PATH, idx + E.SEARCH_FWD), :2]
            new = idx + int(np.argmin((seg[:, 0] - mx) ** 2 + (seg[:, 1] - my) ** 2))
            prog += S_PATH[new] - S_PATH[idx]
            idx = new
            p = PATH[idx]
            e_lat = abs((mx - p[0]) * NORMALS[idx, 0] + (my - p[1]) * NORMALS[idx, 1])
            clear = clearance(mx, my, myaw, circles)
            rec.append((t, mx, my, myaw, v, g["gz"], g["gz2"], r[3], idx, clear, e_lat, prog))
            hist.append((t, prog))
            while t - hist[0][0] > STUCK_S:
                hist.popleft()
            if clear < 0.0:
                outcome = "collision"
            elif e_lat > E.OFF_TRACK:
                outcome = "off_track"
            elif (t > STUCK_AFTER_S and t - hist[0][0] > STUCK_S - 0.1
                  and prog - hist[0][1] < E.STUCK_PROGRESS):
                outcome = "stuck"
            elif idx >= N_PATH - 4:
                outcome = "finished"
            elif t > EP_TIMEOUT_S:
                outcome = "timeout"
            if outcome:
                break
            i += 1
    except Exception as e:
        out["err"] = f"{type(e).__name__}: {e}"
    finally:
        try:                                     # park: brake, then the parking brake holds
            car.veh.control(throttle=0.0, brake=1.0, steering=0.0, parkingbrake=1.0)
        except Exception:
            pass
    out["outcome"] = outcome or "stopped"
    out["rec"] = np.array(rec, dtype=float).reshape(-1, 12)


def run_all(cars, mppis, weights, circles, run_id):
    stop = threading.Event()
    outs = [dict(err=None) for _ in cars]
    ths = [threading.Thread(target=drive_car, args=(c, m, w, circles, run_id, stop, o),
                            daemon=True) for c, m, w, o in zip(cars, mppis, weights, outs)]
    samples = []                   # (wall, sim time): maps every loop's wall time to sim time

    def sample():
        try:
            w0 = time.perf_counter()
            cars[0].veh.sensors.poll("timer")
            samples.append(((w0 + time.perf_counter()) / 2.0,
                            float(cars[0].veh.sensors["timer"]["time"])))
        except Exception:
            pass

    sample()
    t0 = time.perf_counter()
    for th in ths:
        th.start()
    while any(th.is_alive() for th in ths):
        time.sleep(2.0)
        WATCH.beat()
        sample()
        if time.perf_counter() - t0 > EP_TIMEOUT_S + 30.0:
            stop.set()
    for th in ths:
        th.join(timeout=15)
    sample()
    return outs, np.array(samples)


def to_sim_time(out, samples):
    """The car's loop times (wall, from its own start) -> sim seconds since its start.
    The sim keeps real time (ratio ~0.997) unless the PC slows down; then the episode's
    time and per-second penalties must still be counted in simulated seconds."""
    rec = out["rec"].copy()
    if len(rec) and len(samples) >= 2:
        sim = np.interp(rec[:, 0] + out["t0"], samples[:, 0], samples[:, 1])
        rec[:, 0] = sim - np.interp(out["t0"], samples[:, 0], samples[:, 1])
    return rec


# ---------------------------------------------------------------- scoring (env reward)
def score(rec, outcome, zones):
    """The RL task's return (rl_task.py) for one episode, with the loop's real duration per step.
    'meas': roughness from BeamNG's vertical acceleration (gz2 minus the episode median,
    i.e. without gravity); 'model': the env's a_z = kappa * v^2 along the driven path."""
    if len(rec) < 2:
        return None
    t, mx, my, v = rec[:, 0], rec[:, 1], rec[:, 2], rec[:, 4]
    gz2, clear, e_lat, prog = rec[:, 6], rec[:, 9], rec[:, 10], rec[:, 11]
    dt = np.diff(t, prepend=t[0] - DT_NOM)
    dprog = np.diff(prog, prepend=0.0)
    az_meas = gz2 - np.median(gz2)
    az_model = np.array([kappa_at(x, y, zones) for x, y in zip(mx, my)]) * v * v
    near = E.C_NEAR * np.maximum(0.0, E.NEAR_MARGIN - clear) * dt / DT_NOM
    dev = E.C_DEV * np.maximum(0.0, e_lat - E.DEV_FREE) ** 2 * dt
    # Log/41 weighed both with the kinematic RL's 10; the RL training weighs the measured
    # acceleration with 100 since Log/42 (rl_task.C_ROUGH; then written as 10 x comfort 10).
    rough_meas = E.C_ROUGH_MODEL * az_meas ** 2 * dt
    rough_model = E.C_ROUGH_MODEL * az_model ** 2 * dt
    base = dprog - E.C_TIME * dt - near - dev
    term = (E.R_FINISH if outcome == "finished"
            else -E.R_FAIL if outcome in ("collision", "off_track", "stuck") else 0.0)
    return dict(return_meas=float(np.sum(base - rough_meas) + term),
                return_model=float(np.sum(base - rough_model) + term),
                progress=float(prog[-1]), time=float(t[-1]),
                rough_meas=float(rough_meas.sum()), rough_model=float(rough_model.sum()),
                near_pen=float(near.sum()), dev_pen=float(dev.sum()),
                min_clear=float(clear.min()), max_az_meas=float(np.abs(az_meas).max()),
                max_az_model=float(az_model.max()), g_median=float(np.median(gz2)),
                mean_v=float(v.mean()), loops=len(rec),
                hz=float((len(rec) - 1) / max(1e-6, t[-1] - t[0])))


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="1000:1015", help="layout seeds a:b (the kinematic RL's validation set, Log/24)")
    ap.add_argument("--repeats", type=int, default=2)
    ap.add_argument("--test", action="store_true", help="one layout, one run")
    ap.add_argument("--profile", default="default", choices=sorted(PROFILES),
                    help="scenario generator settings (PROFILES)")
    args = ap.parse_args()
    a, b = (int(x) for x in args.seeds.split(":"))
    seeds = list(range(a, b))
    repeats = args.repeats
    if args.test:
        seeds, repeats = seeds[:1], 1

    stamp = time.strftime("%Y%m%d_%H%M%S")
    tag = ("" if args.profile == "default" else "_" + args.profile) + ("_test" if args.test else "")
    out_dir = os.path.join(PROJ, "runs", "headroom", stamp + tag)
    os.makedirs(os.path.join(out_dir, "layouts"), exist_ok=True)
    rl_settings.save_copy(out_dir)
    print(f"[headroom] {len(seeds)} layouts x {repeats} runs x {N_CARS} cars, profile "
          f"{args.profile} -> {out_dir}", flush=True)
    gen = ScenarioGenerator(PATH, **PROFILES[args.profile])
    if os.name == "nt":
        # Keep the PC awake while this process runs (ES_CONTINUOUS | SYSTEM | DISPLAY): in
        # the first full run Windows went into modern standby twice and BeamNG dropped to
        # 0.63x real time (Log/41). Not a setting; it ends with the process.
        import ctypes
        ctypes.windll.kernel32.SetThreadExecutionState(0x80000000 | 0x00000001 | 0x00000002)
    WATCH.start()
    WATCH.beat("launch")
    fps_snap = read_fps_settings()
    mppis = [Mppi(k, out_dir) for k in range(N_CARS)]
    bng = BeamNGpy("localhost", 25252, home=BNG_HOME, user=BNG_USER, headless=True)
    bng.open()
    WATCH.bng = bng
    # Visual only (Engine.Render.ParticleMgr, not saved): dust from 8 cars on the dirt
    # ground made every frame slower, and requests are answered once per frame.
    bng.settings.set_particles_enabled(False)
    ep_csv, run_csv = os.path.join(out_dir, "episodes.csv"), os.path.join(out_dir, "runs.csv")
    try:
        for li, seed in enumerate(seeds):
            WATCH.beat(f"layout {seed}")
            rng = np.random.default_rng(seed)            # as rl_scenarios.seed_layout
            scn = gen.sample(rng)
            scn["mppi_seed"] = int(rng.integers(0, 2 ** 31 - 1))
            lay_dir = gen.write(scn, os.path.join(out_dir, "layouts", f"seed_{seed}"))
            zones = [tuple(z) for z in scn["roughness"]]
            circles = np.array(scn["obstacles"], dtype=float).reshape(-1, 3)
            t_load = time.perf_counter()
            cars = [Car(k, *SLOTS[k]) for k in range(N_CARS)]
            for c in cars:
                c.veh.sensors.attach("gforces", GForces())
                c.veh.sensors.attach("damage", Damage())
            load_layout_scenario(bng, f"headroom_{seed}", cars, circles)
            cars[0].veh.sensors.attach("timer", Timer())
            t_load = time.perf_counter() - t_load
            t_hm = time.perf_counter()
            hmap = build_heightmap(zones)
            t_hm = time.perf_counter() - t_hm
            print(f"\n=== layout {seed}: {len(circles)} obstacles, {len(zones)} rough zones; "
                  f"scenario {t_load:.1f} s, heightmap built in {t_hm:.1f} s", flush=True)
            for rep in range(repeats):
                WATCH.beat(f"layout {seed} run {rep}")
                t_setup = time.perf_counter()
                if rep > 0:
                    bng.scenario.restart()
                setup_ground(bng, cars, hmap)
                offsets = [set_nominal_frame(c) for c in cars]
                dmg0 = poll_damage(cars)                  # contact = increase during the run
                shift = (3 * li + 4 * rep) % N_CARS
                widx = [(k + shift) % N_CARS for k in range(N_CARS)]
                for m in mppis:
                    m.load(lay_dir)
                t_setup = time.perf_counter() - t_setup
                set_realtime(bng, FPS)
                t_run = time.perf_counter()
                outs, samples = run_all(cars, mppis, [WEIGHTS[w] for w in widx], circles,
                                        run_id=100 * li + rep + 1)
                t_run = time.perf_counter() - t_run
                bng.control.pause()
                rtf = ((samples[-1][1] - samples[0][1]) / (samples[-1][0] - samples[0][0])
                       if len(samples) > 1 else float("nan"))
                damage = [d1 - d0 for d1, d0 in zip(poll_damage(cars), dmg0)]
                np.savez_compressed(os.path.join(out_dir, f"trace_{seed}_{rep}.npz"),
                                    **{f"car{k}": o["rec"] for k, o in enumerate(outs)},
                                    widx=np.array(widx), samples=samples,
                                    t0=np.array([o.get("t0", np.nan) for o in outs]))
                append_row(run_csv, dict(seed=seed, rep=rep, n_obs=len(circles),
                                           n_zones=len(zones), setup_s=round(t_setup, 1),
                                           run_s=round(t_run, 1), rtf=round(rtf, 4),
                                           heightmap=int(hmap is not None)))
                print(f"  run {rep}: setup {t_setup:.1f} s, drive {t_run:.1f} s, "
                      f"sim/wall {rtf:.3f}" + ("   <-- the sim fell behind real time"
                                               if rtf < 0.98 else ""), flush=True)
                for k, (c, o) in enumerate(zip(cars, outs)):
                    sc = score(to_sim_time(o, samples), o["outcome"], zones) or {}
                    dx, dy, yaw = offsets[k]
                    row = dict(seed=seed, rep=rep, car=k, w_idx=widx[k],
                               w_obs=WEIGHTS[widx[k]][0], w_rough=WEIGHTS[widx[k]][1],
                               outcome=o["outcome"], **{q: (round(v, 4) if isinstance(v, float)
                                                           else v) for q, v in sc.items()},
                               damage=damage[k], spawn_dx=round(dx, 3), spawn_dy=round(dy, 3),
                               spawn_yaw_deg=round(yaw, 2), err=o["err"] or "")
                    append_row(ep_csv, row)
                    print(f"  car{k} w=({row['w_obs']:g},{row['w_rough']:g}) {o['outcome']:9s} "
                          f"R_meas {sc.get('return_meas', float('nan')):7.2f} "
                          f"R_model {sc.get('return_model', float('nan')):7.2f} "
                          f"t {sc.get('time', float('nan')):5.1f} s  "
                          f"{sc.get('hz', float('nan')):4.1f} Hz  clear "
                          f"{sc.get('min_clear', float('nan')):5.2f}  dmg {damage[k]:.0f}"
                          + (f"  ERR {o['err']}" if o["err"] else ""), flush=True)
                bng.settings.set_deterministic(20)
    finally:
        WATCH.beat("close")
        for m in mppis:
            m.close()
        try:
            bng.settings.set_deterministic(20)
            bng.settings.set_steps_per_second(50)
        except Exception:
            pass
        try:
            bng.close()
        except Exception:
            pass
        restore_fps_settings(fps_snap)
        print(f"[headroom] done -> {out_dir}", flush=True)


if __name__ == "__main__":
    main()
