"""
eval_beamng.py - does the trained policy drive the track properly, in BeamNG? (Log/42, Log/56)

One car drives the test tracks with the policy (deterministic, no exploration noise), like
the single-car bridge: BeamNG's window is open, the reference path is drawn in blue and the
car's own path in red as it drives. One lap is one round; --repeats rounds per track. The
test tracks are rl_config.json eval.track, by default the folder data/beamng_rl/tracks/test:
40 tracks the training never sees (Log/57, Log/77). Runs whose settings copy has no eval.track
(before Log/57) default to their training track.
After each lap a figure shows the path driven on the track (obstacles, bumps) and, along the
lap, the speed, the two weights the policy picked, the measured vertical acceleration and
the distance to the obstacles. Reward and observation are those of the training: the
settings come from the rl_config.json copy in the model's run folder.

Usage:   python eval_beamng.py --model rl_runs/beamng_ppo/final.zip     (the 40 test tracks)
         python eval_beamng.py --model rl_runs/beamng_ppo/final.zip --track t2003 --repeats 3
Options for experiments (Log/54):
         --cars 8                several cars at once on their own copies of the track, as in
                                 training (the window follows car 0; only it is drawn)
         --fixed 1/1 1/1/0.6/40/5
                                 constant weights on as many cars (needs --cars): the two layer
                                 weights (tracking weights at their centre) or all five
                                 (step/rough/position/yaw/speed, Log/60); the others drive the
                                 policy; the strategies rotate between rounds
         --script <file.json>    weight programs by arc length on as many cars (Log/68), like
                                 --fixed but the weights change along the path:
                                 [{"name": "...", "default": [5 weights] (optional, centres),
                                   "windows": [[s0, s1, [5 weights]], ...]}, ...]
                                 a car at arc length s in [s0, s1) uses that window's weights
         --config <file>         settings other than the run's copy (e.g. a wider action range)
         --headless              no BeamNG window (as in training; ~1.5 Hz more control rate)
Output:  <model dir>/eval_<stamp>/: lap_<track>_r<round>_c<car>.png (the lap figure), trace_*.csv
         (every control loop: position, speed, weights, vertical acceleration, clearance),
         summary.txt, eval_episodes.csv, decisions.csv (every 0.5 s), meta.json,
         rl_config.json (the settings used) and the env's own logs.
Never run it while a training uses BeamNG: it would connect to that BeamNG.
"""
import argparse
import csv
import json
import os
import sys
import time

import numpy as np

import rl_settings
from rl_settings import RL

PPO_TAG = "ppo"
EP_COLS = ("rep", "layout", "track", "car", "strategy", "outcome", "task_return", "return",
           "progress", "time", "rough_meas", "rough_model", "near_pen", "dev_pen", "e_max",
           "smooth_pen", "min_clear", "vib_max", "decisions", "hz", "err")
# + w_<name>_mean for every weight (rl_task.W_NAMES, Log/60; w_obs_mean, w_rough_mean before)
FAIL = ("collision", "off_track", "stuck", "timeout", "error")
N_BOOT = 4000


def parse_fixed(items, centre):
    """"a/b" (the two layer weights; tracking weights at their centre) or all of them
    "a/b/c/d/e" (step, rough, position, yaw, speed; Log/60) -> (tag, weights)."""
    out = []
    for it in items:
        w = [float(x) for x in it.split("/")]
        if len(w) == 2:
            w = w + [float(c) for c in centre[2:]]
        if len(w) != len(centre):
            sys.exit(f"--fixed {it}: give 2 or {len(centre)} numbers separated by /")
        out.append((it, tuple(w)))
    return out


def load_scripts(path, centre):
    """Weight programs by arc length (--script, Log/68) -> [(name, program)]. A program is
    {"default": weights, "windows": [(s0, s1, weights), ...]}; weights are 5 numbers (step,
    rough, position, yaw, speed); "default" falls back to the centres."""
    out = []
    for p in json.load(open(path, encoding="utf-8")):
        default = tuple(float(x) for x in p.get("default", centre))
        windows = [(float(a), float(b), tuple(float(x) for x in w)) for a, b, w in p["windows"]]
        for w in [default] + [w for _, _, w in windows]:
            if len(w) != len(centre):
                sys.exit(f"--script {p['name']}: every weight list needs {len(centre)} numbers")
        out.append((p["name"], {"default": default, "windows": windows}))
    return out


def script_weights(program, s):
    """The program's weights at arc length s: the first window that holds s, else the default."""
    for s0, s1, w in program["windows"]:
        if s0 <= s < s1:
            return w
    return program["default"]


def layer_at(gen, layer, x, y):
    """Value of a cost layer under the car (path frame), as layer_samples indexes it."""
    from rl_scenarios import GRID_RES
    c = min(max(int((x - gen.x_min) / GRID_RES), 0), gen.cols - 1)
    r = min(max(int((y - gen.y_min) / GRID_RES), 0), gen.rows - 1)
    return float(layer[r, c])


def training_settings(args):
    """The model's training settings: switches to the settings file its run saved (or
    --config). Must run before beamng_rl_env is imported. Returns the start action, the
    rate-input flag and the tracks to drive."""
    from rl_scenarios import load_tracks
    own = os.path.join(os.path.dirname(os.path.abspath(args.model)), "rl_config.json")
    if not (args.config or os.path.exists(own)):
        sys.exit(f"no {own}: runs trained before Log/48 kept no settings copy; "
                 "give --config <file>")
    rl_settings.use(args.config or own)
    train = RL["train"]
    # the test tracks (Log/57); copies from before Log/57 have no eval.track: their track
    tracks = args.track or [RL["eval"].get("track") or train["track"]]
    return (list(train["init_action"]), bool(train["obs_hz"]),
            [t for a in tracks for t in load_tracks(a)])


TRACE_COLS = ("t", "x", "y", "yaw", "v", "a_z", "clear", "e_lat", "s", "path_idx", "solve_ms")
# + w_<name> for every weight (Log/60)
BLUE_BNG, RED_BNG = (0.1, 0.4, 1.0, 1.0), (1.0, 0.1, 0.1, 1.0)    # as beamng_bridge.py draws


def draw_line(env, k, pts, rgba):
    """A polyline over car k's oval (points in the MPPI frame), clinging to the ground, as
    beamng_bridge.py draws the path. Returns its id, or None if the debug API refuses."""
    from beamng_cars import SLOTS, to_world
    wx, wy = to_world(SLOTS[k][0], SLOTS[k][1], pts[:, 0], pts[:, 1])
    try:
        return env.bng.debug.add_polyline([(float(a), float(b), 0.3) for a, b in zip(wx, wy)],
                                          rgba_color=rgba, cling=True, offset=0.1)
    except Exception as e:
        print(f"[eval_beamng] drawing in BeamNG skipped: {e}", flush=True)
        return None


def write_trace(path, trace, g_ref, names):
    """The car's control loops of one lap: rec of beamng_rl_env.CarWorker + the weights."""
    rows = [(r[0], r[1], r[2], r[3], r[4], r[5] - g_ref, min(r[6], 99.0), r[7], r[8], r[9],
             r[11], *r[12:12 + len(names)]) for r in trace]
    cols = TRACE_COLS + tuple(f"w_{n}" for n in names)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        w.writerows([[round(float(v), 5) for v in row] for row in rows])
    return np.array(rows, dtype=float).reshape(-1, len(cols))


def spans(s, mask):
    """Intervals of s where mask holds."""
    out, start = [], None
    for i, m in enumerate(mask):
        if m and start is None:
            start = s[i]
        elif not m and start is not None:
            out.append((start, s[i - 1])); start = None
    if start is not None:
        out.append((start, s[-1]))
    return out


def plot_lap(T, trk, gen, layers, path, w_info, head, info, out_png):
    """The lap on the track map (coloured by speed), a short summary, and the lap's signals
    along the path: speed, the two layer weights, the three tracking weights (per their
    centre), vertical acceleration, distance to obstacles. w_info = (names, centre, lo, hi)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle
    from rl_scenarios import GRID_RES
    blue, orange, grey, ink = "#257de0", "#f47230", "#8a8a8a", "#191919"
    t, x, y, v, az, clear, s = T[:, 0], T[:, 1], T[:, 2], T[:, 4], T[:, 5], T[:, 6], T[:, 8]
    names, centre, w_lo, w_hi = w_info
    W = T[:, 11:11 + len(names)]
    rough = np.array([layer_at(gen, layers[1], a, b) for a, b in zip(x, y)])
    zones = spans(s, rough >= 0.05)
    fig = plt.figure(figsize=(16, 9))
    g = fig.add_gridspec(5, 2, width_ratios=[1.3, 1.0], hspace=0.45, wspace=0.12)

    ax = fig.add_subplot(g[0:3, 0])
    ext = (gen.x_min, gen.x_min + gen.cols * GRID_RES, gen.y_min, gen.y_min + gen.rows * GRID_RES)
    ax.imshow(layers[1], origin="lower", extent=ext, cmap="Oranges", alpha=0.6,
              vmin=0.0, vmax=max(1.0, float(layers[1].max())))
    steps = np.ma.masked_where(layers[0] <= 0.0, layers[0])          # curb and block edges
    ax.imshow(steps, origin="lower", extent=ext, cmap="Greys", vmin=0.0, vmax=10.0, alpha=0.8)
    for ox, oy, r in np.array(trk["obstacles"], dtype=float).reshape(-1, 3):
        ax.add_patch(Circle((ox, oy), r, facecolor="#9aa0aa", edgecolor="#3c3f46", lw=1.2, zorder=3))
    ax.plot(path[:, 0], path[:, 1], "--", color=blue, lw=1.0, label="referans yol", zorder=2)
    sc = ax.scatter(x, y, c=v, cmap="viridis", s=8, zorder=4, label="aracın yolu (renk: hız)")
    ax.plot(x[:1], y[:1], "o", color=ink, ms=7, zorder=5, label="başlangıç")
    ax.set_xlim(path[:, 0].min() - 5, path[:, 0].max() + 5)
    ax.set_ylim(path[:, 1].min() - 5, path[:, 1].max() + 5)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend(loc="center", fontsize=9, frameon=False)
    fig.colorbar(sc, ax=ax, orientation="horizontal", shrink=0.5, pad=0.14, label="hız [m/s]")
    ax.set_title("Pist ve aracın gittiği yol (gri: engeller ve basamak kenarları, turuncu: engebe)",
                 loc="left", fontsize=11)

    def gmean(a):
        return float(np.exp(np.log(a).mean())) if len(a) else float("nan")
    smooth, bumpy, near = rough < 0.05, rough >= 0.05, clear < 1.0
    lines = [f"Sonuç: {info['outcome']}    tur süresi {info['time']:.1f} s    "
             f"kontrol hızı {info['hz']:.1f} Hz",
             f"Engele en yakın geçiş: {info['min_clear']:.2f} m (0'ın altı temas)",
             f"Ortalama hız {v.mean():.2f} m/s; engebede {v[bumpy].mean() if bumpy.any() else float('nan'):.2f} m/s",
             "Politikanın ağırlıkları (geometrik ortalama):"]
    lines.append("    " + " " * 22 + " ".join(f"{n:>8}" for n in names))
    for name, m in (("düz zemin", smooth), ("engebe", bumpy), ("engel 1 m'den yakın", near)):
        if m.any():
            lines.append(f"    {name:<22} " + " ".join(f"{gmean(W[m, j]):8.3g}"
                                                         for j in range(len(names))))
    if bumpy.any():
        lines.append(f"Dikey ivme a_z, engebede: RMS {np.sqrt(np.mean(az[bumpy] ** 2)):.2f} m/s², "
                     f"en büyük {np.abs(az[bumpy]).max():.2f} m/s²")
    tx = fig.add_subplot(g[3:5, 0])
    tx.axis("off")
    tx.text(0.0, 1.0, "\n".join(lines), va="top", ha="left", fontsize=11, family="monospace",
            color=ink, transform=tx.transAxes)

    # layer weights (both centred at 1, same range) and tracking weights per their centre
    lay = [(names[j], W[:, j]) for j in range(min(2, len(names)))]
    trk_w = [(names[j], W[:, j] / centre[j]) for j in range(2, len(names))]
    rows = [("hız [m/s]", [("v", v)], None),
            ("katman ağırlıkları", lay, (w_lo[0], centre[0], w_hi[0])),
            ("izleme ağırlığı / merkez", trk_w,
             (w_lo[2] / centre[2], 1.0, w_hi[2] / centre[2]) if trk_w else None),
            ("dikey ivme a_z [m/s²]", [("a_z", az)], None),
            ("engele mesafe [m]", [("clear", np.minimum(clear, 3.0))], None)]
    colours = [blue, orange, "#2a9d8f", "#7b5ea7", "#c44e52"]
    axes = []
    for i, (label, series, rng) in enumerate(rows):
        a = fig.add_subplot(g[i, 1], sharex=axes[0] if axes else None)
        axes.append(a)
        for z0, z1 in zones:
            a.axvspan(z0, z1, color=orange, alpha=0.15, lw=0)
        for j, (nm, yv) in enumerate(series):
            a.plot(s, yv, color=colours[j % len(colours)] if len(series) > 1 else blue, lw=1.4,
                   label=nm)
        if len(series) > 1:
            a.legend(loc="upper right", fontsize=7, frameon=False, ncol=len(series))
        if rng is not None:
            a.set_yscale("log")
            for val, ls in ((rng[0], ":"), (rng[1], "--"), (rng[2], ":")):
                a.axhline(val, color=grey, lw=0.9, ls=ls)
            a.set_ylim(rng[0] / 1.5, rng[2] * 1.5)
        a.set_ylabel(label, fontsize=9)
        a.grid(True, color="#e6e6e6", lw=0.8)
        a.tick_params(labelsize=8)
        if i < len(rows) - 1:
            a.tick_params(labelbottom=False)
    axes[0].axhline(float(np.median(path[:, 3])), color=grey, lw=0.9, ls="--")
    axes[4].axhline(0.25, color=orange, lw=1.0, ls=":")
    axes[4].set_xlabel("yol boyunca s [m]   (turuncu bant: engebe bölgesi)", fontsize=9)
    axes[0].set_title("Tur boyunca (ağırlıklarda kesikli çizgi merkez, noktalılar aralığın uçları)",
                      loc="left", fontsize=10)
    fig.suptitle(head, x=0.01, ha="left", fontsize=13)
    fig.savefig(out_png, dpi=120, bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------- driving
def run(args):
    import psutil
    if any("beamng" in (p.info["name"] or "").lower() for p in psutil.process_iter(["name"])):
        sys.exit("BeamNG is already running (a training?); the evaluation would take it over.")
    start, obs_hz, tracks = training_settings(args)
    rl_settings.override("beamng", "n_cars", args.cars)     # 1 = the single-car test
    from stable_baselines3 import PPO
    import beamng_rl_env as R
    from beamng_cars import append_row

    # VecNormalize scaled only the reward in training (norm_obs=False): raw observations.
    model = PPO.load(args.model, device="cpu")
    names = R.E.W_NAMES
    if model.action_space.shape != (len(names),):
        sys.exit(f"{args.model} sets {model.action_space.shape[0]} weights, this code {len(names)} "
                 f"({', '.join(names)}): models trained before Log/60 (2 weights) need the code "
                 f"of commit bb87b0e")
    fixed = parse_fixed(args.fixed, R.BASE_W)
    scripts = load_scripts(args.script, R.BASE_W) if args.script else []
    lo, hi = R.to_weights(-np.ones(len(names))), R.to_weights(np.ones(len(names)))
    checks = [(tag, w) for tag, w in fixed] + [
        (name, w) for name, p in scripts for w in [p["default"]] + [w for _, _, w in p["windows"]]]
    for tag, w in checks:
        if max(abs(x) for x in R.to_action(w)) > 1.0 + 1e-9:
            sys.exit(f"{tag} lies outside the action range ("
                     + ", ".join(f"{n} {lo[j]:g}..{hi[j]:g}" for j, n in enumerate(names)) + ")")
    if len(fixed) + len(scripts) >= R.N_CARS:
        sys.exit(f"--fixed and --script take {len(fixed) + len(scripts)} of the {R.N_CARS} cars: "
                 f"none left for the policy (more cars: --cars 8)")
    strategies = [(PPO_TAG, None)] * (R.N_CARS - len(fixed) - len(scripts)) + fixed + scripts
    plan = [(rep, trk) for rep in range(args.repeats) for trk in tracks]
    out_dir = os.path.join(os.path.dirname(os.path.abspath(args.model)),
                           f"eval_{time.strftime('%Y%m%d_%H%M%S')}")
    os.makedirs(out_dir)
    json.dump(dict(vars(args), tracks=[t["file"] for t in tracks],
                   strategies=[t for t, _ in strategies], start_action=start, obs_hz=obs_hz,
                   settings=rl_settings.PATH),
              open(os.path.join(out_dir, "meta.json"), "w"), indent=2)
    rl_settings.save_copy(out_dir, eval={k: v for k, v in vars(args).items() if k in RL["eval"]})
    ep_csv, dec_csv = (os.path.join(out_dir, f) for f in ("eval_episodes.csv", "decisions.csv"))
    print(f"[eval_beamng] {len(plan)} rounds ({', '.join(t['name'] for t in tracks)} x "
          f"{args.repeats}) x {R.N_CARS} car{'s' if R.N_CARS > 1 else ''}, start action {start}, "
          f"rate input {'on' if obs_hz else 'off'}, strategies {[t for t, _ in strategies]}, "
          f"{'no window' if args.headless else 'window on car 0'}, "
          f"settings {rl_settings.PATH} -> {out_dir}", flush=True)

    env = R.BeamNGVecEnv(out_dir, tracks[0], round_s=float("inf"), start_action=start,
                         obs_hz=obs_hz, headless=args.headless)
    env.restart_cars = False                           # one episode per car and round
    for w in env.workers:
        w.trace = []                                   # every control loop, for the figure
    w_info = (names, R.BASE_W, lo, hi)
    w_cols = [f"w_{n}_mean" for n in names]
    lines = []                                         # BeamNG polylines of this round
    t_start = time.time()
    try:
        for i, (rep, trk) in enumerate(plan):
            strat = [strategies[(k + i) % R.N_CARS] for k in range(R.N_CARS)]
            env._new_round([trk] * R.N_CARS)           # the same track on every oval
            drawn = 0
            if not args.headless:                      # the window's camera follows car 0
                env.bng.vehicles.switch(env.cars[0].veh)
                for lid in lines:
                    try:
                        env.bng.debug.remove_polyline(lid)
                    except Exception:
                        pass
                lines = [draw_line(env, 0, R.PATH[:, :2], BLUE_BNG)]
            obs = np.stack([env._obs(k) for k in range(R.N_CARS)])
            is_ppo = np.array([w is None for _, w in strat])
            is_script = np.array([isinstance(w, dict) for _, w in strat])
            fixed_a = np.array([R.to_action(w) if w and not isinstance(w, dict)
                                else np.zeros(len(names)) for _, w in strat])
            done_rows = [None] * R.N_CARS
            while not env.hold.all():
                act = fixed_a.copy()
                for k in np.flatnonzero(is_script):       # weight programs: by the car's s
                    act[k] = R.to_action(script_weights(strat[k][1], env.workers[k].last[8]))
                if is_ppo.any():
                    act[is_ppo] = model.predict(obs[is_ppo], deterministic=True)[0]
                active = np.flatnonzero(~env.hold)
                obs, rew, dones, infos = env.step(act)
                tr = env.workers[0].trace                 # car 0's path so far, drawn in red
                if not args.headless and len(tr) - drawn >= 3:
                    seg = np.array([(r[1], r[2]) for r in tr[max(drawn - 1, 0):]])
                    lines.append(draw_line(env, 0, seg, RED_BNG))
                    drawn = len(tr)
                for k in active:                       # what this car did in the last 0.5 s
                    w = env.workers[k]
                    t, mx, my, _, v, _, clear, _, prog, _, _, _ = w.last
                    append_row(dec_csv, dict(
                        rep=rep, layout=i, track=trk["name"], car=k, strategy=strat[k][0],
                        t=round(t, 3), s=round(prog, 2), v=round(v, 3),
                        **{f"w_{n}": round(float(w.weights[j]), 4) for j, n in enumerate(names)},
                        vib=round(float(env.vib[k]), 4),
                        rough_here=round(layer_at(env.gen, w.layers[1], mx, my), 4),
                        step_here=round(layer_at(env.gen, w.layers[0], mx, my), 4),
                        clear=round(min(clear, 99.0), 3), reward=round(float(rew[k]), 4)))
                for k in np.flatnonzero(dones):
                    info = infos[k]
                    row = dict(rep=rep, layout=i, track=trk["name"], car=k, strategy=strat[k][0],
                               task_return=round(info["return"] + info["smooth_pen"], 3))
                    row.update({c: info[c] for c in (*EP_COLS, *w_cols) if c not in row})
                    append_row(ep_csv, row)
                    done_rows[k] = row
            for k in range(R.N_CARS):                  # the lap's trace and figure
                w = env.workers[k]
                T = write_trace(os.path.join(out_dir, f"trace_{trk['name']}_r{rep}_c{k}.csv"),
                                w.trace, w.g_ref, names)
                if (k == 0 or R.N_CARS == 1) and len(T) > 10 and done_rows[k]:
                    d = done_rows[k]
                    head = f"{trk['name']}, tur {rep + 1}, araç {k} ({strat[k][0]})"
                    info = dict(outcome=d["outcome"], time=float(d["time"]),
                                min_clear=float(d["min_clear"]), hz=float(d["hz"]))
                    png = os.path.join(out_dir, f"lap_{trk['name']}_r{rep}_c{k}.png")
                    plot_lap(T, trk, env.gen, w.layers, R.PATH, w_info, head, info, png)
                    print(f"  lap figure -> {png}", flush=True)
            el = (time.time() - t_start) / 60
            print(f"[{i + 1:3d}/{len(plan)} {trk['name']} rep {rep} | {el:5.1f} min] " + "  ".join(
                f"{r['strategy']} {r['task_return']:.1f}"
                + ("" if r["outcome"] == "finished" else f" ({r['outcome']})")
                for r in sorted(done_rows, key=lambda r: [t for t, _ in strategies].index(r["strategy"]))),
                flush=True)
    finally:
        env.close()
    summarize(out_dir)


# ---------------------------------------------------------------- tables
def boot_ci(fn, n, rng):
    vals = [fn(rng.integers(0, n, n)) for _ in range(N_BOOT)]
    return np.percentile(vals, [2.5, 97.5])


def summarize(out_dir):
    meta = json.load(open(os.path.join(out_dir, "meta.json")))
    rows = list(csv.DictReader(open(os.path.join(out_dir, "eval_episodes.csv"))))
    wcols = [c for c in rows[0] if c.startswith("w_") and c.endswith("_mean")] if rows else []
    for r in rows:
        for c in ("task_return", "progress", "time", "rough_meas", "near_pen", "min_clear", *wcols):
            r[c] = float(r[c])
        r["track"] = r.get("track") or r.get("seed")   # before Log/52: the layout's seed
    tags = list(dict.fromkeys(meta["strategies"]))
    layouts = sorted({r["track"] for r in rows})
    reps = sorted({r["rep"] for r in rows})
    # Paired blocks: the layouts (their rounds averaged) when there are several; with one
    # track, its rounds (in a round every strategy drove the track at the same time).
    by_round = len(layouts) == 1 and len(reps) > 1
    unit = "round" if by_round else "layout"
    lines = [f"{out_dir}\n"
             + (f"track {layouts[0]} x {len(reps)} rounds" if by_round else f"{len(layouts)} layouts")
             + f", {len(rows)} episodes"
             + (f", comfort x{meta['comfort']:g}" if meta.get("comfort") is not None else "")
             + f", model {meta['model']}\n",
             f"{'strategy':>9} {'n':>3} {'finish':>6} {'fail':>4} {'return':>7} {'time':>6} "
             f"{'rough':>6} {'near':>5} {'minclr':>6} "
             + " ".join(f"{c[2:-5]:>8}" for c in wcols)]
    for tag in tags:
        rs = [r for r in rows if r["strategy"] == tag]
        fin = [r for r in rs if r["outcome"] == "finished"]
        lines.append(
            f"{tag:>9} {len(rs):3d} {len(fin):6d} {sum(r['outcome'] in FAIL for r in rs):4d} "
            f"{np.mean([r['task_return'] for r in rs]):7.2f} "
            f"{np.mean([r['time'] for r in fin]) if fin else float('nan'):6.1f} "
            f"{np.mean([r['rough_meas'] for r in rs]):6.2f} {np.mean([r['near_pen'] for r in rs]):5.2f} "
            f"{np.median([r['min_clear'] for r in rs]):6.3f} "
            + " ".join(f"{np.exp(np.mean(np.log([r[c] for r in rs]))):8.3g}" for c in wcols))
    pol = [r for r in rows if r["strategy"] == PPO_TAG]
    if pol:                     # the question: does the car drive the track properly?
        fin = [r for r in pol if r["outcome"] == "finished"]
        bad = [f"{sum(r['outcome'] == k for r in pol)} {k}" for k in FAIL
               if any(r["outcome"] == k for r in pol)]
        clr = [r["min_clear"] for r in pol]
        hz = [float(r["hz"]) for r in pol if r.get("hz")]
        lines += ["", f"policy: {len(fin)} of {len(pol)} laps finished"
                  + (f" ({', '.join(bad)})" if bad else ", no collision, stuck or off-track"),
                  f"  closest approach of the body to an obstacle per lap: lowest {min(clr):.3f} m, "
                  f"median {np.median(clr):.3f} m (below 0 = contact)"]
        if fin:
            ts = [r["time"] for r in fin]
            lines.append(f"  lap time: median {np.median(ts):.1f} s ({min(ts):.1f} .. {max(ts):.1f})")
        if hz:
            lines.append(f"  control rate: {np.mean(hz):.1f} Hz (lowest lap {min(hz):.1f})")
    fails = [f"{r['strategy']} {'seed ' if str(r['track']).isdigit() else ''}{r['track']}"
             + (f" round {r['rep']}" if len(reps) > 1 else "")
             + f": {r['outcome']} at s = {r['progress']:.1f} m"
             for r in rows if r["outcome"] != "finished"]
    if fails:
        lines += ["", "not finished:"] + [f"  {f}" for f in fails]

    # Only with constants (--fixed): paired by block, every strategy's mean task return per
    # block (the policy cars, and a layout's rounds, averaged); the 95% interval resamples blocks.
    block = (lambda r: r["rep"]) if by_round else (lambda r: r["track"])
    blocks = reps if by_round else layouts
    M = np.array([[np.mean([r["task_return"] for r in rows
                            if block(r) == b and r["strategy"] == t] or [np.nan])
                   for t in tags] for b in blocks])
    if PPO_TAG in tags and len(tags) > 1 and len(blocks) > 1:
        rng = np.random.default_rng(0)
        p = tags.index(PPO_TAG)
        consts = [j for j in range(len(tags)) if j != p]
        lines += ["", f"policy minus constant, per {unit} (95% bootstrap over {unit}s):"]
        for j in consts:
            d = M[:, p] - M[:, j]
            lo, hi = boot_ci(lambda ix: np.nanmean(d[ix]), len(d), rng)
            lines.append(f"  ppo - {tags[j]:>7}: {np.nanmean(d):+6.2f} ({lo:+.2f} .. {hi:+.2f})")
        best = consts[int(np.nanargmax(np.nanmean(M[:, consts], 0)))]

        def vs_best(ix):          # the best constant is picked again in every resample
            sub = M[ix]
            j = consts[int(np.nanargmax(np.nanmean(sub[:, consts], 0)))]
            return np.nanmean(sub[:, p] - sub[:, j])
        lo, hi = boot_ci(vs_best, len(blocks), rng)
        lines.append(f"  ppo - best constant in hindsight ({tags[best]}): "
                     f"{np.nanmean(M[:, p] - M[:, best]):+.2f} ({lo:+.2f} .. {hi:+.2f})")
        pairs = {}
        for r in rows:
            if r["strategy"] == PPO_TAG:
                pairs.setdefault((r["track"], r["rep"]), []).append(r["task_return"])
        gaps = [abs(v[0] - v[1]) for v in pairs.values() if len(v) == 2]
        if gaps:
            lines.append(f"  noise: the two policy cars in the same round (same track, same time) differ by "
                         f"{np.mean(gaps):.2f} on average (median {np.median(gaps):.2f})")

    dec_path = os.path.join(out_dir, "decisions.csv")
    if os.path.exists(dec_path):
        dec = [d for d in csv.DictReader(open(dec_path)) if d["strategy"] == PPO_TAG]
        if dec:
            lines += ["", "policy weights by situation (geometric mean over 0.5 s decisions):"]
            groups = [("smooth ground (roughness layer < 0.05)", lambda d: float(d["rough_here"]) < 0.05),
                      ("rough ground (roughness layer >= 0.05)", lambda d: float(d["rough_here"]) >= 0.05),
                      ("obstacle within 1 m (clearance < 1)", lambda d: float(d["clear"]) < 1.0),
                      ("strong vibration (RMS >= 1 m/s^2)", lambda d: float(d["vib"]) >= 1.0)]
            dcols = [c for c in dec[0] if c.startswith("w_")]
            lines.append(f"  {'':<40} {'':>7}  " + " ".join(f"{c[2:]:>8}" for c in dcols))
            for name, f in groups:
                g = [d for d in dec if f(d)]
                if g:
                    lines.append(f"  {name:<40} n {len(g):5d}  " + " ".join(
                        f"{np.exp(np.mean(np.log([float(d[c]) for d in g]))):8.3g}" for c in dcols))
    text = "\n".join(lines)
    print(text)
    with open(os.path.join(out_dir, "summary.txt"), "w", encoding="utf-8") as f:
        f.write(text + "\n")


def main():
    ap = argparse.ArgumentParser(description="Does the policy drive its track properly? "
                                             "Defaults: rl_config.json (eval section).")
    ap.add_argument("--model", required=True, help="PPO .zip (final.zip or a checkpoint)")
    ap.add_argument("--track", nargs="+", help="track file(s) or folder(s) "
                                               "(rl_scenarios.load_tracks); default: "
                                               "rl_config.json eval.track, the test tracks")
    ap.add_argument("--repeats", type=int, default=RL["eval"]["repeats"],
                    help="rounds per track (a round = one lap of every car)")
    ex = ap.add_argument_group("for experiments")
    ex.add_argument("--cars", type=int, default=1,
                    help="cars driving at once, each on its own copy of the track (8 as in training)")
    ex.add_argument("--fixed", nargs="+", default=[], metavar="STEP/ROUGH[/POS/YAW/SPEED]",
                    help="constant weights on as many cars, for a comparison: the two layer "
                         "weights, or all five (step/rough/position/yaw/speed)")
    ex.add_argument("--script", help="JSON file of weight programs by arc length (Log/68), "
                    "each on one car like --fixed (needs --cars)")
    ex.add_argument("--config", help="settings file instead of the run's rl_config.json copy")
    ex.add_argument("--headless", action="store_true",
                    help="no BeamNG window (as in training; ~1.5 Hz more control rate)")
    args = ap.parse_args()
    if not os.path.isfile(args.model):                 # e.g. a typo in the run's name
        import difflib
        import glob
        runs = os.path.join(os.path.dirname(os.path.abspath(__file__)), "rl_runs")
        models = [os.path.relpath(m).replace("\\", "/")
                  for m in glob.glob(os.path.join(runs, "*", "*.zip"))]
        near = difflib.get_close_matches(args.model.replace("\\", "/"), models, n=3, cutoff=0.6)
        sys.exit(f"no model file {args.model}"
                 + (f"; did you mean: {', '.join(near)}" if near else ""))
    run(args)


if __name__ == "__main__":
    main()
