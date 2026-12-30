"""
eval_beamng.py - does the trained policy drive the track properly, in BeamNG? (Log/42, Log/56)

One car drives the test tracks with the policy (deterministic, no exploration noise), like
the single-car bridge: BeamNG's window is open, the reference path is drawn in blue and the
car's own path in red as it drives. One lap is one round; --repeats rounds per track. The
test tracks are rl_config.json eval.track, by default the folder data/beamng_rl/tracks/test:
40 tracks the training never sees (Log/57, Log/77). --track also takes routes on a level of
BeamNG, which is driven as it is (beamng_level.py, Log/82); there the obstacles the car knows
get a ring in the window.
After each lap a figure shows the path driven on the track (elevation map, obstacles) and,
along the lap, the speed, the six weights the policy picked, the measured vertical
acceleration, the slope the car stood on and the distance to the obstacles. Reward and observation are those of the
training: the settings come from the rl_config.json copy in the model's run folder. Models
trained before Log/92 (five weights, no slope) need the code of commit 46cc1be, those from
before Log/79 (weights of the step and roughness layers) that of 5452bb7.

Usage:   python eval_beamng.py --model rl_runs/beamng_ppo/final.zip     (the 40 test tracks)
         python eval_beamng.py --model rl_runs/beamng_ppo/final.zip --track t2003 --repeats 3
         python eval_beamng.py --model rl_runs/beamng_ppo/final.zip --fixed 200/100/300
                --track data/beamng_rl/tracks/jv_test10
         --fixed 200/100/300 200/100/300/0.6/40/12.5
                                 for comparison, constant weights: obstacle, vibration and
                                 slope (tracking weights at their centre) or all six
                                 (obstacle/vibration/slope/position/yaw/speed). The car drives
                                 every track with the policy and then with each of them
Options for experiments (Log/54):
         --cars 8                several cars at once on their own copies of the track, as in
                                 training (the window follows car 0; only it is drawn). Every
                                 --fixed or --script takes one of them, the others drive the
                                 policy; the strategies rotate between rounds
         --script <file.json>    weight programs by arc length (Log/68), like --fixed but the
                                 weights change along the path:
                                 [{"name": "...", "default": [6 weights] (optional, centres),
                                   "windows": [[s0, s1, [6 weights]], ...]}, ...]
                                 a car at arc length s in [s0, s1) uses that window's weights
         --config <file>         settings other than the run's copy (e.g. a wider action range)
         --headless              no BeamNG window (as in training; ~1.5 Hz more control rate)
Output:  <model dir>/eval_<stamp>/: lap_<track>_r<round>_c<car>[_<constant>].png (the lap
         figure), trace_*.csv (every control loop: position, speed, weights, vertical
         acceleration, clearance, slope, steering and acceleration asked for),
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
           "progress", "time", "rough_meas", "slope_pen", "near_pen", "dev_pen", "e_max",
           "smooth_pen", "min_clear", "vib_max", "decisions", "hz", "damage", "err")
# + w_<name>_mean for every weight (rl_task.W_NAMES)
FAIL = ("collision", "off_track", "stuck", "timeout", "error")
N_BOOT = 4000
ROUGH = 0.05     # rough ground, for the tables and figures: roughness_value (rl_scenarios) above it
TURKISH = {"obstacle": "engel", "vibration": "titreşim", "slope": "eğim", "position": "konum",
           "yaw": "yön", "speed": "hız"}                           # weight names in the figure
N_GROUND = 3     # the first weights are those of obstacles and ground, the others the tracking's


def parse_fixed(items, centre):
    """"a/b/c" (obstacle, vibration, slope; tracking weights at their centre) or all of them
    "a/b/c/d/e/f" (obstacle, vibration, slope, position, yaw, speed) -> (tag, weights)."""
    out = []
    for it in items:
        w = [float(x) for x in it.split("/")]
        if len(w) == N_GROUND:
            w = w + [float(c) for c in centre[N_GROUND:]]
        if len(w) != len(centre):
            sys.exit(f"--fixed {it}: give {N_GROUND} or {len(centre)} numbers separated by /")
        out.append((it, tuple(w)))
    return out


def load_scripts(path, centre):
    """Weight programs by arc length (--script, Log/68) -> [(name, program)]. A program is
    {"default": weights, "windows": [(s0, s1, weights), ...]}; weights are 6 numbers
    (rl_task.W_NAMES); "default" falls back to the centres."""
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
    return (list(train["init_action"]), bool(train["obs_hz"]),
            load_tracks(args.track or RL["eval"]["track"]))          # the test tracks (Log/57)


TRACE_COLS = ("t", "x", "y", "yaw", "v", "a_z", "clear", "e_lat", "s", "path_idx", "solve_ms",
              "slope")
# + w_<name> for every weight, and what the MPPI asked for: steer [rad, + = left], accel [m/s^2]
BLUE_BNG, RED_BNG = (0.1, 0.4, 1.0, 1.0), (1.0, 0.1, 0.1, 1.0)    # as beamng_bridge.py draws
ORANGE_BNG = (1.0, 0.55, 0.0, 1.0)


def draw_line(env, k, pts, rgba):
    """A polyline just above the ground of car k's track (points in the MPPI frame). Returns its
    id, or None if BeamNG's debug API refuses."""
    from beamng_cars import to_world
    from rl_scenarios import height_at
    car, ground, (x, y) = env.cars[k], env.workers[k].ground, pts.T
    line = np.stack([*to_world(car.x0, car.y0, x, y), ground.z0 + height_at(ground, x, y) + 0.15],
                    axis=1)
    try:
        return env.bng.debug.add_polyline(line.tolist(), rgba_color=rgba)
    except Exception as e:
        print(f"[eval_beamng] drawing in BeamNG skipped: {e}", flush=True)
        return None


def write_trace(path, trace, names):
    """The car's control loops of one lap: rec of beamng_rl_env.CarWorker + the weights + the
    controls asked for."""
    rows = [(*r[:6], min(r[6], 99.0), *r[7:]) for r in trace]
    cols = TRACE_COLS + tuple(f"w_{n}" for n in names) + ("steer", "accel")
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


BLUE, ORANGE, INK = "#257de0", "#f47230", "#191919"      # of the lap figure
GROUND_COLOURS = ["#2a78d6", "#f7f6f3", "#c98500"]       # dip, level, bump


def draw_map(ax, T, trk, ground, path):
    """The lap on the elevation map of one of our own tracks, seen from above."""
    from matplotlib.colors import LinearSegmentedColormap
    from matplotlib.patches import Circle
    h, x0, y0, res = ground[:4]
    ext = (x0 - 0.5 * res, x0 + (h.shape[1] - 0.5) * res,
           y0 - 0.5 * res, y0 + (h.shape[0] - 0.5) * res)
    hm = max(0.1, 100.0 * float(np.abs(h).max()))
    im = ax.imshow(100.0 * h, origin="lower", extent=ext, vmin=-hm, vmax=hm, alpha=0.75,
                   cmap=LinearSegmentedColormap.from_list("zemin", GROUND_COLOURS))
    for ox, oy, r in np.array(trk["obstacles"], dtype=float).reshape(-1, 3):
        ax.add_patch(Circle((ox, oy), r, facecolor="#9aa0aa", edgecolor="#3c3f46", lw=1.2, zorder=3))
    p, x, y = path.rows, T[:, 1], T[:, 2]
    ax.plot(p[:, 0], p[:, 1], "--", color=BLUE, lw=1.0, label="referans yol", zorder=2)
    sc = ax.scatter(x, y, c=T[:, 4], cmap="viridis", s=8, zorder=4, label="aracın yolu (renk: hız)")
    ax.plot(x[:1], y[:1], "o", color=INK, ms=7, zorder=5, label="başlangıç")
    ax.set_xlim(p[:, 0].min() - 5, p[:, 0].max() + 5)
    ax.set_ylim(p[:, 1].min() - 5, p[:, 1].max() + 5)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend(loc="center", fontsize=9, frameon=False)
    ax.figure.colorbar(sc, ax=ax, orientation="horizontal", shrink=0.5, pad=0.14, label="hız [m/s]")
    ax.figure.colorbar(im, ax=ax, shrink=0.6, pad=0.02, label="zeminin yüksekliği [cm]")
    ax.set_title("Pist ve aracın gittiği yol (gri daireler engel; turuncu tümsek, mavi çukur)",
                 loc="left", fontsize=11)


def seen_from_above(path, edge=7.0):
    """The box around a route, turned so that the goal lies to the right of the start: (cos, sin of
    the turn, u_lo, u_hi, v_lo, v_hi), edge [m] wider than the path."""
    (x, y), (x1, y1) = path.rows[:, :2].T, path.rows[-1, :2]
    c, s = np.array([x1, y1]) / np.hypot(x1, y1)               # the start is (0, 0)
    u, v = x * c + y * s, y * c - x * s
    return c, s, u.min() - edge, u.max() + edge, v.min() - edge, v.max() + edge


def draw_route(ax, T, trk, ground, path, half=6.0):
    """The lap on a route of a level, seen from above: the ground up to half [m] to either side of
    the path, without its general slope (the mean height over 20 m), the obstacles by kind, and
    the places where the car, driving along the route, would be beyond its limits. Every 20 m the
    path's s, as in the signals below."""
    from matplotlib.colors import LinearSegmentedColormap
    from matplotlib.patches import Circle
    from scipy.ndimage import uniform_filter
    from scipy.spatial import cKDTree
    from beamng_level import ground_under_car
    from rl_scenarios import height_at
    c, s, *box = seen_from_above(path)
    a, b = np.meshgrid(np.arange(box[0], box[1], 0.25), np.arange(box[2], box[3], 0.25))
    x, y, p = a * c - b * s, a * s + b * c, path.rows
    far, k = cKDTree(p[:, :2]).query(np.stack([x, y], axis=-1))
    on = far <= half
    rest = ground._replace(h=ground.h - uniform_filter(ground.h, int(20.0 / ground.res) + 1))
    z = np.where(on, 100.0 * height_at(rest, x, y), np.nan)
    hm = max(20.0, float(np.percentile(np.abs(z[on]), 98)))
    im = ax.pcolormesh(a, b, z, vmin=-hm, vmax=hm, alpha=0.75, rasterized=True,
                       cmap=LinearSegmentedColormap.from_list("zemin", GROUND_COLOURS))
    out = on & ground_under_car(ground, x, y, p[k, 2])["impassable"]
    ax.scatter(a[out], b[out], s=1.5, color="#d03b3b", lw=0, rasterized=True)
    for (ox, oy, r), name in zip(trk["obstacles"], trk["obstacle_names"]):
        kind = "#9aa0aa" if "rock" in name else "#eda100"
        ax.add_patch(Circle((ox * c + oy * s, oy * c - ox * s), r, facecolor=kind,
                            edgecolor="#3c3f46", lw=0.8, zorder=3))
    pu, pv = p[:, 0] * c + p[:, 1] * s, p[:, 1] * c - p[:, 0] * s
    ax.plot(pu, pv, "--", color=BLUE, lw=1.0, zorder=2)
    for m in np.arange(0.0, path.s[-1] + 0.1, 20.0):
        i = min(int(np.searchsorted(path.s, m)), path.n - 1)
        nu, nv = (path.normals[i] @ q for q in ((c, s), (-s, c)))
        ax.text(pu[i] + 5.0 * nu, pv[i] + 5.0 * nv, f"{m:.0f} m", fontsize=7, color=INK, ha="center",
                va="center", zorder=5)
        ax.plot(pu[i] + np.array([-0.8, 0.8]) * nu, pv[i] + np.array([-0.8, 0.8]) * nv, color=BLUE,
                lw=1.0, zorder=2)
    u, w = T[:, 1] * c + T[:, 2] * s, T[:, 2] * c - T[:, 1] * s
    sc = ax.scatter(u, w, c=T[:, 4], cmap="viridis", s=6, zorder=4)
    if T[-1, 8] < path.s[-1] - 1.0:
        ax.plot(u[-1], w[-1], "X", color=INK, ms=9, zorder=5)
    ax.set_xlim(box[0], box[1])
    ax.set_ylim(box[2], box[3])
    ax.set_aspect("equal", anchor="W")
    ax.set_xlabel("[m]", fontsize=9)
    ax.tick_params(labelsize=8)
    ax.set_title("Rota ve aracın gittiği yol. Daireler engel: gri kaya, sarı diğer. "
                 "Kırmızı noktalar: araç orada sınırını aşar.", loc="left", fontsize=10,
                 y=1.0)                       # below the colour bars, not above them
    fig = ax.figure
    ax.apply_aspect()
    left, top = ax.get_position().x0, ax.get_position().y1
    for m, label, at in ((sc, "hız [m/s]", 0.5), (im, "genel eğim atılınca yükseklik [cm]", 0.88)):
        cax = fig.add_axes([left + at * 0.9, top + 0.4 / fig.get_figheight(), 0.1,
                            0.1 / fig.get_figheight()])
        fig.colorbar(m, cax=cax, orientation="horizontal", ticklocation="top")
        cax.tick_params(labelsize=7, pad=1)
        cax.text(-0.04, 0.5, label, fontsize=8, ha="right", va="center", transform=cax.transAxes)


def plot_lap(T, trk, ground, path, w_info, head, info, out_png):
    """The lap on the elevation map (coloured by speed), a short summary, and the lap's signals
    along the path: speed, the weights per their centre (obstacle, vibration, slope; tracking),
    vertical acceleration, the slope the car stood on, distance to obstacles. path, ground:
    rl_scenarios.track_scene; w_info = (names, centre, lo, hi)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from rl_scenarios import roughness_value
    blue, orange, grey, ink = BLUE, ORANGE, "#8a8a8a", INK
    x, y, v, az, clear, s, slope = (T[:, i] for i in (1, 2, 4, 5, 6, 8, 11))
    names, centre, w_lo, w_hi = w_info
    W = T[:, 12:12 + len(names)]
    rough = roughness_value(x, y, trk["roughness"])
    zones = spans(s, rough >= ROUGH)
    if "level" in trk:                                 # heights in inches, the map's to scale
        box = seen_from_above(path)[2:]
        rows_in = [min(8.0, 14.4 * (box[3] - box[2]) / (box[1] - box[0]))] + 6 * [0.95] + [1.6]
        high = sum(rows_in) * (1.0 + 0.35 * 7 / 8) / 0.9
        fig = plt.figure(figsize=(16, high))
        g = fig.add_gridspec(8, 1, height_ratios=rows_in, hspace=0.35, left=0.05, right=0.95,
                             top=0.93, bottom=0.03)
        ax, rows_at, text_at = fig.add_subplot(g[0]), [g[i] for i in range(1, 7)], g[7]
        draw_route(ax, T, trk, ground, path)
    else:
        fig = plt.figure(figsize=(16, 10))
        g = fig.add_gridspec(6, 2, width_ratios=[1.3, 1.0], hspace=0.45, wspace=0.12)
        ax, rows_at, text_at = None, [g[i, 1] for i in range(6)], g[4:6, 0]
        draw_map(fig.add_subplot(g[0:4, 0]), T, trk, ground, path)

    def gmean(a):
        return float(np.exp(np.log(a).mean())) if len(a) else float("nan")
    smooth, bumpy, near = rough < ROUGH, rough >= ROUGH, clear < 1.0
    lines = [f"Sonuç: {info['outcome']}    tur süresi {info['time']:.1f} s    "
             f"kontrol hızı {info['hz']:.1f} Hz",
             f"Engele en yakın geçiş: {info['min_clear']:.2f} m (0'ın altı temas); "
             f"BeamNG'de hasar: {info['damage']:.0f}",
             f"Yoldan en çok {np.abs(T[:, 7]).max():.2f} m ayrıldı; ortalama hız {v.mean():.2f} m/s"
             + (f", engebede {v[bumpy].mean():.2f} m/s" if bumpy.any() else ""),
             "Ağırlıklar (geometrik ortalama):"]
    lines.append(" " * 23 + " ".join(f"{TURKISH[n]:>8}" for n in names))
    for name, m in (("bütün rota" if "level" in trk else "düz zemin", smooth), ("engebe", bumpy),
                    ("engel 1 m'den yakın", near)):
        if m.any():
            lines.append(f"  {name:<20} " + " ".join(f"{gmean(W[m, j]):8.3g}"
                                                     for j in range(len(names))))
    if bumpy.any():
        lines.append(f"Dikey ivme a_z, engebede: RMS {np.sqrt(np.mean(az[bumpy] ** 2)):.2f} m/s², "
                     f"en büyük {np.abs(az[bumpy]).max():.2f} m/s²")
    tx = fig.add_subplot(text_at)
    tx.axis("off")
    tx.text(0.0, 1.0 if ax is None else 0.8, "\n".join(lines), va="top", ha="left", fontsize=10,
            family="monospace", color=ink, transform=tx.transAxes)

    per_centre = [(TURKISH[n], W[:, j] / centre[j]) for j, n in enumerate(names)]
    ends = np.stack([w_lo, w_hi], axis=1) / np.asarray(centre)[:, None]     # of each weight's range
    rows = [("hız [m/s]", [("v", v)], None),
            ("ağırlık\n/ merkez", per_centre[:N_GROUND], ends[:N_GROUND]),
            ("izleme ağırlığı\n/ merkez", per_centre[N_GROUND:], ends[N_GROUND:]),
            ("dikey ivme\na_z [m/s²]", [("a_z", az)], None),
            ("aracın\neğimi [°]", [("slope", np.degrees(np.arctan(slope)))], None),
            ("engele\nmesafe [m]", [("clear", np.minimum(clear, 3.0))], None)]
    colours = [blue, orange, "#2a9d8f", "#7b5ea7", "#c44e52"]
    axes = []
    for i, (label, series, rng) in enumerate(rows):
        a = fig.add_subplot(rows_at[i], sharex=axes[0] if axes else None)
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
            a.axhline(1.0, color=grey, lw=0.9, ls="--")
            for val in np.unique(rng.round(6)):
                a.axhline(val, color=grey, lw=0.9, ls=":")
            a.set_ylim(rng.min() / 1.5, rng.max() * 1.5)
        a.set_ylabel(label, fontsize=9)
        a.grid(True, color="#e6e6e6", lw=0.8)
        a.tick_params(labelsize=8)
        if i < len(rows) - 1:
            a.tick_params(labelbottom=False)
    axes[0].axhline(float(np.median(path.rows[:, 3])), color=grey, lw=0.9, ls="--")
    axes[-1].axhline(0.25, color=orange, lw=1.0, ls=":")
    axes[-1].set_xlabel("yol boyunca s [m]" + ("   (turuncu bant: engebe bölgesi)" if zones else ""),
                       fontsize=9)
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
    from rl_scenarios import height_at, roughness_value

    # VecNormalize scaled only the reward in training (norm_obs=False): raw observations.
    model = PPO.load(args.model, device="cpu")
    names = R.E.W_NAMES
    fixed = parse_fixed(args.fixed, R.BASE_W)
    scripts = load_scripts(args.script, R.BASE_W) if args.script else []
    lo, hi = R.to_weights(-np.ones(len(names))), R.to_weights(np.ones(len(names)))
    checks = [(tag, w) for tag, w in fixed] + [
        (name, w) for name, p in scripts for w in [p["default"]] + [w for _, _, w in p["windows"]]]
    for tag, w in checks:
        if max(abs(x) for x in R.to_action(w)) > 1.0 + 1e-9:
            sys.exit(f"{tag} lies outside the action range ("
                     + ", ".join(f"{n} {lo[j]:g}..{hi[j]:g}" for j, n in enumerate(names)) + ")")
    # The rounds: (repeat, track, every car's strategy). One car drives a track with every
    # strategy in turn; several cars drive it at the same time and swap strategies.
    laps = [(rep, trk) for rep in range(args.repeats) for trk in tracks]
    others = fixed + scripts
    if R.N_CARS == 1:
        strategies = [(PPO_TAG, None)] + others
        plan = [(rep, trk, [st]) for rep, trk in laps for st in strategies]
    elif len(others) >= R.N_CARS:
        sys.exit(f"--fixed and --script take {len(others)} of the {R.N_CARS} cars: "
                 f"none left for the policy")
    elif any("level" in t for t in tracks):
        sys.exit("a route on a level has room for one car: leave --cars out")
    else:
        strategies = [(PPO_TAG, None)] * (R.N_CARS - len(others)) + others
        plan = [(rep, trk, [strategies[(k + i) % R.N_CARS] for k in range(R.N_CARS)])
                for i, (rep, trk) in enumerate(laps)]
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
        for i, (rep, trk, strat) in enumerate(plan):
            env._new_round([trk] * R.N_CARS)           # the same track for every car
            drawn = 0
            if not args.headless:                      # the window's camera follows car 0
                env.pause()                            # drawing takes seconds; env.step resumes
                env.bng.vehicles.switch(env.cars[0].veh)
                for lid in lines:
                    try:
                        env.bng.debug.remove_polyline(lid)
                    except Exception:
                        pass
                lines = [draw_line(env, 0, env.workers[0].path.rows[:, :2], BLUE_BNG)]
                if "level" in trk:                     # the level's objects that the car knows
                    a = np.linspace(0.0, 2.0 * np.pi, 25)
                    lines += [draw_line(env, 0, np.stack([x + r * np.cos(a), y + r * np.sin(a)], axis=1),
                                        ORANGE_BNG) for x, y, r in trk["obstacles"]]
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
                    t, mx, my, _, v, _, clear, _, prog, _, _, slope = w.last
                    append_row(dec_csv, dict(
                        rep=rep, layout=i, track=trk["name"], car=k, strategy=strat[k][0],
                        t=round(t, 3), s=round(prog, 2), v=round(v, 3),
                        **{f"w_{n}": round(float(w.weights[j]), 4) for j, n in enumerate(names)},
                        vib=round(float(env.vib[k]), 4), slope=round(slope, 4),
                        rough_here=round(float(roughness_value(mx, my, trk["roughness"])), 4),
                        height_here=round(float(height_at(w.ground, mx, my)), 4),
                        clear=round(min(clear, 99.0), 3), reward=round(float(rew[k]), 4)))
                for k in np.flatnonzero(dones):
                    info = infos[k]
                    row = dict(rep=rep, layout=i, track=trk["name"], car=k, strategy=strat[k][0],
                               task_return=round(info["return"] + info["smooth_pen"], 3))
                    row.update({c: info[c] for c in (*EP_COLS, *w_cols) if c not in row})
                    append_row(ep_csv, row)
                    done_rows[k] = row
            for k in range(R.N_CARS):                  # the lap's trace and figure
                w, tag = env.workers[k], strat[k][0]
                name = f"{trk['name']}_r{rep}_c{k}" + ("" if tag == PPO_TAG else
                                                       "_" + tag.replace("/", "-"))
                T = write_trace(os.path.join(out_dir, f"trace_{name}.csv"), w.trace, names)
                if k == 0 and len(T) > 10 and done_rows[k]:
                    who = "eğitilmiş politika" if tag == PPO_TAG else f"sabit ağırlıklar {tag}"
                    png = os.path.join(out_dir, f"lap_{name}.png")
                    plot_lap(T, trk, w.ground, w.path, w_info,
                             f"{trk['name']}, tur {rep + 1}, {who}", done_rows[k], png)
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
        for c in ("task_return", "progress", "time", "rough_meas", "slope_pen", "near_pen", "min_clear",
                  *wcols):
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
             f"{'rough':>6} {'slope':>6} {'near':>5} {'minclr':>6} "
             + " ".join(f"{c[2:-5]:>8}" for c in wcols)]
    for tag in tags:
        rs = [r for r in rows if r["strategy"] == tag]
        fin = [r for r in rs if r["outcome"] == "finished"]
        lines.append(
            f"{tag:>9} {len(rs):3d} {len(fin):6d} {sum(r['outcome'] in FAIL for r in rs):4d} "
            f"{np.mean([r['task_return'] for r in rs]):7.2f} "
            f"{np.mean([r['time'] for r in fin]) if fin else float('nan'):6.1f} "
            f"{np.mean([r['rough_meas'] for r in rs]):6.2f} {np.mean([r['slope_pen'] for r in rs]):6.2f} "
            f"{np.mean([r['near_pen'] for r in rs]):5.2f} "
            f"{np.median([r['min_clear'] for r in rs]):6.3f} "
            + " ".join(f"{np.exp(np.mean(np.log([r[c] for r in rs]))):8.3g}" for c in wcols))
    for tag in tags:            # the question: does the car drive the track properly?
        rs = [r for r in rows if r["strategy"] == tag]
        if not rs:
            continue
        fin = [r for r in rs if r["outcome"] == "finished"]
        bad = [f"{sum(r['outcome'] == k for r in rs)} {k}" for k in FAIL
               if any(r["outcome"] == k for r in rs)]
        clr = [r["min_clear"] for r in rs]
        hz = [float(r["hz"]) for r in rs if r.get("hz")]
        hurt = [r for r in rs if float(r.get("damage") or 0.0) > 0.0]
        lines += ["", f"{'policy' if tag == PPO_TAG else tag}: {len(fin)} of {len(rs)} laps finished"
                  + (f" ({', '.join(bad)})" if bad else ", no collision, stuck or off-track"),
                  f"  closest approach of the body to an obstacle per lap: lowest {min(clr):.3f} m, "
                  f"median {np.median(clr):.3f} m (below 0 = contact)",
                  "  damage in BeamNG: " + (", ".join(f"{r['track']} {float(r['damage']):.0f}"
                                                      for r in hurt) or "none")]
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
            groups = [("smooth ground", lambda d: float(d["rough_here"]) < ROUGH),
                      ("rough ground", lambda d: float(d["rough_here"]) >= ROUGH),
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
    ap.add_argument("--fixed", nargs="+", default=[], metavar="OBST/VIB/SLOPE[/POS/YAW/SPEED]",
                    help="for comparison, constant weights: obstacle, vibration and slope, or all six "
                         "(obstacle/vibration/slope/position/yaw/speed); every track is driven with "
                         "the policy and then with each of them")
    ex = ap.add_argument_group("for experiments")
    ex.add_argument("--cars", type=int, default=1,
                    help="cars driving at once, each on its own copy of the track (8 as in "
                         "training); every --fixed or --script then takes one of them")
    ex.add_argument("--script", help="JSON file of weight programs by arc length (Log/68), "
                                     "like --fixed")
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
