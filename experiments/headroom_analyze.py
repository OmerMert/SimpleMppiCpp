"""
headroom_analyze.py - how much does choosing the weights per layout pay? (Log/41)

Headroom = (per-layout best constant) - (single best constant), in return points.
  * Kinematic: deterministic, so the per-layout best is read off directly.
  * BeamNG: realtime runs are noisy, and the best of 8 noisy numbers is too optimistic.
    So the choice is made on one run and scored on the other ("cross-fitted"), for the
    per-layout best and for the single best alike, both directions averaged. The naive
    (in-sample) value is printed too.
  * 95% interval: bootstrap over layouts (the choice is redone in every resample).

BeamNG episodes are re-scored here from the saved traces, in SIMULATED seconds: exactly
(timer samples saved with the trace) or, for traces without them, wall time times the
run's sim/wall ratio. Several run folders can be given; a later folder replaces the
layouts it contains (used for the layouts re-run after the PC went to standby).

Usage:  python experiments/headroom_analyze.py <run dir> [<run dir> ...] [--kin <kinematic csv>]
"""
import argparse
import csv
import glob
import json
import os

import numpy as np

import beamng_headroom as H

RNG = np.random.default_rng(0)
N_BOOT = 4000
LABELS = [f"{wo:g}/{wr:g}" for wo, wr in H.WEIGHTS]


def load_dir(d):
    """{(seed, rep, w_idx): episode dict} re-scored in simulated time."""
    rtf = {(int(r["seed"]), int(r["rep"])): float(r["rtf"])
           for r in csv.DictReader(open(os.path.join(d, "runs.csv")))}
    eps = {(int(r["seed"]), int(r["rep"]), int(r["car"])): r
           for r in csv.DictReader(open(os.path.join(d, "episodes.csv")))}
    out = {}
    for (seed, rep), ratio in rtf.items():
        tr = np.load(os.path.join(d, f"trace_{seed}_{rep}.npz"))
        zones = [tuple(z) for z in json.load(open(os.path.join(
            d, "layouts", f"seed_{seed}", "scenario.json")))["roughness_zones"]]
        exact = "samples" in tr.files and "t0" in tr.files
        for k, wi in enumerate(tr["widx"]):
            e = eps[(seed, rep, k)]
            rec = tr[f"car{k}"]
            if exact:
                rec = H.to_sim_time({"rec": rec, "t0": float(tr["t0"][k])}, tr["samples"])
            else:
                rec = rec.copy()
                rec[:, 0] *= ratio
            sc = H.score(rec, e["outcome"], zones)
            out[(seed, rep, int(wi))] = dict(sc, outcome=e["outcome"], damage=float(e["damage"]),
                                             rtf=ratio, exact=exact, src=os.path.basename(d))
    return out


def merge(dirs):
    data = {}
    for d in dirs:
        new = load_dir(d)
        seeds = {s for s, _, _ in new}
        data = {k: v for k, v in data.items() if k[0] not in seeds}
        data.update(new)
    return data


def table(data, key):
    seeds = sorted({s for s, _, _ in data})
    reps = sorted({r for _, r, _ in data})
    R = np.full((len(seeds), len(reps), len(H.WEIGHTS)), np.nan)
    for (s, r, w), e in data.items():
        R[seeds.index(s), reps.index(r), w] = e[key]
    return seeds, R


def headroom_det(K):
    """(per-layout best) - (single best) for a deterministic table K[layout, weight]."""
    return float(np.mean(K.max(1)) - K.mean(0).max())


def headroom_cf(R):
    """Cross-fitted headroom for R[layout, run A/B, weight]."""
    out = []
    for a, b in ((0, 1), (1, 0)):
        pick = R[:, a, :].argmax(1)                       # per-layout choice on run a
        oracle = R[np.arange(len(R)), b, pick].mean()      # scored on run b
        g = R[:, a, :].mean(0).argmax()                   # single best on run a
        out.append(oracle - R[:, b, g].mean())
    return float(np.mean(out))


def headroom_naive(R):
    return headroom_det(R.mean(1))


def boot(fn, X):
    n = len(X)
    vals = [fn(X[RNG.integers(0, n, n)]) for _ in range(N_BOOT)]
    return np.percentile(vals, [2.5, 97.5])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--kin")
    args = ap.parse_args()
    kin = args.kin or sorted(glob.glob(os.path.join(os.path.dirname(
        args.dirs[0].rstrip("/\\")), "kinematic_*.csv")))[-1]
    data = merge(args.dirs)
    runs = sorted({(s, r, e["rtf"], e["src"], e["exact"]) for (s, r, _), e in data.items()})
    print(f"{len(runs)} runs; sim/wall min {min(x[2] for x in runs):.3f}; sources "
          f"{sorted({x[3] for x in runs})}; exact sim time in {sum(x[4] for x in runs)} runs")
    res = {}
    for key in ("return_meas", "return_model"):
        seeds, R = table(data, key)
        print(f"\n=== BeamNG, {key}: {len(seeds)} layouts x {R.shape[1]} runs ===")
        print(f"{'weights':>12} " + " ".join(f"{l:>9}" for l in LABELS))
        print(f"{'mean':>12} " + " ".join(f"{v:9.2f}" for v in np.nanmean(R, (0, 1))))
        d = np.abs(R[:, 0, :] - R[:, 1, :])
        print(f"run-to-run |difference|: mean {np.nanmean(d):.2f}, median {np.nanmedian(d):.2f}")
        hc, (lo, hi) = headroom_cf(R), boot(headroom_cf, R)
        hn, (nlo, nhi) = headroom_naive(R), boot(headroom_naive, R)
        print(f"headroom cross-fitted {hc:+.2f} (95% {lo:+.2f} .. {hi:+.2f});  "
              f"naive {hn:+.2f} ({nlo:+.2f} .. {nhi:+.2f})")
        print("per-layout best (mean of the 2 runs):",
              [LABELS[i] for i in np.nanmean(R, 1).argmax(1)])
        res[key] = (seeds, R, hc, lo, hi)

    print("\noutcomes per weight (BeamNG), physical contact = damage increase > 0:")
    for wi, l in enumerate(LABELS):
        es = [e for (s, r, w), e in data.items() if w == wi]
        oc = [e["outcome"] for e in es]
        print(f"{l:>10}: " + ", ".join(f"{o} {oc.count(o)}" for o in sorted(set(oc)))
              + f"; contact {sum(e['damage'] > 0 for e in es)}")
    print("\nroughness penalty and time per weight (BeamNG, mean over all episodes):")
    print(f"{'weights':>10} {'measured':>9} {'model':>7} {'time s':>7} {'mean v':>7}")
    for wi, l in enumerate(LABELS):
        es = [e for (s, r, w), e in data.items() if w == wi]
        print(f"{l:>10} {np.mean([e['rough_meas'] for e in es]):9.2f} "
              f"{np.mean([e['rough_model'] for e in es]):7.2f} "
              f"{np.mean([e['time'] for e in es]):7.1f} {np.mean([e['mean_v'] for e in es]):7.2f}")

    seeds = res["return_meas"][0]
    rows = list(csv.DictReader(open(kin)))
    K = np.full((len(seeds), len(H.WEIGHTS)), np.nan)
    for r in rows:
        if int(r["seed"]) in seeds:
            K[seeds.index(int(r["seed"])), int(r["w_idx"])] = float(r["return"])
    print(f"\n=== kinematic ({os.path.basename(kin)}), same {len(seeds)} layouts ===")
    print(f"{'mean':>12} " + " ".join(f"{v:9.2f}" for v in K.mean(0)))
    hk, (klo, khi) = headroom_det(K), boot(headroom_det, K)
    print(f"headroom {hk:+.2f} (95% {klo:+.2f} .. {khi:+.2f})")
    print("per-layout best:", [LABELS[i] for i in K.argmax(1)])
    kout = {}
    for r in rows:
        kout.setdefault(LABELS[int(r["w_idx"])], []).append(r["outcome"])
    print("outcomes:", {l: {o: v.count(o) for o in sorted(set(v))} for l, v in kout.items()})
    np.savez(os.path.join(args.dirs[-1], "headroom_tables.npz"), seeds=seeds,
             R_meas=res["return_meas"][1], R_model=res["return_model"][1], K=K,
             labels=np.array(LABELS),
             summary=np.array([res["return_meas"][2:], res["return_model"][2:],
                               (hk, klo, khi)]))


if __name__ == "__main__":
    main()
