#!/usr/bin/env python3
"""Task 2: causal chain 1 (perception side) on the replayed detection streams.

usage: chain1.py run     -> out/chain1_<run>.pkl : one row per (exported pedestrian track-frame, horizon tau, variant)
       chain1.py report  -> report_chain1.txt

Rows: only exported (mover, existence > 0) tracks labelled as a GT pedestrian (pilot_lib: >= 50 % within 1 m); the truth is the
GT position of that pedestrian at t + tau (tau = 1..6 s, step k = tau/dt - 1); frames: every STRIDE-th replay frame.
Variants: 0a, 1a, 1b at a kappa grid (+ the aligned kappas of out/kappa.json), 2a, 2b, 2c, 2h (hand-built continue/swap, NOT tracker output).
Columns: covered (union of the kept modes' chi ellipses at step k contains the truth), nees (highest-weight exported mode,
chi2_2: mean 2), nll (mixture of the exported modes, weights renormalised), area (union area of that region at step k).
Phase of the pedestrian at issue time t: amb = [t_e - 1, t_sep], post = (t_sep, t_sep + 3], non = outside every event window of that pedestrian.
"""
import glob
import json
import os
import pickle
import sys
from collections import defaultdict
from multiprocessing import Pool

import numpy as np

import pilot_lib as L

OUT = os.path.join(L.OUTDIR, "out")
os.makedirs(OUT, exist_ok=True)
STRIDE = 2
KGRID = (1.0, 1.5, 2.0, 3.0, 4.0, 6.0)


def variants():
    ks = set(KGRID)
    try:
        kj = json.load(open(os.path.join(OUT, "kappa.json")))
        for k, v in kj.items():
            if k.startswith("A_chi|") and v == v:
                ks.add(round(v, 3))
    except Exception:
        pass
    v = [("0a", 1.0), ("1a", 1.0), ("2a", 1.0), ("2b", 1.0), ("2c", 1.0), ("2h", 1.0)]
    v += [("1b", k) for k in sorted(ks)]
    return v


def one(args):
    name, csvdir = args
    fl, base, fr = L.load_replay(name)
    gt = L.load_gt_arrays(csvdir)
    label = L.label_tracks(base, gt)
    wins = L.event_windows(L.run_events(csvdir))
    var = variants()
    rows = []
    for fi, f in enumerate(fl):
        if fi % STRIDE:
            continue
        t = f["t"]
        for lv, kap in var:
            ex = L.export_frame(f["tracks"], t, lv, kappa=kap)
            for tr, spec in ex:
                pid = label.get(tr["id"])
                if pid is None:
                    continue
                ph = L.phase_of(wins, pid, t)
                modes = None
                if lv == "2h":
                    modes = L.hand_modes(tr, [o for o in f["tracks"] if o is not tr and o["mover"] and o["r"] > 0])
                gm = L.exported_gaussians(tr, lv, kap, t, modes)
                for tau in L.TAUS:
                    truth = L.gt_pos(gt, pid, t + tau)
                    if truth is None:
                        continue
                    k = int(round(tau / L.DT)) - 1
                    cov = L.spec_covers(spec, k, truth)
                    ne, nl = L.nees_nll(gm, tau, truth)
                    ar = L.spec_step_area(spec, k)
                    rows.append((lv, kap, name, tr["id"], pid, t, ph, tau, cov, ne, nl, ar, tr["r"]))
    pickle.dump(rows, open(os.path.join(OUT, "chain1_%s.pkl" % name), "wb"))
    return name


def report():
    rows = []
    for f in sorted(glob.glob(os.path.join(OUT, "chain1_*.pkl"))):
        rows += pickle.load(open(f, "rb"))
    lines = []
    P = lines.append
    P("rows %d from %d runs; variants: %s" % (len(rows), len(set(r[2] for r in rows)), sorted(set((r[0], r[1]) for r in rows))))
    kj = json.load(open(os.path.join(OUT, "kappa.json")))
    P("aligned kappas (out/kappa.json): %s" % {k: (round(v, 3) if v == v else None) for k, v in kj.items()})
    P("coverage = GT position at t+tau inside the union of the track's chi ellipses (nominal 0.95 for one mode, r = 1); Wilson 95 %% CI treats rows as independent"
      " (consecutive frames of one track are strongly correlated: the CI is optimistic; n_tracks = distinct (run, track) pairs)")
    by = defaultdict(list)
    for r in rows:
        by[(r[0], r[1], r[6], r[7])].append(r)
    names = sorted(set((r[0], r[1]) for r in rows), key=lambda x: (x[0], x[1]))
    for ph, lab in (("non", "NON-AMBIGUOUS (issue time outside every event window)"), ("amb", "AMBIGUITY WINDOW [t_e-1, t_sep]"), ("post", "POST-SEPARATION (t_sep, t_sep+3]")):
        P("\n===== %s =====" % lab)
        P("variant        tau  | n    n_trk  coverage [95%% CI]  | mean NEES (cal. 2)  mean NLL  | mean region area [m^2]")
        for tau in L.TAUS:
            for v in names:
                rs = by.get((v[0], v[1], ph, tau), [])
                if not rs:
                    continue
                n = len(rs)
                kcov = sum(r[8] for r in rs)
                lo, hi = L.wilson(kcov, n)
                ntrk = len(set((r[2], r[3]) for r in rs))
                P("%-4s k=%-5g %.0fs | %5d %4d   %.3f [%.3f,%.3f] | %6.2f  %7.2f | %7.2f" % (
                    v[0], v[1], tau, n, ntrk, kcov / n, lo, hi, np.mean([r[9] for r in rs]), np.mean([r[10] for r in rs]), np.mean([r[11] for r in rs])))
            P("")
    open(os.path.join(L.OUTDIR, "report_chain1.txt"), "w").write("\n".join(lines) + "\n")
    print("wrote report_chain1.txt", len(lines))


if __name__ == "__main__":
    if sys.argv[1] == "run":
        with Pool(int(os.environ.get("NPROC", "6"))) as p:
            for n in p.imap_unordered(one, [(n, c.strip()) for n, c in L.read_runs()]):
                print("done", n, flush=True)
    else:
        report()
