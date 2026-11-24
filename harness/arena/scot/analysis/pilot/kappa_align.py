#!/usr/bin/env python3
"""Task 3a: kappa alignment of level 1b to the forbidden area of 2a (and of the hand-built 2h), over all frames and near events.

usage: kappa_align.py run   -> out/kappa_<run>.pkl (per frame areas for 0a, 2a, 2b, 2c, 2h and 1b at a kappa grid)
       kappa_align.py solve -> report_kappa.txt + out/kappa.json (solved kappa per target / metric / frame subset)
Areas: pilot_lib.frame_areas (A_chi swept union over the horizon [primary], A_plan, A_step); frames every STRIDE-th replay frame
with at least one exported track at level 0a (frames with nothing to avoid have area 0 for every level and are left out,
otherwise the mean is diluted by the length of the run); 'near' = frame inside a GT event window [t_e - 1, t_sep + 3].
"""
import glob
import json
import os
import pickle
import sys
from multiprocessing import Pool

import numpy as np

import pilot_lib as L

OUT = os.path.join(L.OUTDIR, "out")
os.makedirs(OUT, exist_ok=True)
KGRID = (1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 6.0, 8.0)
STRIDE = 4


def one(args):
    name, csvdir = args
    fl, base, fr = L.load_replay(name)
    events = L.run_events(csvdir)
    ev_ranges = [(e.t - 1.0, (e.t_separate if e.t_separate is not None else e.t + 2.0) + 3.0) for e in events]
    rows = []
    for fi, f in enumerate(fl):
        if fi % STRIDE:
            continue
        t = f["t"]
        near = any(a <= t <= b for a, b in ev_ranges)
        rec = dict(t=t, near=near)
        ex0 = L.export_frame(f["tracks"], t, "0a")
        if not ex0:
            continue
        for lv in ("0a", "2a", "2b", "2c", "2h"):
            ex = ex0 if lv == "0a" else L.export_frame(f["tracks"], t, lv)
            rec[lv] = L.frame_areas(ex)
        for k in KGRID:
            rec["1b@%g" % k] = L.frame_areas(L.export_frame(f["tracks"], t, "1b", kappa=k))
        rows.append(rec)
    pickle.dump(rows, open(os.path.join(OUT, "kappa_%s.pkl" % name), "wb"))
    return name


def interp_kappa(ks, areas, target):
    """kappa at which the (monotone) mean area curve reaches target (log-log linear interpolation); nan if outside the grid."""
    ks, areas = np.array(ks), np.array(areas)
    if target < areas[0] or target > areas[-1]:
        return float("nan")
    return float(np.exp(np.interp(np.log(target), np.log(areas), np.log(ks))))


def solve():
    rows = []
    for f in sorted(glob.glob(os.path.join(OUT, "kappa_*.pkl"))):
        rows += [dict(r, run=os.path.basename(f)[6:-4]) for r in pickle.load(open(f, "rb"))]
    res = {}
    lines = []
    lines.append("frames with >= 1 exported track (every %d-th replay frame): %d (near events %d) in %d runs" % (
        STRIDE, len(rows), sum(r["near"] for r in rows), len(set(r["run"] for r in rows))))
    for mi, mname in enumerate(("A_chi (swept union over the horizon, PRIMARY)", "A_plan (same with +0.55 m radii)", "A_step (mean over steps of the per-step union)")):
        key = ("A_chi", "A_plan", "A_step")[mi]
        lines.append("\n== metric %s" % mname)
        for subset in ("all", "near"):
            sel = [r for r in rows if subset == "all" or r["near"]]
            if not sel:
                continue
            mean = {lv: float(np.mean([r[lv][mi] for r in sel])) for lv in ("0a", "2a", "2b", "2c", "2h")}
            mean1b = [float(np.mean([r["1b@%g" % k][mi] for r in sel])) for k in KGRID]
            lines.append(" frames %s (n=%d): mean area [m^2]  0a %.1f | 2a %.1f (x%.3f) | 2b %.1f | 2c %.1f | 2h %.1f (x%.3f)   1b by kappa: %s" % (
                subset, len(sel), mean["0a"], mean["2a"], mean["2a"] / mean["0a"], mean["2b"], mean["2c"], mean["2h"], mean["2h"] / mean["0a"],
                ", ".join("%g:%.1f" % (k, a) for k, a in zip(KGRID, mean1b))))
            for tgt in ("2a", "2h", "2c", "2b"):
                kap = interp_kappa(KGRID, mean1b, mean[tgt])
                res["%s|%s|%s" % (key, subset, tgt)] = kap
                lines.append("   kappa(1b) with the same mean area as %s: %s" % (tgt, "%.3f" % kap if kap == kap else "outside grid [1, 8] (target area below 1b(kappa=1)=0a)" if mean[tgt] < mean1b[0] else "outside grid"))
    res["kappa_default"] = 2.0
    json.dump(res, open(os.path.join(OUT, "kappa.json"), "w"), indent=1)
    open(os.path.join(L.OUTDIR, "report_kappa.txt"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    if sys.argv[1] == "run":
        with Pool(int(os.environ.get("NPROC", "6"))) as p:
            for n in p.imap_unordered(one, [(n, c.strip()) for n, c in L.read_runs()]):
                print("done", n, flush=True)
    else:
        solve()
