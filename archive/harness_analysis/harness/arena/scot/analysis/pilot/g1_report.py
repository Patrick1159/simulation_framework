#!/usr/bin/env python3
"""G1 report (spec_g1.md phase 2.3): coverage / NEES of the GT future position per export level, ambiguity window vs non-ambiguous,
with BOOTSTRAP CIs OVER EVENTS (resampling GT association events with replacement, not frames; non-ambiguous rows are clustered by
(run, pedestrian)).  Reads out/chain1_*.pkl (chain1.py run), out/kappa.json (kappa_align.py solve), out/kappa_*.pkl, out/export_*.pkl.
usage: g1_report.py > report_g1.txt        env: PILOT_DATA PILOT_OUT NPROC NBOOT(2000)
Paired difference vs 0a and vs the area-aligned 1b are computed on the SAME rows (same frame, track, tau), cluster-bootstrapped."""
import glob, json, os, pickle, sys
from collections import defaultdict
import numpy as np
import pilot_lib as L

OUT = os.path.join(L.OUTDIR, "out")
NB = int(os.environ.get("NBOOT", "2000"))
TAUS = (1.0, 2.0, 4.0, 6.0)
rng = np.random.default_rng(0)


def load_rows():
    rows = []
    for f in sorted(glob.glob(os.path.join(OUT, "chain1_*.pkl"))):
        rows += pickle.load(open(f, "rb"))
    return rows


def event_of(row, evs):
    """cluster id for a row: the (run, event index) of the event window [t_e-1, t_sep] the pedestrian takes part in, else (run, pid)."""
    return None


def main():
    rows = load_rows()
    kj = json.load(open(os.path.join(OUT, "kappa.json")))
    runs = {n: c.strip() for n, c in L.read_runs()}
    evs = {}
    for n, c in runs.items():
        evs[n] = L.run_events(c)
    # cluster ids
    def cid(r):
        run, pid, t, ph = r[2], r[4], r[5], r[6]
        if ph == "amb":
            for i, e in enumerate(evs[run]):
                ts = e.t_separate if e.t_separate is not None else e.t + 2.0
                if pid in (e.ped_a, e.ped_b) and e.t - 1.0 <= t <= ts:
                    return (run, "ev", i)
        return (run, "ped", pid)
    flt = os.environ.get("EVENT_FILTER", "")
    if flt == "cross":   # crossing-type events only: the pair separates again (t_separate known) and meets at > 45 deg (follow / group pairs never separate)
        def ok_event(run, i):
            e = evs[run][i]
            return e.t_separate is not None and e.angle_deg is not None and e.angle_deg >= 45.0
        rows = [r for r in rows if r[6] != "amb" or (cid(r)[1] == "ev" and ok_event(cid(r)[0], cid(r)[2]))]
        print("EVENT_FILTER=cross: ambiguity-window rows restricted to crossing events (separate again, angle >= 45 deg); events kept: %d of %d" % (
            sum(1 for n in evs for i in range(len(evs[n])) if ok_event(n, i)), sum(len(v) for v in evs.values())))
    kap_a = kj.get("A_chi|all|2a")
    kap_a = 1.0 if kap_a is None or kap_a != kap_a else kap_a
    # nearest available 1b variant to the aligned kappa
    k1b = sorted({r[1] for r in rows if r[0] == "1b"})
    ka = min(k1b, key=lambda k: abs(k - kap_a))
    variants = [("0a", 1.0), ("1a", 1.0), ("2a", 1.0), ("1b", ka), ("1b", 2.0), ("2h", 1.0)]
    print("rows %d; aligned kappa (A_chi, all frames, target 2a) = %.3f -> 1b variant kappa %.3f used as area-aligned 1b; 1b kappa 2 = adapter default" % (len(rows), kap_a, ka))
    print("n runs %d, n events %d (ambiguity events: %s)" % (len(runs), sum(len(v) for v in evs.values()), "; ".join("%s:%d" % (n, len(v)) for n, v in evs.items() if v)[:600]))
    idx = defaultdict(dict)   # (phase, tau, variant) -> {(run,trk,pid,t,tau): row}
    for r in rows:
        v = (r[0], r[1])
        if v in variants:
            idx[(r[6], r[7], v)][(r[2], r[3], r[4], r[5])] = r
    def stat(rs, key):
        return float(np.mean([r[key] for r in rs])) if rs else float("nan")
    def boot(keys, fn, clusters):
        """clusters: list of cluster ids per key; fn(list of keys) -> scalar; resample clusters"""
        by = defaultdict(list)
        for k, c in zip(keys, clusters):
            by[c].append(k)
        cl = list(by)
        if len(cl) < 2:
            return float("nan"), float("nan")
        vals = []
        for _ in range(NB):
            pick = rng.integers(0, len(cl), len(cl))
            ks = [k for j in pick for k in by[cl[j]]]
            vals.append(fn(ks))
        return tuple(np.percentile(vals, [2.5, 97.5]))
    for ph, lab in (("amb", "AMBIGUITY WINDOW [t_e-1, t_sep]"), ("post", "POST-SEPARATION"), ("non", "NON-AMBIGUOUS")):
        print("\n===== %s (clusters: events for amb, (run, pedestrian) otherwise; 95%% bootstrap CI) =====" % lab)
        for tau in TAUS:
            base = idx.get((ph, tau, ("0a", 1.0)), {})
            kb = sorted(base)
            if not kb:
                continue
            cl = [cid(base[k]) for k in kb]
            print("tau %.0f s: n rows %d, n clusters %d" % (tau, len(kb), len(set(cl))))
            ref_b = idx.get((ph, tau, ("1b", ka)), {})
            for v in variants:
                d = idx.get((ph, tau, v), {})
                ks = [k for k in kb if k in d]
                if not ks:
                    continue
                c_ = [cid(base[k]) for k in ks]
                cov = lambda kk: np.mean([d[k][8] for k in kk])
                ne = lambda kk: np.mean([d[k][9] for k in kk])
                ar = lambda kk: np.mean([d[k][11] for k in kk])
                cl_ci = boot(ks, cov, c_); ne_ci = boot(ks, ne, c_)
                dcov0 = lambda kk: np.mean([d[k][8] - base[k][8] for k in kk])
                dne0 = lambda kk: np.mean([np.log(d[k][9] + 1e-9) - np.log(base[k][9] + 1e-9) for k in kk]) if False else np.mean([d[k][9] - base[k][9] for k in kk])
                dc_ci = boot(ks, dcov0, c_)
                line = "  %-3s k=%-5.3g coverage %.3f [%.3f,%.3f]  NEES %.2f [%.2f,%.2f]  area %.1f | d-cov vs 0a %+.3f [%+.3f,%+.3f]" % (
                    v[0], v[1], cov(ks), cl_ci[0], cl_ci[1], ne(ks), ne_ci[0], ne_ci[1], ar(ks), dcov0(ks), dc_ci[0], dc_ci[1])
                kk2 = [k for k in ks if k in ref_b]
                if v != ("1b", ka) and kk2:
                    dd = lambda kk: np.mean([d[k][8] - ref_b[k][8] for k in kk])
                    ci = boot(kk2, dd, [cid(base[k]) for k in kk2])
                    line += " | d-cov vs 1b(aligned) %+.3f [%+.3f,%+.3f]" % (dd(kk2), ci[0], ci[1])
                print(line)
    print("\nGate G1 reading rule: 2a / 1a 'beat' 0a and the area-aligned 1b iff the d-cov CI vs 0a AND vs 1b(aligned) in the ambiguity window excludes 0 on the positive side at tau 4 s and 6 s, with NEES not worse.")
    print("2h = hand-built continue/swap hypotheses (pilot_lib.hand_modes), NOT tracker output; shown as reference only.")


if __name__ == "__main__":
    main()
