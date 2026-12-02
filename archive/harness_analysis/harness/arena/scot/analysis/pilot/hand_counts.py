#!/usr/bin/env python3
"""Slot / branching statistics of the HAND-BUILT hypothesis level 2h (continue + swap, pilot_lib.hand_modes) next to 0a and 2a.
2h is NOT tracker output: it shows what the planner would receive if every track with another exported track within 2.5 m carried a
50/50 swap hypothesis (n1_method_design 6: pilot hypotheses may be hand-built).  usage: hand_counts.py > report_hand.txt"""
import os
import sys
from multiprocessing import Pool

import numpy as np

import pilot_lib as L


def one(args):
    name, csvdir = args
    fl, base, fr = L.load_replay(name)
    gt = L.load_gt_arrays(csvdir)
    label = L.label_tracks(base, gt)
    wins = L.event_windows(L.run_events(csvdir))
    out = {lv: dict(ps=[], cls=[]) for lv in ("0a", "2a", "2h")}
    by_t = {round(f["t"] * 1000): f for f in fl}
    for t in fr["t"]:
        f = by_t.get(round(t * 1000), dict(t=t, tracks=[]))
        for lv in out:
            ex = L.export_frame(f["tracks"], t, lv)
            n = 0
            for tr, spec in ex:
                kept, _ = L.spec_kept(spec)
                n += len(kept)
                pid = label.get(tr["id"])
                ph = L.phase_of(wins, pid, t) if pid is not None else "-"
                cls = "ped_enc" if (pid is not None and ph != "non") else ("ped_other" if pid is not None else "other")
                out[lv]["cls"].append((cls, len(kept)))
            out[lv]["ps"].append(n)
    return name, out


if __name__ == "__main__":
    with Pool(int(os.environ.get("NPROC", "6"))) as p:
        res = dict(p.map(one, [(n, c.strip()) for n, c in L.read_runs()]))
    for lv in ("0a", "2a", "2h"):
        ps = np.concatenate([res[n][lv]["ps"] for n in res])
        print("level %s: pseudo-obstacles per frame mean %.2f p95 %.0f max %.0f, frames > 12: %d of %d" % (lv, ps.mean(), np.percentile(ps, 95), ps.max(), (ps > 12).sum(), len(ps)))
        cl = [c for n in res for c in res[n][lv]["cls"]]
        for k in ("ped_enc", "ped_other", "other"):
            xs = np.array([n for c, n in cl if c == k])
            print("   %-9s exported track-frames %5d, kept modes mean %.2f, with 2+ modes %.1f %%" % (k, len(xs), xs.mean(), 100.0 * (xs > 1).mean()))
        worst = sorted(((np.max(res[n][lv]["ps"]), n) for n in res), reverse=True)[:4]
        print("   runs with the highest per-frame demand:", worst)
