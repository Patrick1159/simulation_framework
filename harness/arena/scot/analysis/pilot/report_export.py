#!/usr/bin/env python3
"""Task 1 report from out/export_*.pkl.  usage: report_export.py [--per-run] > report_export.txt"""
import glob
import os
import pickle
import sys
from collections import defaultdict

import numpy as np

import pilot_lib as L

PER_RUN = "--per-run" in sys.argv


def q(a, p):
    return float(np.percentile(a, p)) if len(a) else float("nan")


def load():
    return {os.path.basename(f)[7:-4]: pickle.load(open(f, "rb")) for f in sorted(glob.glob(os.path.join(L.OUTDIR, "out", "export_*.pkl")))}


def per_level_frames(res_list, lv):
    ps, tr, ac, ap, near, drop, a0 = [], [], [], [], [], [], []
    for r in res_list:
        rows = [x for x in r["frame_rows"] if x[2] == lv]
        base = {x[0]: x for x in r["frame_rows"] if x[2] == "0a"}
        for (fi, t, _lv, n_ps, n_trk, a_c, a_p, nr, dt) in rows:
            ps.append(n_ps)
            tr.append(n_trk)
            drop.append(dt)
            if not np.isnan(a_c):
                ac.append(a_c)
                ap.append(a_p)
                near.append(nr)
                a0.append(base[fi][5])
    return map(np.array, (ps, tr, ac, ap, near, drop, a0))


def main():
    R = load()
    names = list(R)
    print("runs: %d (%s)" % (len(names), ", ".join(names)))
    ev = [(n, e) for n in names for e in R[n]["events"]]
    print("GT crossing events (pair distance minimum < 1.5 m): %d in %d runs; both pedestrians in FOV at the event: %d; decision relevant (labeler, robot = camera pose, ttr <= 4 s): %d"
          % (len(ev), len(set(n for n, _ in ev)), sum(e["both_fov"] for _, e in ev), sum(e["dec"] for _, e in ev)))
    for n, e in ev:
        print("   %-16s ped %d-%d t %.1f offset %.2f angle %s tsep %s dec_rel %s min_ttr %.1f" % (
            n, e["a"], e["b"], e["t"], e["off"], "nan" if e["ang"] != e["ang"] else "%.0f" % e["ang"], None if e["tsep"] is None else round(e["tsep"], 1), e["dec"], e["ttr"]))
    allr = [R[n] for n in names]
    print("\n== (1a) pseudo-obstacles per frame (planner slots; limit %d), all %d runs, every replay frame incl. empty ones" % (L.MAX_OBST, len(names)))
    print("level | mean  p95  max | frames>12 | frames with dropped tracks (topk_nearest) | exported tracks/frame mean | A_chi mean/p95/max [m^2] | A_chi / A_chi(0a) mean, p95 | A_plan mean")
    for lv in L.LEVELS:
        ps, tr, ac, ap, near, drop, a0 = per_level_frames(allr, lv)
        ratio = ac[a0 > 0] / a0[a0 > 0]
        print("%-5s | %.2f %.0f %.0f | %d (%.2f %%) | %d | %.2f | %.1f %.1f %.1f | %.2f %.2f | %.1f" % (
            lv, ps.mean(), q(ps, 95), ps.max(), (ps > L.MAX_OBST).sum(), 100.0 * (ps > L.MAX_OBST).mean(), (drop > 0).sum(), tr.mean(),
            ac.mean(), q(ac, 95), ac.max(), ratio.mean(), q(ratio, 95), ap.mean()))
    print("\n   restricted to frames in which at least one track is exported at level 0a (planner has something to avoid):")
    for lv in L.LEVELS:
        ps, tr, ac, ap, near, drop, a0 = per_level_frames(allr, lv)
        ps0, tr0, *_ = per_level_frames(allr, "0a")
        m = tr0 > 0
        mm = a0 > 0
        print("   %-5s pseudo-obstacles mean %.2f p95 %.0f max %.0f frames>12 %d | A_chi (stride frames with export) mean %.1f p95 %.1f" % (
            lv, ps[m].mean(), q(ps[m], 95), ps[m].max(), (ps[m] > 12).sum(), ac[mm].mean(), q(ac[mm], 95)))

    print("\n== (1b) per run: pseudo-obstacles per frame mean / p95 / max, frames>12 | A_chi mean [m^2]   (levels in the order %s)" % ",".join(L.LEVELS))
    for n in names:
        parts = []
        for lv in L.LEVELS:
            ps, tr, ac, ap, near, drop, a0 = per_level_frames([R[n]], lv)
            parts.append("%s %.1f/%.0f/%.0f/%d A%.0f" % (lv, ps.mean(), q(ps, 95), ps.max(), (ps > 12).sum(), ac.mean() if len(ac) else float("nan")))
        print("%-16s %s" % (n, " | ".join(parts)))

    print("\n== (2) branches per exported track; which tracks branch.  Exported track-frames = mover tracks with existence > 0.")
    print("tracker modes (M_in) = branches of the track's open episode; 'kept' = pseudo-obstacles after the level's export and eps_h < 1.")
    for lv in L.LEVELS:
        rows = [x for r in allr for x in r["track_rows"] if x[2] == lv]
        print("\nlevel %s: exported track-frames %d" % (lv, len(rows)))
        print("  class           n    M_in>1 (%%)  M_in mean/max | kept mean/max  kept>1 (%%)  | modes dropped by eps_h>=1: track-frames (%%)  mean dropped prob mass")
        for cls in ("ped_enc", "ped_other", "other", "ALL"):
            sel = [x for x in rows if cls == "ALL" or x[4] == cls]
            if not sel:
                continue
            m_in = np.array([x[6] for x in sel]); rcv = np.array([x[7] for x in sel]); kept = np.array([x[8] for x in sel]); dm = np.array([x[9] for x in sel])
            lost = rcv > kept
            print("  %-12s %6d   %5.1f   %.2f/%d | %.2f/%d  %5.1f | %d (%.2f %%)  %.4f" % (
                cls, len(sel), 100.0 * (m_in > 1).mean(), m_in.mean(), m_in.max(), kept.mean(), kept.max(), 100.0 * (kept > 1).mean(),
                lost.sum(), 100.0 * lost.mean(), dm.mean()))
    print("\n  class definition: ped_enc = labelled pedestrian track inside the ambiguity/post-separation window (GT event window, +-), "
          "ped_other = pedestrian track elsewhere, other = no GT pedestrian within 1 m for >= 50 % of frames (wall piece, box, ghost).")
    print("\n== eps_h >= 1 mode drops (planner skips a mode whose eps_h = eps/(M_kept p_h) >= 1)")
    print("level | modes received | modes dropped (%) | track-frames losing ALL modes (r <= eps or p tiny) | track-frames losing SOME modes (kept >= 1) | dropped probability mass per track-frame (mean, max)")
    for lv in L.LEVELS:
        rows = [x for r in allr for x in r["track_rows"] if x[2] == lv]
        rcv = np.array([x[7] for x in rows]); kept = np.array([x[8] for x in rows]); dm = np.array([x[9] for x in rows])
        print("  %-3s | %d | %d (%.2f %%) | %d (%.2f %%) | %d (%.2f %%) | %.5f, %.3f" % (
            lv, rcv.sum(), (rcv - kept).sum(), 100.0 * (rcv - kept).sum() / rcv.sum(), (kept == 0).sum(), 100.0 * (kept == 0).mean(),
            ((kept > 0) & (rcv > kept)).sum(), 100.0 * ((kept > 0) & (rcv > kept)).mean(), dm.mean(), dm.max()))
    print("\n== IMM-like inflation checks (relative to the same track-frame at level 0a)")
    base0 = {}
    for r in allr:
        for x in r["track_rows"]:
            if x[2] == "0a":
                base0[(r["name"], x[0], x[3])] = x
    for lv in L.LEVELS:
        ratios, nbr_other, nbr_ped, wide = [], 0, 0, 0
        for r in allr:
            for x in r["track_rows"]:
                if x[2] != lv or x[8] == 0:
                    continue
                b0 = base0.get((r["name"], x[0], x[3]))
                if b0 is not None and b0[11] > 0:
                    ratios.append(x[11] / b0[11])
                if x[8] > 1:
                    if x[4] == "other":
                        nbr_other += 1
                    else:
                        nbr_ped += 1
        ratios = np.array(ratios)
        mx = max((x[8] for r in allr for x in r["track_rows"] if x[2] == lv), default=0)
        print("  %-3s kept-mode track-frames with > 1 kept mode: pedestrian tracks %d, NON-pedestrian tracks %d; max kept modes per track %d; "
              "largest chi-scaled semi-axis at 6 s relative to 0a: median %.2f p95 %.2f max %.2f; track-frames with > 1.5x: %d (%.2f %%)" % (
                  lv, nbr_ped, nbr_other, mx, np.median(ratios), q(ratios, 95), ratios.max(), (ratios > 1.5).sum(), 100.0 * (ratios > 1.5).mean()))
    m6 = np.array([x[11] for r in allr for x in r["track_rows"] if x[2] == "0a" and x[8] > 0])
    print("  (reference: level 0a itself has chi-scaled major semi-axis at 6 s median %.2f m, p95 %.2f, max %.2f - CV growth with sigma_a 0.15, tracker velocity variance and chi = 5.99)" % (np.median(m6), q(m6, 95), m6.max()))
    print("\n  non-pedestrian exported tracks (level 0a): per run track ids and frames")
    for n in names:
        tid = defaultdict(int)
        for x in R[n]["track_rows"]:
            if x[2] == "0a" and x[4] == "other":
                tid[x[3]] += 1
        if tid:
            print("   %-16s %s" % (n, ", ".join("trk %d: %d frames" % kv for kv in sorted(tid.items()))))
    print("\n  tracker-side branching of tracks that are NOT exported (non-movers; shielded by the mover gate), frames of the replay with an open episode:")
    # from frame stats of replay
    for n in names:
        fr = np.atleast_1d(np.genfromtxt(os.path.join(L.REPLAY, n + ".csv.frames.csv"), delimiter=",", names=True))
        print("   %-16s open-episode frames %4d / %4d, max episodes %d, max branches %d" % (n, int((fr["n_episodes_open"] > 0).sum()), len(fr), int(fr["n_episodes_open"].max()), int(fr["n_branches"].max())))


if __name__ == "__main__":
    main()
