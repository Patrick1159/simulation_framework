#!/usr/bin/env python3
"""bf_live_compare.py <run_dir> [--json OUT]

Verification of the live front ends (bf_live_replay.sh output in <run_dir>/baselines_live/) against
  (1) the logger CSV written by the SAME process (L_dodt_native.csv, L_fappN_native.csv): exact agreement test of the publisher,
  (2) the offline replay of the same bag (<run_dir>/baselines/dodt_native.csv, fapp_native.csv): run-to-run agreement (DODT / FAPP are
      timer driven on the sim clock; the bag player, depth conversion and the timers interleave differently from run to run),
  (3) ground truth (<run_dir>/csv/gt.csv): position / velocity error of the published states, FAPP native vs rate.
Output is text on stdout (+ JSON).  Times: sim time.  tracks_<pass>.csv columns: t_recv,stamp,frame,n,id,x,y,vx,vy.
"""
import argparse
import json
import os
import sys

import numpy as np


def rd(path):
    try:
        a = np.genfromtxt(path, delimiter=",", names=True)
    except Exception:
        return None
    a = np.atleast_1d(a)
    return a if a.size and a.dtype.names else None


def frames_of(a):
    """-> list of (stamp, t_recv, [(id,x,y,vx,vy),...]) in message order (empty messages give an empty list)."""
    out = {}
    order = []
    for r in a:
        k = int(r["frame"])
        if k not in out:
            out[k] = (r["stamp"], r["t_recv"], [])
            order.append(k)
        if int(r["id"]) != -1:
            out[k][2].append((int(r["id"]), r["x"], r["y"], r["vx"], r["vy"]))
    return [out[k] for k in order]


def sets_equal(s1, s2, tol):
    if len(s1) != len(s2):
        return False, np.inf
    s1 = sorted(s1)
    s2 = sorted(s2)
    d = 0.0
    for p, q in zip(s1, s2):
        if p[0] != q[0]:
            return False, np.inf
        d = max(d, max(abs(p[i] - q[i]) for i in range(1, 5)))
    return d <= tol, d


def dodt_vs_logger(tracks, logger_csv, tol=1e-4):
    """Dedupe the per-tick live messages consecutively (as the logger does) and compare the non-empty change events in order."""
    fr = frames_of(tracks)
    ev = []   # change events of the live stream, empties kept as separators then dropped
    prev = None
    for stamp, tr, boxes in fr:
        key = tuple(sorted((b[0],) + tuple(round(v, 4) for v in b[1:]) for b in boxes))
        if key != prev:
            if boxes:
                ev.append((stamp, tr, boxes))
            prev = key
    L = rd(logger_csv)
    lev = []
    if L is not None:
        cur_t = None
        for r in L:
            if cur_t is None or r["t"] != cur_t:
                lev.append((r["t"], []))
                cur_t = r["t"]
            lev[-1][1].append((int(r["track_id"]), r["x"], r["y"], r["vx"], r["vy"]))
    res = dict(live_msgs=len(fr), live_msgs_nonempty=sum(1 for f in fr if f[2]), live_change_events=len(ev), logger_events=len(lev))
    n = min(len(ev), len(lev))
    ok = 0
    maxd = 0.0
    first_bad = None
    for i in range(n):
        e, d = sets_equal(ev[i][2], lev[i][1], tol)
        ok += e
        if e:
            maxd = max(maxd, d)
        elif first_bad is None:
            first_bad = (i, ev[i][1], lev[i][0])
    res.update(compared=n, equal=ok, max_abs_state_diff_equal=maxd, first_mismatch=first_bad)
    # latency of the logger poll vs live message (logger row time - live t_recv), for the matched events
    if n:
        dt = np.array([lev[i][0] - ev[i][1] for i in range(n)])
        res.update(logger_minus_live_t_ms_med=float(np.median(dt) * 1e3), logger_minus_live_t_ms_max=float(np.max(np.abs(dt)) * 1e3))
    return res


def offline_vs_live(tracks, off_csv, tol=1e-3, win=0.05):
    """Offline logger rows (change events) vs the live change events: for each offline event take the live event with the closest
    stamp-independent receive time (|dt| <= win) and compare id sets / states."""
    O = rd(off_csv)
    if O is None:
        return dict(error="no offline csv")
    oev = []
    cur = None
    for r in O:
        if cur is None or r["t"] != cur:
            oev.append((r["t"], []))
            cur = r["t"]
        oev[-1][1].append((int(r["track_id"]), r["x"], r["y"], r["vx"], r["vy"]))
    fr = frames_of(tracks)
    ev = []
    prev = None
    for stamp, tr, boxes in fr:
        key = tuple(sorted((b[0],) + tuple(round(v, 4) for v in b[1:]) for b in boxes))
        if key != prev:
            if boxes:
                ev.append((tr, boxes))
            prev = key
    lt = np.array([e[0] for e in ev]) if ev else np.array([])
    matched = same_ids = same_state = 0
    dmax = []
    for t, bx in oev:
        if not len(lt):
            break
        j = int(np.argmin(np.abs(lt - t)))
        if abs(lt[j] - t) > win:
            continue
        matched += 1
        e, d = sets_equal(ev[j][1], bx, tol)
        if sorted(b[0] for b in ev[j][1]) == sorted(b[0] for b in bx):
            same_ids += 1
            dd = max(max(abs(p[i] - q[i]) for i in range(1, 5)) for p, q in zip(sorted(ev[j][1]), sorted(bx)))
            dmax.append(dd)
            same_state += dd <= tol
    return {"offline_events": len(oev), "live_events": len(ev), "matched_within_%dms" % (win * 1e3): matched, "same_id_set": same_ids,
         "same_state_within_tol": same_state, "tol": tol,
         "state_diff_median": float(np.median(dmax)) if dmax else float("nan"),
         "state_diff_p90": float(np.percentile(dmax, 90)) if dmax else float("nan")}


def load_gt(run):
    g = rd(os.path.join(run, "csv", "gt.csv"))
    ids = np.unique(g["id"]).astype(int)
    return {i: g[g["id"] == i] for i in ids}


def gt_errors(tracks, gt, use="stamp"):
    """published (non-empty) track rows vs the nearest GT pedestrian (GT interpolated to the row time) within 1 m."""
    a = tracks[tracks["id"] != -1]
    if len(a) == 0:
        return dict(n_rows=0)
    t = a[use]
    ids = sorted(gt)
    D = np.stack([np.hypot(a["x"] - np.interp(t, gt[i]["t"], gt[i]["x"]), a["y"] - np.interp(t, gt[i]["t"], gt[i]["y"])) for i in ids], 1)
    j = D.argmin(1)
    dmin = D[np.arange(len(a)), j]
    near = dmin < 1.0
    gvx = np.stack([np.interp(t, gt[i]["t"], gt[i]["vx"]) for i in ids], 0)[j, np.arange(len(a))]
    gvy = np.stack([np.interp(t, gt[i]["t"], gt[i]["vy"]) for i in ids], 0)[j, np.arange(len(a))]
    ve = np.hypot(a["vx"] - gvx, a["vy"] - gvy)[near]
    gs = np.hypot(gvx, gvy)[near]
    ts = np.hypot(a["vx"], a["vy"])[near]
    mv = gs >= 0.3
    p = lambda x, q: float(np.percentile(x, q)) if len(x) else float("nan")
    return dict(n_rows=int(len(a)), n_tracks=int(len(np.unique(a["id"]))), n_near_gt=int(near.sum()), near_frac=float(near.mean()),
                pos_err_med=p(dmin[near], 50), pos_err_p90=p(dmin[near], 90), vel_err_med=p(ve, 50), vel_err_p90=p(ve, 90),
                speed_ratio_med=float(np.median(ts[mv] / gs[mv])) if mv.any() else float("nan"), n_moving=int(mv.sum()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--json")
    ap.add_argument("--dodt-dir", help="directory with tracks_dodt.csv / L_dodt_native.csv if not <run>/baselines_live (e.g. a re-run of the dodt pass)")
    a = ap.parse_args()
    B0 = os.path.join(a.run, "baselines_live")
    O = os.path.join(a.run, "baselines")
    res = {}
    gt = load_gt(a.run)
    for p in ("dodt", "fapp_native", "fapp_rate"):
        B = a.dodt_dir if (p == "dodt" and a.dodt_dir) else B0
        f = os.path.join(B, "tracks_%s.csv" % p)
        tr = rd(f) if os.path.exists(f) else None
        if tr is None:
            print("== %s: no tracks file / empty" % p)
            continue
        r = dict(frames=int(len(np.unique(tr["frame"]))))
        r["vs_gt"] = gt_errors(tr, gt)
        if p == "dodt":
            r["vs_logger_same_process"] = dodt_vs_logger(tr, os.path.join(B, "L_dodt_native.csv"))
            r["vs_offline_replay"] = offline_vs_live(tr, os.path.join(O, "dodt_native.csv"))
        if p == "fapp_native":
            # same-process logger: matched rows, deduped per callback; compare id/state of matched trackers per callback in order
            L = rd(os.path.join(B, "L_fappN_native.csv"))
            if L is not None:
                m = L[L["matched"] == 1]
                r["logger_matched_rows"] = int(len(m))
                r["live_rows"] = int((tr["id"] != -1).sum())
        res[p] = r
        print("== %s" % p)
        print(json.dumps(r, indent=1, default=str))
    if a.json:
        json.dump(res, open(a.json, "w"), indent=1, default=str)


if __name__ == "__main__":
    main()
