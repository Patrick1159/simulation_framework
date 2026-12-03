#!/usr/bin/env python3
"""inj_check.py <run dir with raw.bag> [out.json]: measured error injection of one --inject run (spec 2026-12-02).

Pairs /frontend/tracks_raw (oracle) with /frontend/tracks (perturb_tracks.py output) by header stamp and track id and reports
  n_frames_raw / n_frames_out, track observations, visible fraction (kept / raw), mean hidden run (s) per track,
  per-axis std of the position and velocity offsets, their lag-1 s autocorrelation, and `identical` (passthrough check: every message
  of both topics carries the same tracks with bit-equal states).
Reads the bag with rosbag (message classes generated from the bag's own definitions when umap is not on the path)."""
import json
import math
import sys
from collections import defaultdict

import numpy as np
import rosbag


def states(msg):
    return {tk.id: tuple(tk.modes[0].x) for tk in msg.tracks if tk.modes}


def main():
    run, out = sys.argv[1], (sys.argv[2] if len(sys.argv) > 2 else None)
    raw, pert = {}, {}
    with rosbag.Bag(run.rstrip("/") + "/raw.bag") as b:
        for topic, m, _ in b.read_messages(topics=["/frontend/tracks_raw", "/frontend/tracks"]):
            (raw if topic.endswith("_raw") else pert)[m.header.stamp.to_nsec()] = states(m)
    stamps = sorted(set(raw) & set(pert))
    res = {"run": run, "n_frames_raw": len(raw), "n_frames_out": len(pert), "n_frames_paired": len(stamps)}
    identical = len(raw) == len(pert) and all(raw[s] == pert.get(s) for s in raw)
    res["identical"] = bool(identical)
    obs = kept = 0
    off = defaultdict(list)          # tid -> [(t, dx, dy, dvx, dvy)]
    vis = defaultdict(list)          # tid -> [(t, visible)]
    for s in stamps:
        t = s * 1e-9
        for tid, x in raw[s].items():
            obs += 1
            y = pert[s].get(tid)
            vis[tid].append((t, y is not None))
            if y is not None:
                kept += 1
                off[tid].append((t, y[0] - x[0], y[1] - x[1], y[2] - x[2], y[3] - x[3]))
    res["track_obs"] = obs
    res["visible_fraction"] = kept / obs if obs else float("nan")
    gaps = []
    for tid, v in vis.items():
        run_t0 = None
        for (t, ok) in v:
            if not ok and run_t0 is None:
                run_t0 = t
            elif ok and run_t0 is not None:
                gaps.append(t - run_t0)
                run_t0 = None
    res["n_gaps"] = len(gaps)
    res["mean_gap_s"] = float(np.mean(gaps)) if gaps else None
    allo = np.array([r[1:] for v in off.values() for r in v]) if off else np.zeros((0, 4))
    for k, name in enumerate(("dx", "dy", "dvx", "dvy")):
        res["std_" + name] = float(np.sqrt(np.mean(allo[:, k] ** 2))) if len(allo) else None   # zero-mean process: RMS
    # lag-1 s autocorrelation of dx and dvx, pooled over tracks (pairs of samples 0.95-1.05 s apart)
    for k, name in ((0, "dx"), (2, "dvx")):
        num = den = 0.0
        n = 0
        for v in off.values():
            a = np.array(v)
            if len(a) < 3:
                continue
            j = 0
            for i in range(len(a)):
                while j < len(a) and a[j, 0] < a[i, 0] + 0.95:
                    j += 1
                if j < len(a) and a[j, 0] <= a[i, 0] + 1.05:
                    num += a[i, 1 + k] * a[j, 1 + k]
                    n += 1
            den += float(np.sum(a[:, 1 + k] ** 2))
        res["acf1s_" + name] = (num / n) / (den / sum(len(v) for v in off.values())) if n and den > 0 else None
        res["acf1s_" + name + "_pairs"] = n
    res["expected_acf1s"] = math.exp(-1.0)
    txt = json.dumps(res, indent=1)
    print(txt)
    if out:
        open(out, "w").write(txt)


if __name__ == "__main__":
    main()
