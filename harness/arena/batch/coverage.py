#!/usr/bin/env python3
"""coverage.py <run_dir> <out.json>: per-episode planner coverage and static false positives (rule of the paper's batch, 2026-11-27):
GT mover frames (speed > 0.3 m/s) inside the camera's 87 deg HFOV and <= 7 m, covered if a planner slot lies within 1 m at the nearest
slot stamp within 0.1 s; static FP = slots farther than 1 m from every GT agent; vis_movers = such mover frames per GT frame."""
import json, sys
import numpy as np, pandas as pd
HFOV = np.deg2rad(87.0) / 2; RMAX = 7.0; VMOV = 0.3; DMATCH = 1.0; DT = 0.1
d, out = sys.argv[1], sys.argv[2]
gall = pd.read_csv(d + "/csv/gt.csv"); sl = pd.read_csv(d + "/csv/slots.csv"); cam = pd.read_csv(d + "/csv/camera_optical.csv")
gt = gall[np.hypot(gall.vx, gall.vy) > VMOV]
i = np.clip(np.searchsorted(cam.t.values, gt.t.values), 0, len(cam) - 1)
dx, dy = gt.x.values - cam.x.values[i], gt.y.values - cam.y.values[i]
ang = np.abs((np.arctan2(dy, dx) - cam.yaw.values[i] + np.pi) % (2 * np.pi) - np.pi)
vis = (np.hypot(dx, dy) <= RMAX) & (ang <= HFOV)
g = gt[vis]
sl = sl[np.isfinite(sl.x)]
st = np.sort(sl.t.unique()); by_t = {t: grp[["x", "y"]].values for t, grp in sl.groupby("t")}
cov = 0
for t, x, y in zip(g.t.values, g.x.values, g.y.values):
    if len(st) == 0: break
    k = np.clip(np.searchsorted(st, t), 0, len(st) - 1)
    if any(abs(st[j] - t) <= DT and np.min(np.hypot(by_t[st[j]][:, 0] - x, by_t[st[j]][:, 1] - y)) <= DMATCH for j in (k - 1, k) if 0 <= j < len(st)):
        cov += 1
gts = np.sort(gall.t.unique()); gby = {t: grp[["x", "y"]].values for t, grp in gall.groupby("t")}
nfp = 0
for t in st:
    p = gby[gts[np.clip(np.searchsorted(gts, t), 0, len(gts) - 1)]]
    nfp += int(sum(np.min(np.hypot(p[:, 0] - sx, p[:, 1] - sy)) > DMATCH for sx, sy in by_t[t]))
json.dump(dict(cov_n=int(cov), mov_n=int(len(g)), fp_slots=int(nfp), slot_msgs=int(len(st)), vis_movers=float(vis.sum() / max(gall.t.nunique(), 1)),
               rule="pilot_ana coverage(): v>0.3, HFOV 87, r<=7, 1 m, 0.1 s"), open(out, "w"), indent=1)
