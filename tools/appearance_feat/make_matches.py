#!/usr/bin/env python3
"""Appearance-feature study, stage 0 (laptop or host python: numpy scipy pandas).
usage: make_matches.py PILOT_DATA_DIR OUT_DIR
Re-uses the geometry of tools/sakf_pilot/sakf_analyze.py (read only, not imported) to get, per frame, the Hungarian match
(gate 1.0 m, box centre vs mocap head marker, horizontal world xy) between U-depth boxes (detections.csv) and the
in-view mocap persons. Writes OUT_DIR/<bag>/matches.csv: t, det_id, person, dist, peak, mask_iou, plus
OUT_DIR/<bag>/inview.csv: t, person, inview(0/1), matched(0/1)  (for gap / re-acquisition bookkeeping).
"""
import sys, os
import numpy as np, pandas as pd
from scipy.spatial.transform import Rotation as Rot, Slerp
from scipy.optimize import linear_sum_assignment

FX, PX = 605.3289, 325.5772
C = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])
GATE = 1.0
BAGS = {"pure_transverse_1": 1, "occlusion": 1, "multi_2": 3}
data_dir, out_dir = sys.argv[1], sys.argv[2]


def load_pose(df, name):
    d = df[df.name == name].drop_duplicates("t_hdr").sort_values("t_hdr")
    return d.t_hdr.values, d[["x", "y", "z"]].values, Rot.from_quat(d[["qx", "qy", "qz", "qw"]].values)


for bag, nh in BAGS.items():
    me = pd.read_csv(f"{data_dir}/{bag}/meas.csv"); de = pd.read_csv(f"{data_dir}/{bag}/detections.csv")
    po = pd.read_csv(f"{data_dir}/{bag}/poses.csv")
    de["tk"] = de.t.round(6); me["tk"] = me.t.round(6)
    de = de.merge(me[["tk", "det_id", "iou"]], on=["tk", "det_id"], how="left")
    tc, pc, Rc = load_pose(po, "/camera/current_pose")
    frames = np.array(sorted(de.t.unique()))
    fq = np.clip(frames, tc[0], tc[-1])
    Rf = Slerp(tc, Rc)(fq) * Rot.from_matrix(C)
    Tf = np.stack([np.interp(fq, tc, pc[:, i]) for i in range(3)], 1)
    fidx = {round(t, 6): i for i, t in enumerate(frames)}
    gt = {}
    for k in range(1, nh + 1):
        th, ph, _ = load_pose(po, f"/human_pose_{k}")
        near = np.array([np.min(np.abs(th - t)) for t in frames])
        p = np.stack([np.interp(frames, th, ph[:, i]) for i in range(3)], 1)
        leg = Rf.inv().apply(p - Tf); X, Z = -leg[:, 1], leg[:, 0]
        u = FX * X / np.maximum(Z, 1e-6) + PX
        gt[k] = dict(p=p, inview=(near < 0.05) & (Z > 0.5) & (Z < 6.0) & (u > 20) & (u < 620))
    de["fi"] = [fidx[round(t, 6)] for t in de.t]
    leg = np.stack([de.cz.values, -de.cx.values, -de.cy.values], 1)
    w = Tf[de.fi.values] + Rf[de.fi.values].apply(leg)
    rows = []; iv = []
    for fi in range(len(frames)):
        ks = [k for k in gt if gt[k]["inview"][fi]]
        idx = np.where(de.fi.values == fi)[0]
        matched = set()
        if ks and len(idx):
            cost = np.array([[np.linalg.norm(w[r, :2] - gt[k]["p"][fi, :2]) for r in idx] for k in ks])
            a, b = linear_sum_assignment(np.where(cost > GATE, 1e6, cost))
            for i, j in zip(a, b):
                if cost[i, j] <= GATE:
                    r = de.iloc[idx[j]]
                    rows.append((frames[fi], int(r.det_id), ks[i], cost[i, j], r.peak, r.iou, r.width, r.height)); matched.add(ks[i])
        for k in gt:
            iv.append((frames[fi], k, int(gt[k]["inview"][fi]), int(k in matched)))
    os.makedirs(f"{out_dir}/{bag}", exist_ok=True)
    pd.DataFrame(rows, columns=["t", "det_id", "person", "dist", "peak", "mask_iou", "width", "height"]).to_csv(f"{out_dir}/{bag}/matches.csv", index=False, float_format="%.6f")
    pd.DataFrame(iv, columns=["t", "person", "inview", "matched"]).to_csv(f"{out_dir}/{bag}/inview.csv", index=False, float_format="%.6f")
    m = pd.DataFrame(rows, columns=["t", "det_id", "person", "dist", "peak", "mask_iou", "width", "height"])
    print(bag, "frames", len(frames), "matches", len(m), "per person", m.person.value_counts().sort_index().to_dict(),
          "inview frames", {k: int(gt[k]['inview'].sum()) for k in gt})
