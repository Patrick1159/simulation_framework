#!/usr/bin/env python3
"""SAKF pilot, stage 3 (laptop or host python: numpy, scipy, pandas, matplotlib).
usage: sakf_analyze.py DATA_DIR OUT_DIR
DATA_DIR/<bag>/{meas.csv,poses.csv} from sakf_masks.py.

Frames: optical (x right, y down, z fwd) -> legacy camera frame p_leg = [z, -x, -y] (RERUN_RECIPE.md, geometry-derived)
-> mocap world p_w = T_cam + R_pose * C * p_leg with C = correction_mat of GT_NOKOV.py (the same chain that made the archived
*_GT_camera_frame.csv: P_cam = (R_pose C)^-1 (P_w - T)). GT = /human_pose_k recomputed from the bag with that formula (equal to
the archived GT csv by construction; checked in check_gt_csv()).
Errors are horizontal (world x,y), then rotated into camera-heading axes (depth, lateral) for the bias split.
"""
import sys, json, os
import numpy as np, pandas as pd
from scipy.spatial.transform import Rotation as Rot, Slerp
from scipy.optimize import linear_sum_assignment
from scipy.ndimage import gaussian_filter1d
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

FX, PX = 605.3289, 325.5772
C = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])
GATE = 1.0
BAGS = {"pure_transverse_1": 1, "occlusion": 1, "multi_2": 3}
KF_Q, KF_R, KF_P0, KF_MAXGAP, VMAX = 0.01, 0.1, 1.0, 0.7, 5.0
data_dir, out_dir = sys.argv[1], sys.argv[2]
MEAS = sys.argv[3] if len(sys.argv) > 3 else "meas.csv"      # round 2: meas_r2.csv
SUF = sys.argv[4] if len(sys.argv) > 4 else ""                # round 2: "_r2" -> results_r2.json, fig2_<bag>.png


def load_pose(df, name):
    d = df[df.name == name].drop_duplicates("t_hdr").sort_values("t_hdr")
    return d.t_hdr.values, d[["x", "y", "z"]].values, Rot.from_quat(d[["qx", "qy", "qz", "qw"]].values)


def interp_pos(t, p, tq):
    return np.stack([np.interp(tq, t, p[:, i]) for i in range(3)], 1)


def kf_run(ts, zs):
    """v1 ObstacleTracker KF (6-state CV in 3D; here 2D horizontal): Q=0.01 I, R=0.1 I, P0=I, A(dt) with the real dt,
    first update seeds velocity from the finite difference of the two measurements (clamped 5 m/s), estimate() = predict+update.
    A gap > KF_MAXGAP (MAX_TRACKER_AGE 0.7 s) re-initialises the track. Returns arrays pos(N,2), vel(N,2), valid(N)."""
    n = len(ts); pos = np.full((n, 2), np.nan); vel = np.full((n, 2), np.nan); ok = np.zeros(n, bool)
    x = None
    for i in range(n):
        z = zs[i]
        if x is None or ts[i] - ts[i - 1] > KF_MAXGAP:
            x = np.r_[z, 0, 0]; P = np.eye(4) * KF_P0; first = True; pos[i] = z; continue
        dt = ts[i] - ts[i - 1]
        if dt <= 0: dt = 0.033
        if first:
            v = (z - x[:2]) / dt
            if np.linalg.norm(v) > VMAX: v = v / np.linalg.norm(v) * VMAX
            x[2:] = v; first = False
        A = np.eye(4); A[0, 2] = A[1, 3] = dt
        x = A @ x; P = A @ P @ A.T + np.eye(4) * KF_Q
        H = np.zeros((2, 4)); H[0, 0] = H[1, 1] = 1
        S = KF_R * np.eye(2) + H @ P @ H.T; K = P @ H.T @ np.linalg.inv(S)
        x = x + K @ (z - H @ x); P = (np.eye(4) - K @ H) @ P
        pos[i] = x[:2]; vel[i] = x[2:]; ok[i] = True
    return pos, vel, ok


def gt_velocity(t, p):
    """mocap horizontal velocity: resample uniformly at 200 Hz, Gaussian smoothing sigma 0.03 s, centred difference over 0.2 s."""
    fs = 200.0; tu = np.arange(t[0], t[-1], 1 / fs)
    pu = np.stack([np.interp(tu, t, p[:, i]) for i in range(2)], 1)
    ps = gaussian_filter1d(pu, 0.03 * fs, axis=0, mode="nearest")
    h = int(round(0.1 * fs)); v = np.full_like(ps, np.nan)
    v[h:-h] = (ps[2 * h:] - ps[:-2 * h]) / 0.2
    return tu, v


def stats(e):
    n = np.linalg.norm(e, axis=1)
    return dict(n=int(len(n)), p50=float(np.percentile(n, 50)) if len(n) else np.nan, p90=float(np.percentile(n, 90)) if len(n) else np.nan)


res = {}
for bag, nh in BAGS.items():
    me = pd.read_csv(f"{data_dir}/{bag}/{MEAS}"); po = pd.read_csv(f"{data_dir}/{bag}/poses.csv")
    tc, pc, Rc = load_pose(po, "/camera/current_pose")
    # pose deviation windows (static camera assumed by the audit): frames where the pose differs from the bag median by >3 cm or >3 deg
    med_p = np.median(pc, 0); Rmed = Rc[len(Rc) // 2]
    dev_pos = np.linalg.norm(pc - med_p, axis=1); dev_rot = np.degrees((Rmed.inv() * Rc).magnitude())
    dev = (dev_pos > 0.03) | (dev_rot > 3.0)
    print(bag, "camera pose msgs", len(tc), "deviating", dev.mean().round(3), "max pos dev cm", dev_pos.max() * 100, "max rot dev", dev_rot.max())
    frames = np.array(sorted(me.t.unique()))
    sl = Slerp(tc, Rc)
    fq = np.clip(frames, tc[0], tc[-1])
    Rf = sl(fq) * Rot.from_matrix(C); Tf = interp_pos(tc, pc, fq)
    dev_f = np.interp(frames, tc, dev.astype(float)) > 0.5
    fidx = {round(t, 6): i for i, t in enumerate(frames)}
    # GT persons in world, at the frame times (None if the nearest mocap sample is > 50 ms away)
    gt = {}
    for k in range(1, nh + 1):
        th, ph, _ = load_pose(po, f"/human_pose_{k}")
        near = np.array([np.min(np.abs(th - t)) for t in frames])
        gt[k] = dict(p=interp_pos(th, ph, frames), ok=near < 0.05, th=th, ph=ph)
    # measurements to world horizontal
    def to_world(opt):  # opt (N,3) optical
        leg = np.stack([opt[:, 2], -opt[:, 0], -opt[:, 1]], 1)
        return leg
    me["fi"] = [fidx[round(t, 6)] for t in me.t]
    box_leg = to_world(me[["cx", "cy", "cz"]].values)
    mask_leg = to_world(me[["mx", "my", "mz"]].values)
    out = {}
    assoc = {m: {} for m in ("box", "mask")}  # method -> (frame, person) -> (world xy, depth/lateral rot)
    yaw = np.arctan2(*(Rf.apply([1, 0, 0])[:, [1, 0]].T))  # camera heading in world
    n_inview = {k: 0 for k in gt}; inview = {k: np.zeros(len(frames), bool) for k in gt}
    for k, g in gt.items():
        pg = g["p"]; leg = Rf.inv().apply(pg - Tf)           # GT in legacy camera frame
        X, Z = -leg[:, 1], leg[:, 0]                          # optical x (right), z (forward)
        u = FX * X / np.maximum(Z, 1e-6) + PX
        inview[k] = g["ok"] & (Z > 0.5) & (Z < 6.0) & (u > 20) & (u < 620)
    for m, leg in (("box", box_leg), ("mask", mask_leg)):
        w = Tf[me.fi.values] + Rf[me.fi.values].apply(leg)   # (N,3) world; NaN rows for missing masks
        for fi in range(len(frames)):
            ks = [k for k in gt if inview[k][fi]]
            rows = np.where((me.fi.values == fi) & np.isfinite(w[:, 0]))[0]
            if not ks or len(rows) == 0: continue
            cost = np.array([[np.linalg.norm(w[r, :2] - gt[k]["p"][fi, :2]) for r in rows] for k in ks])
            a, b = linear_sum_assignment(np.where(cost > GATE, 1e6, cost))
            for i, j in zip(a, b):
                if cost[i, j] <= GATE:
                    e = w[rows[j], :2] - gt[ks[i]]["p"][fi, :2]
                    c, s = np.cos(-yaw[fi]), np.sin(-yaw[fi])
                    eh = np.array([c * e[0] - s * e[1], s * e[0] + c * e[1]])  # (depth, lateral)
                    assoc[m][(fi, ks[i])] = (w[rows[j], :2], e, eh, int(rows[j]))
    n_gt_frames = int(sum(inview[k].sum() for k in gt))
    if not SUF:  # round 1: export the boxes that were matched to a person (selects person boxes for FastSAM tuning)
        mb = me.iloc[[v[3] for v in assoc["box"].values()]][["t", "det_id"]].copy(); mb["person"] = [q[1] for q in assoc["box"]]
        mb.to_csv(f"{data_dir}/{bag}/matched_boxes.csv", index=False)
    # extent (descriptive, no GT): horizontal width of the matched detections, box (x extent of the U-box) vs mask (p2-p98 of x of masked depth pixels)
    if "mw" in me.columns:
        dd = pd.read_csv(f"{data_dir}/{bag}/detections.csv"); me2 = me.merge(dd[["t", "det_id", "width"]], on=["t", "det_id"], how="left", suffixes=("", "_box"))
        wb = me2.width.values if "width" in me2 else None
        ks = [v[3] for v in assoc["mask"].values()]
        out["extent"] = dict(n=len(ks), box_width_p50=float(np.nanmedian(me2.width.values[ks])), box_width_p10=float(np.nanpercentile(me2.width.values[ks], 10)), box_width_p90=float(np.nanpercentile(me2.width.values[ks], 90)),
                             mask_width_p50=float(np.nanmedian(me2.mw.values[ks])), mask_width_p10=float(np.nanpercentile(me2.mw.values[ks], 10)), mask_width_p90=float(np.nanpercentile(me2.mw.values[ks], 90)),
                             frac_box_in_045_060=float(np.mean((me2.width.values[ks] >= 0.45) & (me2.width.values[ks] <= 0.60))), frac_mask_in_045_060=float(np.mean((me2.mw.values[ks] >= 0.45) & (me2.mw.values[ks] <= 0.60))))
    rows_out = {}
    for sub in ("all", "paired", "no_pose_dev"):
        for m in ("box", "mask"):
            keys = list(assoc[m].keys())
            if sub == "paired": keys = [q for q in keys if q in assoc["box"] and q in assoc["mask"]]
            if sub == "no_pose_dev": keys = [q for q in keys if not dev_f[q[0]]]
            eh = np.array([assoc[m][q][2] for q in keys]).reshape(-1, 2)
            bias = np.median(eh, 0) if len(eh) else np.array([np.nan, np.nan])
            st = dict(raw=stats(eh), bias_depth=float(bias[0]), bias_lat=float(bias[1]), unbiased=stats(eh - bias))
            if len(eh):
                st["unbiased"]["mad"] = float(np.median(np.abs(np.linalg.norm(eh - bias, axis=1) - np.median(np.linalg.norm(eh - bias, axis=1)))))
            st["det_rate"] = len(keys) / n_gt_frames if sub == "all" and n_gt_frames else None
            rows_out[f"{sub}/{m}"] = st
    out.setdefault("n_gt_inview_person_frames", n_gt_frames)
    out["pose_dev_frame_frac"] = float(dev_f.mean())
    out["q1"] = rows_out
    # ---- Q2: per person track, KF on box vs mask measurements (oracle association, zero delay) ----
    q2 = {}
    for sub in ("paired", "no_pose_dev"):
        acc = {m: dict(pe=[], pe_raw=[], ve=[], n=0) for m in ("box", "mask")}
        for k in gt:
            fr = sorted(q[0] for q in assoc["box"] if q[1] == k and q in assoc["mask"])   # frames with both measurements
            if len(fr) < 5: continue
            if sub == "no_pose_dev": fr = [f for f in fr if not dev_f[f]]
            if len(fr) < 5: continue
            fr = np.array(fr); ts = frames[fr]
            tu, vg = gt_velocity(gt[k]["th"], gt[k]["ph"][:, :2])
            vgt = np.stack([np.interp(ts, tu, np.nan_to_num(vg[:, i])) for i in range(2)], 1)
            vok = np.isfinite(np.interp(ts, tu, vg[:, 0], left=np.nan, right=np.nan))
            for m in ("box", "mask"):
                z = np.array([assoc[m][(f, k)][0] for f in fr])
                pos, vel, ok = kf_run(ts, z)
                sel = ok & vok
                acc[m]["pe_raw"].append(pos[sel] - gt[k]["p"][fr][sel, :2]); acc[m]["ve"].append(vel[sel] - vgt[sel])
        for m in ("box", "mask"):
            pe = np.concatenate(acc[m]["pe_raw"]) if acc[m]["pe_raw"] else np.zeros((0, 2)); ve = np.concatenate(acc[m]["ve"]) if acc[m]["ve"] else np.zeros((0, 2))
            b = np.median(pe, 0) if len(pe) else np.zeros(2)
            q2[f"{sub}/{m}"] = dict(n=int(len(pe)), pos_rmse_raw=float(np.sqrt((pe ** 2).sum(1).mean())) if len(pe) else np.nan,
                                    pos_rmse_unbiased=float(np.sqrt(((pe - b) ** 2).sum(1).mean())) if len(pe) else np.nan,
                                    vel_rmse=float(np.sqrt((ve ** 2).sum(1).mean())) if len(ve) else np.nan)
    out["q2"] = q2
    res[bag] = out
    # ---- figure ----
    fig, axs = plt.subplots(nh, 1, figsize=(10, 2.6 * nh + 0.8), sharex=True, squeeze=False)
    t0 = frames[0]
    for ax, k in zip(axs[:, 0], gt):
        for m, col in (("box", "tab:blue"), ("mask", "tab:red")):
            q = sorted(q for q in assoc[m] if q[1] == k)
            if not q: continue
            eh = np.array([assoc[m][x][2] for x in q]); b = np.median(eh, 0)
            ax.plot(frames[[x[0] for x in q]] - t0, np.linalg.norm(eh - b, axis=1), ".", ms=2.5, color=col, label=f"{m} (bias removed, median {np.linalg.norm(b)*100:.0f} cm)")
        # shade: GT in view but no box match; pose deviation
        miss = inview[k] & np.array([(f, k) not in assoc["box"] for f in range(len(frames))])
        ax.fill_between(frames - t0, 0, 1, where=miss, color="orange", alpha=0.25, transform=ax.get_xaxis_transform(), label="in view, no box match")
        ax.fill_between(frames - t0, 0, 1, where=dev_f, color="grey", alpha=0.3, transform=ax.get_xaxis_transform(), label="camera pose off median")
        ax.set_ylim(0, 0.6); ax.set_ylabel(f"person {k}\nhoriz. error [m]"); ax.legend(loc="upper right", fontsize=7)
    axs[-1, 0].set_xlabel("time since first frame [s]"); axs[0, 0].set_title(f"{bag}: horizontal position error vs mocap, box vs FastSAM-mask centroid")
    if bag == "occlusion":
        import json as _j
        p = os.path.join(data_dir, "occlusion_obstacles.json")
        if os.path.exists(p):
            for s in _j.load(open(p))["appear_timezone"]:
                a, b = [float(x) for x in s.split("-")]
                axs[0, 0].axvspan(a - t0, b - t0, color="green", alpha=0.08)
    fig.tight_layout(); fig.savefig(f"{out_dir}/fig{'2' if SUF else ''}_{bag}.png", dpi=130); plt.close(fig)
json.dump(res, open(f"{out_dir}/results{SUF}.json", "w"), indent=1)
print(json.dumps(res, indent=1))
