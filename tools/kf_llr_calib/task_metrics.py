#!/usr/bin/env python3
"""Task metrics of the controlled KF iteration (work package V; protocol fixed before any run by .planning/2026-11-24-kf-controlled/plan.md).

Primary
  pred_rmse_1s / pred_N : 1 s horizontal prediction RMSE of the published track rows that are matched to a GT person.  Matching is the per-frame
                          CLEAR-MOT Hungarian of id_metrics.py (1.0 m horizontal gate, frustum, no continuity).  Prediction = position + 1.0 s x the track's
                          published velocity (constant velocity, horizontal components); it is compared with the matched person's GT position at t + 1.0 s
                          (interpolated, valid only inside a GT segment with samples <= --gt-max-gap apart).  A matched row with no GT at t + 1.0 s is skipped
                          (counted in pred_skipped).
  IDTP                  : identity-true matched person-frames (global one-to-one GT identity <-> track id assignment, id_metrics.py).
Secondary
  IDF1, IDSW (default and --continuity), n_ids, ids per person (both), FP rows split into flagged-dynamic (published confidence >= 0.99, i.e. the
  forwarded coarse confidence 1.0; 0.5 = candidate) and all.
EPA (key "epa" in the JSON, extra output; no existing key changes)
  End-to-end Prediction Accuracy at 1 s, ViP3D (CVPR 2023) Eq. 3-4: EPA = (hits - 0.5 FP) / N_GT, with the threshold pair averaged over three scales as in Peri et al. (CVPR 2022) but
  scaled to indoor pedestrians: (tau_cur, tau_fut) in {(0.25, 0.5), (0.5, 1.0), (1.0, 2.0)} m; EPA@1s = mean of the three EPA_k.
  Frames and GT: the same scored frames as above (common frames, GT persons inside the frustum).  A GT person-frame with no GT at t + horizon (outside a GT segment) is excluded from N_GT, from
  the hits and from FP (coordinator brief 2026-11-24: "its matched track is not counted as an FP").  Primary rule ("post"): match against all frustum GT persons, then drop the pairs
  whose GT person is excluded; those tracks are neither hit nor FP.  The alternative ("pre": remove excluded persons before matching, so a track on an excluded person is FP) is
  reported under epa["alt_pre_match"] for reference only.
  Matching: per frame and per tau_cur, one-to-one Hungarian (id_metrics.match: pairs with horizontal distance > tau_cur forbidden, maximum number of matches, then minimum summed distance)
  between all published track rows and the kept GT persons; horizontal axes from the up axis.  Hit = matched pair whose prediction error |x(t) + v(t) horizon - GT(t + horizon)| (horizontal,
  same prediction as pred_rmse_1s) is <= tau_fut.  FP = published rows not matched.  Frames without track output still count their GT persons in N_GT.
  Per tau_cur: coverage = matched person-frames / N_GT, fp_per_frame = FP rows / scored frames; RMSE and median of the 1 s error over matched pairs (reported for every tau_cur, quoted at 1.0 m).
Protocol: common frames (stamps rounded to 1e-4, rows restricted to the stamps of common_frames.csv; frames without output still count their GT persons),
  GT gt_multi3_opt/gt.csv, --up-axis=-y, frustum.
Inputs (--format): fine_tracks (K6 fine_tracks.csv.gz: stamp, track_id, x..z, vx..vz from the log; conf column if present),
                   v1 (tracker_details.csv of the v1 baseline: stamp, tracker_id, x..z, vx..vz, confidence).
Usage: task_metrics.py --tracks X --format fine_tracks|v1 --gt gt.csv --common-frames common_frames.csv --up-axis=-y --json out.json

Option --published-col COL (switch B, legacy/dyntest): only the rows of the tracks file whose column COL is non-zero are scored (K6 fine_tracks `published` = the row left the
  fine stage in /rematch/tracker_details; 1 on every row when legacy/dyntest is off). Without the option nothing changes and the outputs are byte-identical (rows_total = all rows).
  With it, rows_total counts the published rows and the JSON gains published_col and rows_unpublished_dropped.

World-frame mode (--cam-pose CSV; for Arena / simulation runs with a MOVING camera; without the option everything above is unchanged and the outputs are byte-identical)
  --cam-pose CSV : columns stamp (or t), x, y, z, qx, qy, qz, qw = pose of the camera OPTICAL frame (x right, y down, z forward) in the world frame (camera -> world).
  Tracks (positions, velocities) and GT are in the world frame, z up (--up-axis defaults to z and must be z): matching, the 1 s prediction error and all other scoring use the horizontal
  world plane (x, y).  The only use of the camera pose is the visibility rule: at every frame stamp t the GT person position GT(t) is transformed into the optical frame with the pose
  nearest to t (within --cam-tol, default 0.05 s; frames without a pose within the tolerance are dropped from the frame set, tracks and GT alike) and the same frustum rule as before is applied
  (0.2 < z_cam <= --max-depth and |x_cam / z_cam| < img_w / 2 / cam_fx; no vertical test).  GT at t + horizon only needs to exist (no frustum test: it is the target of the prediction).
  Set --cam-fx / --img-w / --max-depth to the simulated camera (Arena: fx 337.22, width 640, max depth 7 m).  The secondary id_metrics keys (IDF1, IDSW, ids) use the same visibility rule.
"""
import argparse
import json
import os
import re
import sys
from types import SimpleNamespace

import numpy as np
import pandas as pd
from scipy import optimize

import id_metrics as im


def load_tracks(path, fmt, published_col=None):
    d = pd.read_csv(path)
    d.columns = [c.strip() for c in d.columns]
    n_dropped = 0
    if published_col is not None:  # score only rows whose flag column is non-zero (K6 fine_tracks `published`, switch B / legacy/dyntest)
        if published_col not in d.columns:
            sys.exit("--published-col %s: no such column in the tracks file (have %s)" % (published_col, list(d.columns)))
        keep_rows = pd.to_numeric(d[published_col], errors="coerce").fillna(0).values != 0
        n_dropped = int((~keep_rows).sum())
        d = d[keep_rows]
    load_tracks.n_unpublished_dropped = n_dropped
    if fmt == "v1":
        d = d.rename(columns={"tracker_id": "track_id", "confidence": "conf"})
    for c in ("stamp", "track_id", "x", "y", "z", "vx", "vy", "vz"):
        if c not in d.columns:
            sys.exit("tracks lack column %s (have %s)" % (c, list(d.columns)))
    if "conf" not in d.columns:
        d["conf"] = np.nan
    return d[["stamp", "track_id", "x", "y", "z", "vx", "vy", "vz", "conf"]].copy()


EPA_THRESHOLDS = ((0.25, 0.5), (0.5, 1.0), (1.0, 2.0))

_gt_at_plain = im.gt_at


class CamPose:
    """Camera optical-frame poses in the world frame, nearest-stamp lookup.  t (K,), pos (K,3), R (K,3,3) with p_world = R p_cam + pos."""

    def __init__(self, t, pos, R):
        o = np.argsort(t)
        self.t, self.pos, self.R = np.asarray(t, float)[o], np.asarray(pos, float)[o], np.asarray(R, float)[o]

    def index(self, stamps, tol):
        """Index of the nearest pose per stamp, -1 where farther than tol seconds."""
        stamps = np.asarray(stamps, float)
        k = np.clip(np.searchsorted(self.t, stamps), 1, len(self.t) - 1) if len(self.t) > 1 else np.zeros(len(stamps), int)
        if len(self.t) > 1:
            k = np.where(np.abs(self.t[k - 1] - stamps) < np.abs(self.t[k] - stamps), k - 1, k)
        return np.where(np.abs(self.t[k] - stamps) <= tol, k, -1)


def quat_to_R(q):
    q = np.asarray(q, float)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)


def load_cam_pose(path):
    d = pd.read_csv(path)
    d.columns = [c.strip() for c in d.columns]
    if "stamp" not in d.columns and "t" in d.columns:
        d = d.rename(columns={"t": "stamp"})
    for c in ("stamp", "x", "y", "z", "qx", "qy", "qz", "qw"):
        if c not in d.columns:
            sys.exit("--cam-pose lacks column %s (have %s)" % (c, list(d.columns)))
    return CamPose(d["stamp"].values, d[["x", "y", "z"]].values, quat_to_R(d[["qx", "qy", "qz", "qw"]].values))


def frustum_visible(P, idx, cam, args):
    """P (n,3) world points, idx (n,) pose index per point (-1 = no pose): True where the point is inside the camera frustum of that pose."""
    out = np.zeros(len(P), dtype=bool)
    ok = (idx >= 0) & np.isfinite(P).all(axis=1)
    if ok.any():
        pc = np.einsum("nji,nj->ni", cam.R[idx[ok]], P[ok] - cam.pos[idx[ok]])  # R^T (p - c)
        tx = args.img_w / 2 / args.cam_fx
        out[ok] = (pc[:, 2] > 0.2) & (pc[:, 2] <= args.max_depth) & (np.abs(pc[:, 0]) < tx * pc[:, 2])
    return out


def gt_now(gdf, frames, args):
    """GT at the frame stamps.  Without args.cam: id_metrics.gt_at (frustum applied by the callers).  World mode: positions of GT persons outside the camera frustum at that stamp are NaN."""
    gts = _gt_at_plain(gdf, frames, args.gt_max_gap)
    cam = getattr(args, "cam", None)
    if cam is None:
        return gts
    idx = cam.index(frames, args.cam_tol)
    return {gid: np.where(frustum_visible(q, idx, cam, args)[:, None], q, np.nan) for gid, q in gts.items()}


def compute_epa(trk, gdf, frames, args, exclude_before_match=True, thresholds=EPA_THRESHOLDS):
    """EPA@horizon (see module docstring).  trk: DataFrame with stamp, track_id, x..z, vx..vz restricted to the scored frames; frames: stamps (as in run())."""
    ha, hb = im.up_horizontal(args.up_axis)
    world = getattr(args, "cam", None) is not None
    gts = gt_now(gdf, frames, args)
    gts_h = _gt_at_plain(gdf, frames + args.horizon, args.gt_max_gap)
    gids = sorted(gts)
    tl, th = gdf["t"].min(), gdf["t"].max()
    sel = (frames >= tl) & (frames <= th)
    tx = args.img_w / 2 / args.cam_fx
    trk = trk.copy()
    trk["fk"] = np.round(trk["stamp"].values * 1e6).astype(np.int64)
    fk_all = np.round(frames * 1e6).astype(np.int64)
    by_frame = {k: g for k, g in trk.groupby("fk")}
    taus_cur = sorted(set(t[0] for t in thresholds))
    acc = {tc: dict(matched=0, fp=0, errs=[], ng=0) for tc in taus_cur}
    for tc in taus_cur:
        acc[tc]["err_all"] = []
    hits = {k: 0 for k in range(len(thresholds))}
    n_frames = int(sel.sum())
    excluded = 0
    kept_total = 0
    for fi in np.where(sel)[0]:
        g_pos, g_fut, g_ok = [], [], []
        for gid in gids:
            p = gts[gid][fi]
            if not np.isfinite(p[0]):
                continue
            z = p[2]
            if not world and not (0.2 < z <= args.max_depth and abs(p[0] / z) < tx):
                continue
            q = gts_h[gid][fi]
            ok = bool(np.isfinite(q[0]))
            if not ok:
                excluded += 1
            g_pos.append(p); g_fut.append(q); g_ok.append(ok)
        g_ok = np.array(g_ok, dtype=bool)
        n_kept = int(g_ok.sum())
        kept_total += n_kept
        for tc in taus_cur:
            acc[tc]["ng"] += n_kept
        h = by_frame.get(fk_all[fi])
        if h is None:
            continue
        h_pos = h[["x", "y", "z"]].values
        h_vel = h[["vx", "vy", "vz"]].values
        nh = len(h_pos)
        if exclude_before_match:
            idx = np.where(g_ok)[0]
        else:
            idx = np.arange(len(g_pos))
        if len(idx):
            gp = np.array(g_pos)[idx]
            gf = np.array(g_fut)[idx]
            D = np.hypot(h_pos[:, ha][:, None] - gp[:, ha][None, :], h_pos[:, hb][:, None] - gp[:, hb][None, :])
        for tc in taus_cur:
            pairs_all = im.match(D, tc) if len(idx) else []
            pairs = [(i, j) for i, j in pairs_all if g_ok[idx[j]]]
            n_excl_tracks = len(pairs_all) - len(pairs)  # "post" only: tracks matched to an excluded person are neither hit nor FP
            acc[tc]["matched"] += len(pairs)
            acc[tc]["fp"] += nh - len(pairs) - n_excl_tracks
            for i, j in pairs:
                pred = (h_pos[i, ha] + args.horizon * h_vel[i, ha], h_pos[i, hb] + args.horizon * h_vel[i, hb])
                e = float(np.hypot(pred[0] - gf[j][ha], pred[1] - gf[j][hb]))
                acc[tc]["err_all"].append(e)
                for k, (tcur, tfut) in enumerate(thresholds):
                    if tcur == tc and e <= tfut:
                        hits[k] += 1
    per_k, epas = [], []
    for k, (tcur, tfut) in enumerate(thresholds):
        a = acc[tcur]
        epa = (hits[k] - 0.5 * a["fp"]) / a["ng"] if a["ng"] else None
        epas.append(epa)
        errs = np.array(a["err_all"])
        per_k.append(dict(tau_cur=tcur, tau_fut=tfut, hits=int(hits[k]), N_FP=int(a["fp"]), N_GT=int(a["ng"]), EPA=epa,
                          matched=int(a["matched"]), coverage=a["matched"] / a["ng"] if a["ng"] else None,
                          fp_per_frame=a["fp"] / n_frames if n_frames else None,
                          rmse_1s=float(np.sqrt(np.mean(errs ** 2))) if len(errs) else None,
                          median_1s=float(np.median(errs)) if len(errs) else None))
    return dict(EPA_1s=float(np.mean(epas)) if all(e is not None for e in epas) else None, exclude_before_match=bool(exclude_before_match),
                horizon=args.horizon, frames_scored=n_frames, N_GT=int(kept_total), excluded_person_frames=int(excluded), per_k=per_k)


def format_epa(e):
    lines = ["EPA@%gs               %.4f   (N_GT %d, excluded person-frames %d, frames %d)" % (e["horizon"], e["EPA_1s"], e["N_GT"], e["excluded_person_frames"], e["frames_scored"])]
    for p in e["per_k"]:
        lines.append("  tau (%.2f, %.2f)  EPA %.4f  hits %d  FP %d  N_GT %d | matched %d  coverage %.4f  FP/frame %.4f  rmse %.4f  median %.4f" % (
            p["tau_cur"], p["tau_fut"], p["EPA"], p["hits"], p["N_FP"], p["N_GT"], p["matched"], p["coverage"], p["fp_per_frame"], p["rmse_1s"], p["median_1s"]))
    return "\n".join(lines)


def run(trk, gdf, frames, args):
    ha, hb = im.up_horizontal(args.up_axis)
    world = getattr(args, "cam", None) is not None
    gts = gt_now(gdf, frames, args)
    gts_h = _gt_at_plain(gdf, frames + args.horizon, args.gt_max_gap)
    gids = sorted(gts)
    tl, th = gdf["t"].min(), gdf["t"].max()
    sel = (frames >= tl) & (frames <= th)
    tx = args.img_w / 2 / args.cam_fx
    trk = trk.copy()
    trk["fk"] = np.round(trk["stamp"].values * 1e6).astype(np.int64)
    fk_all = np.round(frames * 1e6).astype(np.int64)
    by_frame = {k: g for k, g in trk.groupby("fk")}
    err2, errs = [], []
    skipped = 0
    n_gt = n_hyp = n_match = FP = FPdyn = 0
    pair_frames, hyp_frames = {}, {}
    for fi in np.where(sel)[0]:
        g_pos, g_id, g_idx = [], [], []
        for gid in gids:
            p = gts[gid][fi]
            if not np.isfinite(p[0]):
                continue
            z = p[2]
            if not world and not (0.2 < z <= args.max_depth and abs(p[0] / z) < tx):
                continue
            g_pos.append(p); g_id.append(gid)
        h = by_frame.get(fk_all[fi])
        if h is None:
            n_gt += len(g_id)
            continue
        h_id = h["track_id"].values
        h_pos = h[["x", "y", "z"]].values
        h_vel = h[["vx", "vy", "vz"]].values
        h_conf = h["conf"].values
        n_gt += len(g_id); n_hyp += len(h_id)
        for t in h_id:
            hyp_frames[t] = hyp_frames.get(t, 0) + 1
        pairs = []
        if len(g_id):
            gp = np.array(g_pos)
            D = np.hypot(h_pos[:, ha][:, None] - gp[:, ha][None, :], h_pos[:, hb][:, None] - gp[:, hb][None, :])
            for i, j in zip(*np.where(D <= args.radius)):
                key = (g_id[j], h_id[i]); pair_frames[key] = pair_frames.get(key, 0) + 1
            pairs = im.match(D, args.radius)
        matched_h = set()
        for i, j in pairs:
            matched_h.add(i)
            q = gts_h[g_id[j]][fi]
            if not np.isfinite(q[0]):
                skipped += 1
                continue
            pred = np.array([h_pos[i, ha] + args.horizon * h_vel[i, ha], h_pos[i, hb] + args.horizon * h_vel[i, hb]])
            e = np.hypot(pred[0] - q[ha], pred[1] - q[hb])
            errs.append(e)
        n_match += len(pairs)
        for i in range(len(h_id)):
            if i in matched_h:
                continue
            FP += 1
            if np.isfinite(h_conf[i]) and h_conf[i] >= 0.99:
                FPdyn += 1
    errs = np.array(errs)
    idtp = 0
    if pair_frames:
        hids = sorted(hyp_frames)
        gi = {g: k for k, g in enumerate(gids)}; hi = {t: k for k, t in enumerate(hids)}
        M = np.zeros((len(gids), len(hids)))
        for (g, t), c in pair_frames.items():
            M[gi[g], hi[t]] = c
        r, c = optimize.linear_sum_assignment(-M)
        idtp = int(M[r, c].sum())
    # secondary from id_metrics (default and --continuity)
    base = dict(up_axis=args.up_axis, gt_max_gap=args.gt_max_gap, frustum=not world, img_w=args.img_w, cam_fx=args.cam_fx, radius=args.radius, max_depth=args.max_depth)
    if world:  # id_metrics has no moving-camera frustum: hand it GT that is already NaN outside the frustum at each stamp
        im.gt_at = lambda g, st, mg: gt_now(g, st, args)
    try:
        r0 = im.compute(trk, gdf, frames, SimpleNamespace(continuity=False, **base))
        r1 = im.compute(trk, gdf, frames, SimpleNamespace(continuity=True, **base))
    finally:
        im.gt_at = _gt_at_plain
    flagged_rows = int((trk["conf"] >= 0.99).sum()) if trk["conf"].notna().any() else None
    out = dict(
        pred_rmse_1s=float(np.sqrt(np.mean(errs ** 2))) if len(errs) else None,
        pred_median_1s=float(np.median(errs)) if len(errs) else None,
        pred_N=int(len(errs)), pred_skipped_no_gt=int(skipped),
        IDTP=idtp, IDTP_idmetrics=r0["IDTP"],
        IDF1=r0["IDF1"], IDSW=r0["IDSW"], IDSW_cont=r1["IDSW"], n_ids=r0["n_ids"],
        ids_per_gt=r0["ids_per_gt"], ids_per_gt_cont=r1["ids_per_gt"],
        hyp_rows=r0["hyp_rows"], matches=n_match, FP_all=FP, FP_dyn=FPdyn, FP_all_idmetrics=r0["FP"], FN=r0["FN"],
        rows_flagged_dynamic=flagged_rows, frames_scored=r0["frames_scored"], gt_person_frames=r0["gt_person_frames"])
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tracks", required=True)
    ap.add_argument("--format", choices=["fine_tracks", "v1"], default="fine_tracks")
    ap.add_argument("--gt", required=True)
    ap.add_argument("--common-frames", required=True)
    ap.add_argument("--up-axis", default=None, help="default -y (camera optical frame), or z with --cam-pose")
    ap.add_argument("--radius", type=float, default=1.0)
    ap.add_argument("--gt-max-gap", type=float, default=0.2)
    ap.add_argument("--horizon", type=float, default=1.0)
    ap.add_argument("--cam-fx", type=float, default=605.3289)
    ap.add_argument("--img-w", type=int, default=640)
    ap.add_argument("--max-depth", type=float, default=4.5)
    ap.add_argument("--cam-pose", help="world-frame mode: csv stamp,x,y,z,qx,qy,qz,qw of the camera optical frame in the world frame (see docstring)")
    ap.add_argument("--cam-tol", type=float, default=0.05, help="max |stamp - pose stamp| in s for the camera pose lookup (world-frame mode)")
    ap.add_argument("--published-col", default=None, help="score only the track rows whose value in this column is non-zero (K6 fine_tracks column `published`: "
                    "rows exported by the fine stage; switch B / legacy/dyntest). Without the option every row is scored and the output is unchanged.")
    ap.add_argument("--json")
    argv = sys.argv[1:]
    for i, tok in enumerate(argv):
        if tok == "--up-axis" and i + 1 < len(argv) and re.fullmatch(r"-[xyz]", argv[i + 1]):
            argv[i:i + 2] = ["--up-axis=" + argv[i + 1]]
            break
    args = ap.parse_args(argv)
    args.cam = load_cam_pose(args.cam_pose) if args.cam_pose else None
    if args.up_axis is None:
        args.up_axis = "z" if args.cam is not None else "-y"
    if args.cam is not None and args.up_axis != "z":
        sys.exit("--cam-pose mode works in the world frame: --up-axis must be z")
    if re.search(r"pure_transverse|multi_2(?![0-9])|(?<![A-Za-z0-9])occlusion\.bag", args.tracks + " " + args.gt):
        sys.exit("REFUSED: input names a test bag")
    trk = load_tracks(args.tracks, args.format, args.published_col)
    cf = pd.read_csv(args.common_frames)
    keep = set(cf["stamp"].round(4))
    trk["stamp"] = trk["stamp"].round(4)
    n_all = len(trk)
    trk = trk[trk["stamp"].isin(keep)]
    gdf = pd.read_csv(args.gt)
    frames = np.unique(np.round(np.concatenate([cf["stamp"].round(4).values, trk["stamp"].values]) * 1e6).astype(np.int64)) / 1e6
    if args.cam is not None:  # frames without a camera pose cannot be tested for visibility: drop them (tracks and GT alike)
        has_pose = args.cam.index(frames, args.cam_tol) >= 0
        n_nopose = int((~has_pose).sum())
        frames = frames[has_pose]
        trk = trk[np.isin(np.round(trk["stamp"].values * 1e6).astype(np.int64), np.round(frames * 1e6).astype(np.int64))]
    res = run(trk, gdf, frames, args)
    if args.cam is not None:
        res["world_frame"] = dict(cam_pose=os.path.basename(args.cam_pose), cam_tol=args.cam_tol, frames_without_pose_dropped=n_nopose, up_axis=args.up_axis,
                                  cam_fx=args.cam_fx, img_w=args.img_w, max_depth=args.max_depth)
    res["rows_in_common_frames"] = int(len(trk)); res["rows_total"] = int(n_all)
    if args.published_col is not None:  # only with the option: rows_total then counts the published rows
        res["published_col"] = args.published_col; res["rows_unpublished_dropped"] = int(load_tracks.n_unpublished_dropped)
    for k, v in res.items():
        print("%-22s %s" % (k, ("%.4f" % v) if isinstance(v, float) else v))
    epa = compute_epa(trk, gdf, frames, args, exclude_before_match=False)
    epa["alt_pre_match"] = compute_epa(trk, gdf, frames, args, exclude_before_match=True)
    res["epa"] = epa
    print(format_epa(epa))
    print("alt (exclusion before matching): " + format_epa(epa["alt_pre_match"]).split("\n")[0])
    if args.json:
        with open(args.json, "w") as f:
            json.dump(res, f, indent=1)


if __name__ == "__main__":
    main()
