#!/usr/bin/env python3
"""Offline calibration for the SCOT v1.1 filter and LLR association cost (spec 2026-11-23-kf-llr, section 3).

Inputs : a run dir with the K6 logs, a GT csv (t,gt_id,x,y,z) in the tracker output frame, --backbone, --domain.
Outputs: appearance_llr_<backbone>_<domain>.csv (the file the C++ reads), R(z) fit, q fit, NIS consistency
         table, report.md, calib_summary.json, plots.  See README.md.

Only development data may be used (spec section 4).  A path guard refuses the three test bags.
Python 3, numpy / pandas / scipy / matplotlib only.
"""
import os
os.environ.setdefault("OMP_NUM_THREADS", "1")      # the ML replay works on tiny batched matrices; BLAS threads only add overhead
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import argparse
import gzip
import json
import math
import os
import re
import sys
import time

import numpy as np
import pandas as pd
from scipy import ndimage, optimize, signal, stats
from scipy.spatial.transform import Rotation, Slerp

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

LOG_NAMES = ["coarse_dets", "coarse_nis", "fine_assoc", "fine_cands", "fine_tracks", "fine_nis", "coarse_tracks"]  # coarse_tracks (K6, round 3) is optional
YAML_DEFAULTS = dict(a_d=0.05, b_d=0.01, a_l=0.03, b_l=0.01, q_xy=1.0, q_z=0.05, beta=0.05)
NIS_BINS = [(0.0, 0.05), (0.05, 0.2), (0.2, 0.5), (0.5, 1.0), (1.0, np.inf)]
FORBIDDEN = re.compile(r"pure_transverse|multi_2(?![0-9])|(?<![A-Za-z0-9])occlusion\.bag|rerun_out/(transverse|occlusion|multi_2)")


# ----------------------------------------------------------------------------------------------- utilities
def guard_paths(paths):
    """Spec section 4: never fit on the three test bags."""
    for p in paths:
        if p and FORBIDDEN.search(str(p)):
            sys.exit("REFUSED: input path %r names a test bag (pure_transverse_1 / occlusion / multi_2). "
                     "Calibration may only use development data (spec section 4)." % p)


def md_table(header, rows):
    out = ["| " + " | ".join(header) + " |", "|" + "|".join("---" for _ in header) + "|"]
    for r in rows:
        out.append("| " + " | ".join(str(c) for c in r) + " |")
    return "\n".join(out)


def fmt(x, nd=4):
    if x is None or (isinstance(x, float) and not np.isfinite(x)):
        return "n/a"
    if isinstance(x, (int, np.integer)):
        return str(int(x))
    return ("%." + str(nd) + "g") % x


def read_log(run_dir, name):
    for ext in (".csv.gz", ".csv"):
        p = os.path.join(run_dir, name + ext)
        if os.path.exists(p):
            df = pd.read_csv(p)
            df.columns = [c.strip() for c in df.columns]
            return df, p
    return None, None


def need(df, cols, name):
    miss = [c for c in cols if c not in df.columns]
    if miss:
        sys.exit("log %s is missing columns %s (has %s)" % (name, miss, list(df.columns)))


def skey(stamp):
    """Integer microsecond key for joining logs on stamps."""
    return np.round(np.asarray(stamp, dtype=np.float64) * 1e6).astype(np.int64)


# ----------------------------------------------------------------------------------------------- up axis
def up_rotation(spec):
    """W (3x3, orthonormal, det +1) taking a vector of the LOG frame into the work frame in which z is vertical (up) and x, y are horizontal.
    spec: 'z', '+z', '-y', 'x', ... = the log-frame axis that points UP.  Every horizontal / vertical notion of this tool (GT association gate,
    depth / lateral decomposition, q_xy / q_z split) is evaluated in the work frame, so the default 'z' reproduces the original behaviour exactly.
    For the camera optical frame (x right, y down, z forward) up is '-y'; the work frame is then x_w = optical z (forward), y_w = optical -x (left), z_w = up."""
    m = re.fullmatch(r"([+-]?)([xyz])", spec.strip().lower())
    if not m:
        sys.exit("--up-axis must look like z, -y, +x (got %r)" % spec)
    a = "xyz".index(m.group(2))
    u = np.zeros(3); u[a] = -1.0 if m.group(1) == "-" else 1.0
    xw = np.zeros(3); xw[(a + 1) % 3] = 1.0
    yw = np.cross(u, xw)
    return np.stack([xw, yw, u])


def apply_W_points(df, W, cols):
    """In place: rows of df[cols] (log-frame points) -> work frame."""
    if np.allclose(W, np.eye(3)):
        return df
    df[cols] = df[cols].values @ W.T
    return df


def apply_W_cov(df, W, cols6):
    """In place: the six unique entries (00,01,02,11,12,22) of a symmetric 3x3 per row, R -> W R W'."""
    if np.allclose(W, np.eye(3)):
        return df
    v = df[cols6].values
    R = np.empty((len(v), 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 0, 2], R[:, 1, 1], R[:, 1, 2], R[:, 2, 2] = v.T
    R[:, 1, 0], R[:, 2, 0], R[:, 2, 1] = R[:, 0, 1], R[:, 0, 2], R[:, 1, 2]
    Rw = np.einsum("ij,njk,lk->nil", W, R, W)
    df[cols6] = np.stack([Rw[:, 0, 0], Rw[:, 0, 1], Rw[:, 0, 2], Rw[:, 1, 1], Rw[:, 1, 2], Rw[:, 2, 2]], axis=1)
    return df


# ----------------------------------------------------------------------------------------------- GT
class GT:
    """Piecewise-linear GT per id.  A query is valid only when it lies between two samples at most max_gap apart."""

    def __init__(self, df, max_gap=0.2, offset=0.0):
        need(df, ["t", "gt_id", "x", "y", "z"], "gt")
        self.max_gap = max_gap
        self.offset = offset
        self.ids, self.t, self.p = [], {}, {}
        for gid, g in df.dropna(subset=["t", "x", "y", "z"]).groupby("gt_id"):
            g = g.sort_values("t").drop_duplicates("t")
            if len(g) < 2:
                continue
            self.ids.append(gid)
            self.t[gid] = g["t"].values.astype(np.float64) + offset
            self.p[gid] = g[["x", "y", "z"]].values.astype(np.float64)

    def at(self, gid, stamps):
        t, p = self.t[gid], self.p[gid]
        s = np.asarray(stamps, dtype=np.float64)
        i1 = np.clip(np.searchsorted(t, s, side="left"), 1, len(t) - 1)
        i0 = i1 - 1
        gap = t[i1] - t[i0]
        ok = (s >= t[0] - 1e-9) & (s <= t[-1] + 1e-9) & (gap <= self.max_gap)
        w = np.where(gap > 0, (s - t[i0]) / np.where(gap > 0, gap, 1.0), 0.0)
        w = np.clip(w, 0.0, 1.0)
        out = p[i0] + w[:, None] * (p[i1] - p[i0])
        out[~ok] = np.nan
        return out

    def span(self):
        return min(self.t[g][0] for g in self.ids), max(self.t[g][-1] for g in self.ids)


LABEL_RULE = "hungarian"  # module-level switch set from --label-rule: "hungarian" (CLEAR-MOT, default) or "nearest" (round-1 rule)


def assoc_gt(gt, stamps, xyz, radius=1.0, rule=None):
    """GT labelling of the points `xyz` (one row per candidate / detection, `stamps` = the frame stamp of the row).
    rule 'hungarian' (default, CLEAR-MOT): within each frame (rows with the same stamp) a one-to-one assignment between the points of that frame
        and the GT persons valid at that stamp (GT interpolated to the stamp), cost = horizontal distance, pairs farther than `radius` are not
        allowed; the assignment first maximises the number of allowed matches, then minimises the summed distance (scipy linear_sum_assignment
        with cost = distance - BIG on allowed pairs).  Unassigned rows get gt id -1.
    rule 'nearest' (round-1 rule): nearest GT person within `radius` per row independently (several rows may share one GT person).
    Returns (gt_id or -1, horizontal distance to the assigned GT person [nearest GT person if unassigned], gt xyz of the assigned person).
    Side effect: assoc_gt.last_second = distance to the second-nearest GT person (diagnostic / ambiguity filter)."""
    rule = rule or LABEL_RULE
    stamps = np.asarray(stamps, dtype=np.float64)
    n = len(stamps)
    G = len(gt.ids)
    D = np.full((n, G), np.inf)
    P = np.full((n, G, 3), np.nan)
    for k, gid in enumerate(gt.ids):
        gp = gt.at(gid, stamps)
        d = np.hypot(gp[:, 0] - xyz[:, 0], gp[:, 1] - xyz[:, 1])
        D[:, k] = np.where(np.isfinite(d), d, np.inf)
        P[:, k] = gp
    ids = np.asarray([int(g) for g in gt.ids], dtype=np.int64)
    srt = np.sort(D, axis=1)
    near = srt[:, 0] if G else np.full(n, np.inf)
    second = srt[:, 1] if G > 1 else np.full(n, np.inf)
    nk = np.argmin(D, axis=1) if G else np.zeros(n, dtype=int)
    if rule == "nearest":
        bid = np.where(near <= radius, ids[nk], -1)
        bpos = P[np.arange(n), nk]
        bpos[bid < 0] = np.nan
        best = near
    else:
        bid = np.full(n, -1, dtype=np.int64)
        best = near.copy()
        bpos = np.full((n, 3), np.nan)
        BIG = 1e6
        order = np.argsort(skey(stamps), kind="stable")
        sk_sorted = skey(stamps)[order]
        cuts = np.flatnonzero(np.diff(sk_sorted)) + 1
        for grp in np.split(order, cuts):
            sub = D[grp]
            ok = sub <= radius
            if not ok.any():
                continue
            # maximise the number of gated matches first, then minimise the summed distance: cost = distance - BIG for allowed pairs
            C = np.where(ok, sub - BIG, 0.0)
            r, c = optimize.linear_sum_assignment(C)
            for ri, ci in zip(r, c):
                if ok[ri, ci]:
                    bid[grp[ri]] = ids[ci]
                    best[grp[ri]] = sub[ri, ci]
                    bpos[grp[ri]] = P[grp[ri], ci]
    assoc_gt.last_second = second
    return bid, best, bpos


# ----------------------------------------------------------------------------------------------- camera model
class CamModel:
    """Gives, per stamp, the camera position and the horizontal unit vector along the optical axis (depth direction).
    mode 'pose'   : odom<-optical pose csv (t,x,y,z,qx,qy,qz,qw); axis = horizontal projection of the optical z axis.
    mode 'axis'   : fixed origin and fixed horizontal optical-axis direction given on the command line.
    mode 'los'    : fixed origin, depth direction = line of sight from origin to the detection (approximation)."""

    def __init__(self, pose_csv=None, origin=None, axis_xy=None, W=None):
        self.mode, self.note = None, ""
        W = np.eye(3) if W is None else W
        if pose_csv:
            df = pd.read_csv(pose_csv).sort_values("t").drop_duplicates("t")
            need(df, ["t", "x", "y", "z", "qx", "qy", "qz", "qw"], "cam-pose")
            self.t = df["t"].values.astype(np.float64)
            self.pos = df[["x", "y", "z"]].values.astype(np.float64) @ W.T
            # work-frame rotation work<-optical = W * (log<-optical)
            self.rot = Rotation.from_matrix(np.einsum("ij,njk->nik", W, Rotation.from_quat(df[["qx", "qy", "qz", "qw"]].values).as_matrix()))
            self.slerp = Slerp(self.t, self.rot) if len(self.t) > 1 else None
            self.mode = "pose"
            self.note = "camera pose from %s (%d rows); depth axis = horizontal projection of the optical z axis" % (pose_csv, len(df))
        else:
            self.origin = W @ np.asarray(origin if origin is not None else (0.0, 0.0, 0.0), dtype=np.float64)
            if axis_xy is not None:
                if not np.allclose(W, np.eye(3)):
                    sys.exit("--cam-axis is only defined for --up-axis z; use --cam-pose")
                a = np.asarray(axis_xy, dtype=np.float64)
                self.axis = a / np.linalg.norm(a)
                self.mode = "axis"
                self.note = ("NO cam-pose: camera origin fixed at %s, horizontal optical axis fixed at %s (command line)"
                             % (self.origin.tolist(), self.axis.tolist()))
            else:
                self.mode = "los"
                self.note = ("NO cam-pose and no axis: viewing direction approximated by the line of sight from the fixed origin %s "
                             "to the detection.  This mixes lateral error into the depth component by sin^2(theta) at off-axis angle theta."
                             % self.origin.tolist())

    def rot_work_from_optical(self, stamps):
        """(n,3,3) rotation work<-optical at the stamps, pose mode only (else None)."""
        if self.mode != "pose":
            return None
        s = np.clip(np.asarray(stamps, dtype=np.float64), self.t[0], self.t[-1])
        rot = self.slerp(s) if self.slerp is not None else Rotation.from_quat(np.tile(self.rot.as_quat(), (len(s), 1)))
        return rot.as_matrix()

    def eval(self, stamps, pts_xy):
        n = len(stamps)
        if self.mode == "pose":
            s = np.clip(stamps, self.t[0], self.t[-1])
            pos = np.stack([np.interp(s, self.t, self.pos[:, k]) for k in range(3)], axis=1)
            rot = self.slerp(s) if self.slerp is not None else Rotation.from_quat(np.tile(self.rot.as_quat(), (n, 1)))
            ax = rot.as_matrix()[:, :, 2][:, :2]
            nrm = np.linalg.norm(ax, axis=1)
            u = np.where(nrm[:, None] > 0.2, ax / np.maximum(nrm, 1e-12)[:, None], np.nan)
            los = pts_xy - pos[:, :2]
            los = los / np.maximum(np.linalg.norm(los, axis=1), 1e-9)[:, None]
            u = np.where(np.isfinite(u), u, los)
            return pos, u
        pos = np.tile(self.origin, (n, 1))
        if self.mode == "axis":
            return pos, np.tile(self.axis, (n, 1))
        los = pts_xy - pos[:, :2]
        los = los / np.maximum(np.linalg.norm(los, axis=1), 1e-9)[:, None]
        return pos, los


# ----------------------------------------------------------------------------------------------- part 1: appearance LLR
def track_events(assoc, cand_pos, tracks, birth_bootstrap):
    """Real measurements of every fine track with the GT id of the measured candidate: DataFrame (track_id, sk, last_gt) and the number of birth rows.
    Real measurements = fine_assoc rows with assigned==1 (candidate's GT id), plus optionally the track's birth
    (first fine_tracks row with updated==1).  The birth measurement IS the candidate that created the track (the track's first state equals the
    candidate centroid), so its GT label is the label of the candidate at the same stamp whose centroid coincides with the track's first position
    (cand_pos: DataFrame sk, meas_x, meas_y, meas_z, cand_gt, work frame); no separate GT association of the track position is made."""
    ev = assoc.loc[assoc["assigned"] == 1, ["track_id", "sk"]].copy()
    ev["last_gt"] = assoc.loc[assoc["assigned"] == 1, "cand_gt"].values
    n_birth = 0
    if birth_bootstrap and tracks is not None and cand_pos is not None:
        tr = tracks.sort_values("stamp").groupby("track_id", as_index=False).first()
        tr = tr[tr["updated"] == 1].copy()
        if len(tr):
            tr["sk"] = skey(tr["stamp"].values)
            m = tr.merge(cand_pos, on="sk", how="left", suffixes=("", "_c"))
            m["dd"] = np.sqrt((m["x"] - m["meas_x"]) ** 2 + (m["y"] - m["meas_y"]) ** 2 + (m["z"] - m["meas_z"]) ** 2)
            m = m[m["dd"] < 1e-3].sort_values("dd").drop_duplicates("track_id")
            b = pd.DataFrame({"track_id": m["track_id"].values, "sk": m["sk"].values, "last_gt": m["cand_gt"].values})
            ev = pd.concat([ev, b], ignore_index=True)
            n_birth = len(b)
    return ev.sort_values(["track_id", "sk"]).reset_index(drop=True), n_birth


def build_last_measurement_gt(assoc, cand_pos, tracks, gt, radius, birth_bootstrap, window=1):
    """For every (track, stamp) pair in assoc: GT id of the track's last real measurement strictly before that stamp (see track_events)."""
    ev, n_birth = track_events(assoc, cand_pos, tracks, birth_bootstrap)
    if window > 1:  # majority of the labels of the last `window` real measurements (ties: the latest), suppresses isolated nearest-GT flips
        lab = ev["last_gt"].values.copy()
        tid = ev["track_id"].values
        out = lab.copy()
        for i in range(len(ev)):
            j0 = i
            while j0 > 0 and i - j0 + 1 < window and tid[j0 - 1] == tid[i]:
                j0 -= 1
            w = lab[j0:i + 1]
            w = w[w >= 0]
            if len(w):
                vals, cnt = np.unique(w, return_counts=True)
                best = vals[cnt == cnt.max()]
                out[i] = lab[i] if lab[i] in best else best[-1]
        ev["last_gt"] = out
    ev = ev.sort_values("sk")
    q = assoc[["track_id", "sk"]].copy()
    q["row"] = np.arange(len(q))
    q = q.sort_values("sk")
    m = pd.merge_asof(q, ev.rename(columns={"sk": "sk_ev"}).assign(sk=lambda d: d["sk_ev"]), on="sk", by="track_id",
                      direction="backward", allow_exact_matches=False)
    m = m.sort_values("row")
    return m["last_gt"].values, n_birth


def appearance_calibration(a, args, out_dir, rep, summ):
    rep.append("## 1. Appearance likelihood ratio p(s|same) / p(s|diff)")
    d = a.copy()
    n_all = len(d)
    ok_c = d["cand_gt"] >= 0
    ok_t = d["trk_gt"].notna() & (d["trk_gt"] >= 0)
    n_nan_s = int((~np.isfinite(d["s"].values)).sum())  # pairs whose similarity is NaN (candidate carried a placeholder descriptor)
    ok_c = ok_c & np.isfinite(d["s"].values)
    excl_c = int((~ok_c).sum())
    excl_t_only = int((ok_c & ~ok_t).sum())
    use = d[ok_c & ok_t]
    same = use[use["trk_gt"] == use["cand_gt"]]["s"].values
    diff = use[use["trk_gt"] != use["cand_gt"]]["s"].values
    s1 = dict(pairs_in_gate=n_all, excluded_candidate_without_gt=excl_c, excluded_track_without_last_gt=excl_t_only,
              n_same=len(same), n_diff=len(diff))
    summ["appearance"] = s1
    rep.append("Pairs are the rows of `fine_assoc` (all pairs inside the gate, assigned or not).  Same/diff: GT id of the track's last real "
               "measurement (reconstructed from the assigned=1 rows%s) versus the GT id of the candidate%s; GT id = %s within "
               "%.1f m horizontal at the stamp.  Pairs with either id missing are excluded." %
               ("; track birth bootstrapped from the first updated fine_tracks row" if args.birth_bootstrap else "", ("" if args.track_label_window <= 1 else " (track side: majority of its last %d real-measurement labels)" % args.track_label_window),
                "the CLEAR-MOT one-to-one Hungarian assignment of the frame's candidates to the GT persons (cost = horizontal distance, gate)" if args.label_rule == "hungarian" else "the nearest GT person (per candidate, round-1 rule)", args.gt_radius))
    rep.append("")
    rep.append(md_table(["quantity", "count"], [
        ["pairs in gate (fine_assoc rows)", n_all],
        ["excluded: candidate has no GT id or the similarity s is NaN (of which NaN s: %d)" % n_nan_s, excl_c],
        ["excluded: track has no GT id of a previous real measurement (cand ok)", excl_t_only],
        ["used: same", len(same)],
        ["used: diff", len(diff)]]))
    rep.append("")
    if len(same) < 10 or len(diff) < 10:
        rep.append("**NOT WRITTEN**: need at least 10 same and 10 diff pairs (have %d / %d); no calibration file produced." % (len(same), len(diff)))
        summ["appearance"]["written"] = False
        return
    nb = int(round(2.0 / args.bin_width))
    edges = np.linspace(-1.0, 1.0, nb + 1)
    bw = 2.0 / nb
    cen = 0.5 * (edges[1:] + edges[:-1])

    def dens(x):
        c, _ = np.histogram(np.clip(x, -1, 1), bins=edges)
        cs = ndimage.gaussian_filter1d(c.astype(float), args.smooth_sigma, mode="nearest") if args.smooth_sigma > 0 else c.astype(float)
        nfl = int((cs < args.floor_count).sum())
        cs = np.maximum(cs, args.floor_count)
        return c, cs / (cs.sum() * bw), nfl
    cs_, ps, nf_s = dens(same)
    cd_, pd_, nf_d = dens(diff)
    llr_bins = np.log(ps) - np.log(pd_)
    grid = np.round(np.arange(-1.0, 1.0 + 1e-9, args.grid_step), 10)
    llr_grid = np.interp(grid, cen, llr_bins)
    name = "appearance_llr_%s_%s.csv" % (args.backbone, args.domain)
    pd.DataFrame({"s": grid, "llr": llr_grid}).to_csv(os.path.join(out_dir, name), index=False, float_format="%.6f")
    pd.DataFrame({"s_center": cen, "count_same": cs_, "count_diff": cd_, "p_same": ps, "p_diff": pd_, "llr": llr_bins}).to_csv(
        os.path.join(out_dir, "appearance_densities_%s_%s.csv" % (args.backbone, args.domain)), index=False, float_format="%.6g")
    # separability
    ranks = stats.rankdata(np.concatenate([same, diff]))
    auc = (ranks[:len(same)].sum() - len(same) * (len(same) + 1) / 2) / (len(same) * len(diff))
    dp = (same.mean() - diff.mean()) / math.sqrt(0.5 * (same.var(ddof=1) + diff.var(ddof=1)))
    llr_pairs = np.interp(use["s"].values, grid, llr_grid)
    clipfrac = float((np.abs(llr_pairs) > args.llr_clip).mean())
    s1.update(written=True, file=name, bin_width=bw, n_bins=nb, smooth_sigma_bins=args.smooth_sigma, floor_count=args.floor_count,
              grid_step=args.grid_step, auc=float(auc), dprime=float(dp), mean_s_same=float(same.mean()), mean_s_diff=float(diff.mean()),
              frac_pairs_beyond_clip=clipfrac, empty_or_floored_bins_same=nf_s, empty_or_floored_bins_diff=nf_d)
    rep.append("Histogram on [-1,1], bin width %.3f (%d bins), light Gaussian smoothing of the counts with sigma = %.2f bins, "
               "every smoothed count floored at %.2f (floored bins: same %d, diff %d), then normalised to a density.  "
               "`llr = ln p(s|same) - ln p(s|diff)`, evaluated on a grid of step %.3f by linear interpolation of the bin-centre values "
               "(flat beyond the first/last centre), **not clipped** (the node clips to +-L).  File: `%s`." %
               (bw, nb, args.smooth_sigma, args.floor_count, nf_s, nf_d, args.grid_step, name))
    rep.append("")
    rep.append(md_table(["", "same", "diff"], [
        ["N", len(same), len(diff)], ["mean s", fmt(same.mean()), fmt(diff.mean())], ["std s", fmt(same.std(ddof=1)), fmt(diff.std(ddof=1))]]))
    rep.append("")
    rep.append("Separability of s: AUC = %.3f, d' = %.2f.  Fraction of used pairs whose LLR_app would be clipped at +-%.1f: %.1f %%." %
               (auc, dp, args.llr_clip, 100 * clipfrac))
    # --- re-acquisition pairs: the track's last real update is >= --reacq-gap s before the candidate stamp
    def auc_of(a, b):
        r = stats.rankdata(np.concatenate([a, b]))
        return (r[:len(a)].sum() - len(a) * (len(a) + 1) / 2) / (len(a) * len(b))
    ra = use[use["t_since_update"] >= args.reacq_gap]
    rs, rd = ra[ra["trk_gt"] == ra["cand_gt"]]["s"].values, ra[ra["trk_gt"] != ra["cand_gt"]]["s"].values
    rr = dict(gap_s=args.reacq_gap, n_pairs=len(ra), n_same=len(rs), n_diff=len(rd), auc_all=float(auc), n_same_all=len(same), n_diff_all=len(diff))
    rep.append("")
    rep.append("**Re-acquisition pairs** (t_since_update >= %.2f s, i.e. the track was not updated for at least that long before this candidate): "
               "%d pairs used, same %d, diff %d (all pairs: same %d, diff %d)." % (args.reacq_gap, len(ra), len(rs), len(rd), len(same), len(diff)))
    if len(rs) >= 5 and len(rd) >= 5:
        rr["auc"] = float(auc_of(rs, rd))
        # bootstrap CI of the AUC
        rng_a = np.random.default_rng(args.seed + 7)
        bs = [auc_of(rng_a.choice(rs, len(rs)), rng_a.choice(rd, len(rd))) for _ in range(args.bootstrap)]
        rr["auc_ci95"] = [float(np.percentile(bs, 2.5)), float(np.percentile(bs, 97.5))]
        rr.update(mean_s_same=float(rs.mean()), mean_s_diff=float(rd.mean()), std_s_same=float(rs.std(ddof=1)), std_s_diff=float(rd.std(ddof=1)))
        lc = np.clip(np.interp(use["s"].values, grid, llr_grid), -args.llr_clip, args.llr_clip)
        lra = np.clip(np.interp(ra["s"].values, grid, llr_grid), -args.llr_clip, args.llr_clip)
        m_same = ra["trk_gt"].values == ra["cand_gt"].values
        rr["mean_clipped_llr_same_under_allpairs_curve"] = float(lra[m_same].mean())
        rr["mean_clipped_llr_diff_under_allpairs_curve"] = float(lra[~m_same].mean())
        # parametric comparison (Gaussian class-conditionals) all pairs vs re-acquisition pairs, s grid
        def gauss_llr(a, b, x):
            ma, sa, mb, sb = a.mean(), a.std(ddof=1), b.mean(), b.std(ddof=1)
            return (stats.norm.logpdf(x, ma, sa) - stats.norm.logpdf(x, mb, sb))
        xs = np.array([0.3, 0.5, 0.7, 0.8, 0.9])
        g_all, g_rea = np.clip(gauss_llr(same, diff, xs), -args.llr_clip, args.llr_clip), np.clip(gauss_llr(rs, rd, xs), -args.llr_clip, args.llr_clip)
        h_all = np.clip(np.interp(xs, grid, llr_grid), -args.llr_clip, args.llr_clip)
        rr["gauss_llr_at_s"] = dict(s=xs.tolist(), all_pairs=g_all.tolist(), reacq=g_rea.tolist(), hist_all_pairs=h_all.tolist())
        rep.append("")
        rep.append(md_table(["", "all pairs", "re-acquisition pairs"], [
            ["AUC", "%.3f" % auc, "%.3f (bootstrap 95%% CI %.3f-%.3f)" % (rr["auc"], *rr["auc_ci95"])],
            ["mean s same / diff", "%.3f / %.3f" % (same.mean(), diff.mean()), "%.3f / %.3f" % (rs.mean(), rd.mean())],
            ["std s same / diff", "%.3f / %.3f" % (same.std(ddof=1), diff.std(ddof=1)), "%.3f / %.3f" % (rs.std(ddof=1), rd.std(ddof=1))],
            ["mean clipped LLR_app of the all-pairs curve on these pairs, same / diff", "%.2f / %.2f" % (lc[(use["trk_gt"] == use["cand_gt"]).values].mean(), lc[(use["trk_gt"] != use["cand_gt"]).values].mean()),
             "%.2f / %.2f" % (rr["mean_clipped_llr_same_under_allpairs_curve"], rr["mean_clipped_llr_diff_under_allpairs_curve"])]]))
        rep.append("")
        rep.append("LLR curve, Gaussian class-conditionals fitted separately to each pair set (clipped at +-%.1f) at a few s values; the histogram LLR written to the file is "
                   "shown for reference.  The re-acquisition set is small, so only this parametric comparison is made, no separate file is written." % args.llr_clip)
        rep.append("")
        rep.append(md_table(["s"] + ["%.1f" % x for x in xs], [["Gaussian LLR, all pairs"] + ["%+.2f" % v for v in g_all],
                                                              ["Gaussian LLR, re-acquisition"] + ["%+.2f" % v for v in g_rea],
                                                              ["histogram LLR in the file (all pairs)"] + ["%+.2f" % v for v in h_all]]))
    else:
        rep.append("Fewer than 5 same or 5 diff re-acquisition pairs: no AUC.")
    summ["appearance"]["reacq"] = rr
    warn = []
    if min(len(same), len(diff)) < 200:
        warn.append("SPARSE: fewer than 200 pairs in one class; the tails are floor-dominated.")
    rep.append("")
    rep.append("Caveats (measured facts of the construction): (i) only pairs inside the kinematic gate are present, which is exactly the "
               "population the cost is applied to, but the densities are conditional on that gate and on the run's own association; "
               "(ii) consecutive frames of one pair are strongly correlated, so the effective sample size is well below N; "
               "(iii) 'diff' pairs exist only where distinct people were close.  " + " ".join(warn))
    summ["appearance"]["warnings"] = warn
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    ax[0].bar(cen, ps, width=bw * 0.9, alpha=0.5, label="p(s|same), N=%d" % len(same))
    ax[0].bar(cen, pd_, width=bw * 0.9, alpha=0.5, label="p(s|diff), N=%d" % len(diff))
    ax[0].set_xlabel("cosine similarity s"); ax[0].set_ylabel("density"); ax[0].legend(); ax[0].set_title("%s / %s" % (args.backbone, args.domain))
    ax[1].plot(grid, llr_grid, label="LLR_app (unclipped)")
    ax[1].axhline(args.llr_clip, ls="--", c="gray"); ax[1].axhline(-args.llr_clip, ls="--", c="gray")
    ax[1].axhline(0, c="k", lw=0.5); ax[1].set_xlabel("s"); ax[1].set_ylabel("ln p(s|same) - ln p(s|diff)"); ax[1].legend()
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "appearance_llr_%s_%s.png" % (args.backbone, args.domain)), dpi=130); plt.close(fig)
    rep.append("")
    rep.append("![appearance](appearance_llr_%s_%s.png)" % (args.backbone, args.domain))


# ----------------------------------------------------------------------------------------------- part 2: R(z)
def robust_std(x):
    return 1.4826 * np.median(np.abs(x - np.median(x)))


def nnls_fit(zc, sig, n, power):
    A = np.stack([np.ones_like(zc), zc ** power], axis=1) * np.sqrt(n)[:, None]
    b = sig * np.sqrt(n)
    coef, _ = optimize.nnls(A, b)
    return coef


def rz_white_estimate(d, xyz, gid, cam, args):
    """Model-free estimate of the WHITE measurement noise that a constant-velocity filter's R stands for: for a GT-labelled detection in three consecutive
    frames the second difference of the position, z(k+1) - 2 z(k) + z(k-1), has variance 6 sigma^2 + O(q dt^3) (q dt^3 ~ 1e-5 m^2 at dt = 0.033 s, q ~ 0.3) and does not
    contain the slowly varying centroid-versus-GT-marker offset.  Returns a DataFrame (depth, d2_depth, d2_lat, d2_vert) of second differences per triple, the middle depth."""
    fr = np.unique(skey(d["stamp"].values))
    fidx = pd.Series(np.arange(len(fr)), index=fr)
    sk = skey(d["stamp"].values)
    df = pd.DataFrame({"gid": gid, "f": fidx.loc[sk].values, "depth": d["depth"].values, "x": xyz[:, 0], "y": xyz[:, 1], "z": xyz[:, 2], "stamp": d["stamp"].values})
    df = df[df["gid"] >= 0].sort_values(["gid", "f"]).drop_duplicates(["gid", "f"])
    rows = []
    for g, h in df.groupby("gid"):
        f = h["f"].values
        ok = np.where((f[2:] - f[1:-1] == 1) & (f[1:-1] - f[:-2] == 1))[0]
        if not len(ok):
            continue
        P = h[["x", "y", "z"]].values
        d2 = P[ok + 2] - 2 * P[ok + 1] + P[ok]
        mid = h.iloc[ok + 1]
        _, u = cam.eval(mid["stamp"].values, P[ok + 1][:, :2])
        lat = np.stack([-u[:, 1], u[:, 0]], axis=1)
        rows.append(pd.DataFrame({"depth": mid["depth"].values, "dd": (d2[:, :2] * u).sum(1), "dl": (d2[:, :2] * lat).sum(1), "dv": d2[:, 2]}))
    return pd.concat(rows, ignore_index=True) if rows else pd.DataFrame(columns=["depth", "dd", "dl", "dv"])


def rz_fit(dets, gt, cam, args, out_dir, rep, summ):
    rep.append("## 2. Measurement noise R(z): GT-residual fit (diagnostic; the recommended R is part 2M)")
    need(dets, ["stamp", "meas_x", "meas_y", "meas_z", "depth"], "coarse_dets")
    d = dets[np.isfinite(dets[["meas_x", "meas_y", "meas_z", "depth"]].values).all(axis=1) & (dets["depth"] > 0)].copy()
    xyz = d[["meas_x", "meas_y", "meas_z"]].values
    gid, dist, gp = assoc_gt(gt, d["stamp"].values, xyz, args.gt_radius)
    if args.gt_ambig_margin > 0:
        with np.errstate(invalid="ignore"):
            gid = np.where((assoc_gt.last_second - dist) < args.gt_ambig_margin, -1, gid)
    sel = gid >= 0
    s2 = dict(n_detections=len(dets), n_finite=len(d), n_gt_matched=int(sel.sum()))
    summ["rz"] = s2
    rep.append("Detections (`coarse_dets`): %d rows, %d finite with depth > 0, %d matched to a GT person within %.1f m horizontal "
               "(%.1f %% of finite).  Camera: %s." % (len(dets), len(d), int(sel.sum()), args.gt_radius, 100 * sel.mean() if len(d) else 0, cam.note))
    if sel.sum() < 3 * args.rz_min_bin:
        rep.append("\n**R(z) NOT FITTED**: too few GT-matched detections.")
        s2["fitted"] = False
        return
    white_df = rz_white_estimate(d, xyz, gid, cam, args)
    d, xyz, gp, gid = d[sel], xyz[sel], gp[sel], gid[sel]
    r = xyz - gp
    cam_pos, u = cam.eval(d["stamp"].values, xyz[:, :2])
    lat = np.stack([-u[:, 1], u[:, 0]], axis=1)
    r_d = (r[:, :2] * u).sum(1)
    r_l = (r[:, :2] * lat).sum(1)
    r_z = r[:, 2]
    depth = d["depth"].values
    # time offset scan (diagnostic): robust horizontal residual versus the GT time shift
    scan = []
    if args.scan_offset:
        for off in np.arange(-0.15, 0.1501, 0.025):
            g2 = GT(args.gt_df, args.gt_max_gap, off)
            g2id, dd, _ = assoc_gt(g2, d["stamp"].values, xyz, args.gt_radius)
            m = np.isfinite(dd) & (g2id >= 0)
            scan.append((off, int(m.sum()), float(np.median(dd[m])) if m.any() else np.nan))
    # bins
    lo = math.floor(depth.min() / args.rz_bin_width) * args.rz_bin_width
    edges = np.arange(lo, depth.max() + args.rz_bin_width, args.rz_bin_width)
    bi = np.digitize(depth, edges) - 1
    rows, bins = [], []
    for b in range(len(edges) - 1):
        m = bi == b
        if m.sum() < args.rz_min_bin:
            continue
        bins.append(dict(b=b, lo=edges[b], hi=edges[b + 1], n=int(m.sum()), zc=float(np.median(depth[m])),
                         sd=robust_std(r_d[m]), sl=robust_std(r_l[m]), sz=robust_std(r_z[m]),
                         bd=float(np.median(r_d[m])), bl=float(np.median(r_l[m])), bz=float(np.median(r_z[m])),
                         sd_plain=float(np.std(r_d[m])), sl_plain=float(np.std(r_l[m]))))
    if len(bins) < 3:
        rep.append("\n**R(z) NOT FITTED**: fewer than 3 depth bins with >= %d detections." % args.rz_min_bin)
        s2["fitted"] = False
        return
    B = pd.DataFrame(bins)
    # The GT association gate truncates residuals: a bin whose spread exceeds gate/rz_trunc_frac is biased low and is left out of the fit.
    B["trusted"] = (B["sd"] < args.gt_radius / args.rz_trunc_frac) & (B["sl"] < args.gt_radius / args.rz_trunc_frac)
    Bt = B[B["trusted"]]
    if len(Bt) < 3:
        rep.append("\n**R(z) NOT FITTED**: fewer than 3 depth bins with spread below gate/%.1f = %.2f m (the %.1f m association gate truncates larger spreads)." %
                   (args.rz_trunc_frac, args.gt_radius / args.rz_trunc_frac, args.gt_radius))
        s2["fitted"] = False
        return
    zc, n = Bt["zc"].values, Bt["n"].values.astype(float)
    ad, bd_ = nnls_fit(zc, Bt["sd"].values, n, 2)
    al, bl_ = nnls_fit(zc, Bt["sl"].values, n, 1)
    # bootstrap (stratified by bin) for parameter spread
    rng = np.random.default_rng(args.seed)
    boots = []
    idx_by_bin = [np.where(bi == b)[0] for b in Bt["b"].values]
    for _ in range(args.bootstrap):
        sd_b, sl_b = [], []
        for ix in idx_by_bin:
            k = rng.choice(ix, size=len(ix), replace=True)
            sd_b.append(robust_std(r_d[k])); sl_b.append(robust_std(r_l[k]))
        boots.append(np.concatenate([nnls_fit(zc, np.array(sd_b), n, 2), nnls_fit(zc, np.array(sl_b), n, 1)]))
    boots = np.array(boots) if boots else np.full((1, 4), np.nan)
    se = boots.std(0, ddof=1) if len(boots) > 1 else np.full(4, np.nan)
    par = dict(a_d=ad, b_d=bd_, a_l=al, b_l=bl_)
    s2.update(fitted=True, params=par, bootstrap_se=dict(a_d=se[0], b_d=se[1], a_l=se[2], b_l=se[3]), n_bins=len(B), n_bins_fitted=len(Bt),
              mean_offset_odom_xyz=r.mean(0).tolist(), median_offset_depth_lateral_z=[float(np.median(r_d)), float(np.median(r_l)), float(np.median(r_z))],
              camera_mode=cam.mode, time_offset_scan=scan)
    rep.append("")
    rep.append("Residual = detection centroid - GT, in the z-up work frame (= the log frame for --up-axis z; for the optical frame x_w = optical forward, y_w = optical left, z_w = up).  Decomposed horizontally into the **depth** direction (unit vector along the camera's "
               "horizontal optical axis) and the **lateral** direction (perpendicular, horizontal); the vertical component is reported separately.  "
               "Binned by the detection's optical-axis depth (`depth` column), bin width %.2f m, bins with < %d detections dropped; bins whose spread is >= gate/%.1f (marked *) are excluded from the fit because the gate truncates them.  "
               "Per-bin spread = 1.4826 * MAD about the bin median (the bin median is the bias, removed before the spread is taken).  "
               "Fit: non-negative weighted least squares (weights sqrt(N_bin)) of sigma_d = a_d + b_d z^2 and sigma_l = a_l + b_l z over the bin "
               "centres z = median depth in the bin; bootstrap standard errors from %d stratified resamples of the detections." %
               (args.rz_bin_width, args.rz_min_bin, args.rz_trunc_frac, args.bootstrap))
    rep.append("")
    rep.append(md_table(["depth bin (m)", "N", "z median", "sigma_d (m)", "sigma_l (m)", "sigma_v (m)", "bias depth", "bias lateral", "bias vertical"],
                        [["%.2f-%.2f%s" % (b.lo, b.hi, "" if b.trusted else "*"), b.n, "%.2f" % b.zc, "%.4f" % b.sd, "%.4f" % b.sl, "%.4f" % b.sz,
                          "%+.4f" % b.bd, "%+.4f" % b.bl, "%+.4f" % b.bz] for b in B.itertuples()]))
    rep.append("")
    rep.append(md_table(["parameter", "fitted", "bootstrap SE", "yaml default"], [
        ["a_d", "%.4f" % ad, "%.4f" % se[0], YAML_DEFAULTS["a_d"]], ["b_d", "%.4f" % bd_, "%.4f" % se[1], YAML_DEFAULTS["b_d"]],
        ["a_l", "%.4f" % al, "%.4f" % se[2], YAML_DEFAULTS["a_l"]], ["b_l", "%.4f" % bl_, "%.4f" % se[3], YAML_DEFAULTS["b_l"]]]))
    rep.append("")
    rep.append("Systematic offset detection - GT over all %d matched detections (reported separately; **not** part of sigma): mean in the work frame "
               "(x, y, z) = (%+.4f, %+.4f, %+.4f) m; median depth / lateral / vertical = (%+.4f, %+.4f, %+.4f) m.  On real data the vertical "
               "offset is the mocap head marker versus the U-box centroid, and a constant mocap-body-to-optical-centre extrinsic also lands here." %
               (len(r), *r.mean(0), np.median(r_d), np.median(r_l), np.median(r_z)))
    rep.append("")
    rep.append("What sigma contains: detector box extent, depth noise, GT noise, residual GT-to-tracker clock offset times target speed, and the "
               "centroid-to-marker offset's variation with body orientation.  It is therefore an upper bound on the pure sensor noise, which is the "
               "right quantity for a filter whose R must absorb all of these.  The 1.0 m association gate truncates tails, so a heavy tail is "
               "understated; the NIS table (part 4) is the check.  Camera approximation: %s" % cam.note)
    if scan:
        rep.append("")
        rep.append("Diagnostic (no parameter taken from it): median horizontal distance to the nearest GT versus a shift of the GT clock "
                   "(GT sample time + offset).  A minimum away from 0 indicates a clock offset between the tracker stamps and the GT stamps.")
        rep.append("")
        rep.append(md_table(["GT shift (s)", "matched", "median horiz dist (m)"], [["%+.3f" % o, m, "%.4f" % v] for o, m, v in scan]))
    B.to_csv(os.path.join(out_dir, "rz_bins.csv"), index=False, float_format="%.6g")
    zz = np.linspace(0, B["zc"].max() * 1.1, 100)
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    ax[0].scatter(B["zc"], B["sd"], s=np.sqrt(B["n"]) * 3, c=np.where(B["trusted"], "C0", "lightgray"), label="bin robust std (gray: gate-truncated, not fitted)"); ax[0].plot(zz, ad + bd_ * zz ** 2, label="fit %.3f + %.4f z^2" % (ad, bd_))
    ax[0].plot(zz, YAML_DEFAULTS["a_d"] + YAML_DEFAULTS["b_d"] * zz ** 2, "--", c="gray", label="yaml default")
    ax[0].set_xlabel("depth z (m)"); ax[0].set_ylabel("sigma_d (m)"); ax[0].legend()
    ax[1].scatter(B["zc"], B["sl"], s=np.sqrt(B["n"]) * 3, c=np.where(B["trusted"], "C0", "lightgray"), label="bin robust std"); ax[1].plot(zz, al + bl_ * zz, label="fit %.3f + %.4f z" % (al, bl_))
    ax[1].plot(zz, YAML_DEFAULTS["a_l"] + YAML_DEFAULTS["b_l"] * zz, "--", c="gray", label="yaml default")
    ax[1].set_xlabel("depth z (m)"); ax[1].set_ylabel("sigma_l (m)"); ax[1].legend()
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "rz_fit.png"), dpi=130); plt.close(fig)
    rep.append("")
    rep.append("![R(z)](rz_fit.png)")
    # --- 2b white-noise estimate
    rep.append("")
    rep.append("### 2b. Diagnostic: white measurement noise from second differences (not the fit above)")
    if len(white_df) >= 3 * args.rz_min_bin:
        wd = white_df["depth"].values
        wb = np.digitize(wd, edges) - 1
        wrows, wz, wn, wsd, wsl, wsv = [], [], [], [], [], []
        for b in range(len(edges) - 1):
            m = wb == b
            if m.sum() < args.rz_min_bin:
                continue
            sd_, sl_, sv_ = (robust_std(white_df[c].values[m]) / math.sqrt(6.0) for c in ("dd", "dl", "dv"))
            wz.append(float(np.median(wd[m]))); wn.append(float(m.sum())); wsd.append(sd_); wsl.append(sl_); wsv.append(sv_)
            wrows.append(["%.2f-%.2f" % (edges[b], edges[b + 1]), int(m.sum()), "%.2f" % wz[-1], "%.4f" % sd_, "%.4f" % sl_, "%.4f" % sv_])
        wz, wn = np.array(wz), np.array(wn)
        wad, wbd = nnls_fit(wz, np.array(wsd), wn, 2)
        wal, wbl = nnls_fit(wz, np.array(wsl), wn, 1)
        s2["white"] = dict(a_d=wad, b_d=wbd, a_l=wal, b_l=wbl, n_triples=int(len(white_df)))
        rep.append("Why: the GT-residual spread of part 2 contains the offset between the U-box centroid and the mocap head marker, which varies with body pose but slowly; a filter's R is "
                   "the frame-to-frame (white) part.  For a GT-labelled detection in three consecutive frames, the second difference of its position has variance 6 sigma^2 (+ q dt^3, "
                   "about 1e-5 m^2 here) and no offset term.  %d triples; per-bin sigma = 1.4826 MAD(second difference) / sqrt(6) (robust), same depth bins and the same NNLS forms as part 2." % len(white_df))
        rep.append("")
        rep.append(md_table(["depth bin (m)", "N triples", "z median", "sigma_d white", "sigma_l white", "sigma_v white"], wrows))
        rep.append("")
        rep.append("White-noise fit: a_d = %.4f, b_d = %.4f, a_l = %.4f, b_l = %.4f (part 2 GT-residual fit: a_d = %.4f, b_d = %.4f, a_l = %.4f, b_l = %.4f).  "
                   "It is reported for the coordinating session; the yaml proposal follows decision 1 (GT-residual fit) and lists these as the alternative." % (wad, wbd, wal, wbl, ad, bd_, al, bl_))
    else:
        rep.append("Too few consecutive-frame triples (%d)." % len(white_df))


# ----------------------------------------------------------------------------------------------- part 3: q
def cwna_factor(Nw, T, m, polyorder=2):
    """For white-noise acceleration with PSD q, Var[v_hat(t+m T) - v_hat(t)] = q * (m T) * g, where v_hat is the Savitzky-Golay
    derivative (window Nw samples, step T).  Returns g and the noise gain cc such that white position noise sigma_n adds
    sigma_n^2 * cc to the variance.  Exact: integrated-Brownian-motion covariance K(s,t) = s^2 t/2 - s^3/6 (s <= t); the
    initial state drops out because the difference weights annihilate constants and ramps."""
    h = (Nw - 1) // 2
    coef = signal.savgol_coeffs(Nw, polyorder, deriv=1, delta=T, use="dot")
    n = Nw + m
    w = np.zeros(n)
    w[m:m + Nw] += coef
    w[:Nw] -= coef
    t = np.arange(n) * T
    S, Tt = np.minimum.outer(t, t), np.maximum.outer(t, t)
    K = S ** 2 * Tt / 2 - S ** 3 / 6
    return float(w @ K @ w) / (m * T), float(w @ w)


def q_from_gt(gt, args, grid_dt=0.02):
    """Per axis (x, y, z): pooled mean square of the velocity increments over lag Delta, from SG-smoothed GT velocities."""
    Nw = int(round(args.q_smooth / grid_dt)) | 1
    res = {}
    for Delta in args.q_deltas:
        m = max(1, int(round(Delta / grid_dt)))
        g, cc = cwna_factor(Nw, grid_dt, m)
        acc = [[], [], []]
        nseg, dur = 0, 0.0
        for gid in gt.ids:
            t, p = gt.t[gid], gt.p[gid]
            cut = np.where(np.diff(t) > gt.max_gap)[0]
            starts = np.concatenate([[0], cut + 1]); ends = np.concatenate([cut + 1, [len(t)]])
            for s0, e0 in zip(starts, ends):
                if e0 - s0 < 3:
                    continue
                t0, t1 = t[s0], t[e0 - 1]
                if t1 - t0 < (Nw + m + 2) * grid_dt:
                    continue
                tg = np.arange(t0, t1, grid_dt)
                P = np.stack([np.interp(tg, t[s0:e0], p[s0:e0, k]) for k in range(3)], axis=1)
                V = signal.savgol_filter(P, Nw, 2, deriv=1, delta=grid_dt, axis=0, mode="interp")
                h = (Nw - 1) // 2
                V = V[h:len(V) - h]
                if len(V) <= m:
                    continue
                dv = V[m:] - V[:-m]
                for k in range(3):
                    acc[k].append(dv[:, k])
                nseg += 1; dur += t1 - t0
        out = dict(Delta=Delta, g=g, n_seg=nseg, dur=dur)
        for k, ax in enumerate("xyz"):
            if not acc[k]:
                out["q_" + ax] = np.nan; out["q_" + ax + "_robust"] = np.nan; out["n_" + ax] = 0
                continue
            dv = np.concatenate(acc[k])
            var = np.mean(dv ** 2) - args.gt_noise_sigma ** 2 * cc
            out["q_" + ax] = max(var, 0.0) / (Delta * g)
            out["q_" + ax + "_robust"] = robust_std(dv) ** 2 / (Delta * g)
            out["n_" + ax] = len(dv)
        out["q_xy"] = 0.5 * (out["q_x"] + out["q_y"])
        out["q_xy_robust"] = 0.5 * (out["q_x_robust"] + out["q_y_robust"])
        res[Delta] = out
    return res, Nw


def build_truth_sequences(cands, args, geom_cam):
    """Truth association (round 4): for each GT person the sequence is ALL observed fine-stage candidates carrying that person's CLEAR-MOT label
    (`cand_gt`), in time order, whatever the tracker did with them.  A sequence is cut only where two consecutive labelled candidates of one person are
    more than `args.max_tracker_age` (1.0 s = MAX_TRACKER_AGE) apart, so coasting gaps shorter than that stay inside a sequence.  No gate.
    Needs geom_cam (the ML fit).  Returns (seqs, n_candidates_labelled)."""
    c = cands.drop_duplicates(["sk", "cand_idx"]) if "sk" in cands else cands
    if "observed" in c:
        c = c[c["observed"] == 1]
    c = c[np.isfinite(c[["meas_x", "meas_y", "meas_z", "R00", "R22", "depth"]].values).all(axis=1) & (c["cand_gt"] >= 0)]
    n0 = len(c)
    c = c.sort_values(["cand_gt", "stamp"]).reset_index(drop=True)
    Rot_all = geom_cam.rot_work_from_optical(c["stamp"].values)
    seqs = []
    for gid, g in c.groupby("cand_gt"):
        t = g["stamp"].values
        brk = np.concatenate([[0], np.where(np.diff(t) > args.max_tracker_age)[0] + 1, [len(g)]])
        for k, (a, b) in enumerate(zip(brk[:-1], brk[1:])):
            if b - a >= 4:
                gg = g.iloc[a:b]
                ix = g.index.values[a:b]
                seqs.append(dict(tid=int(gid) * 1000 + k, gid=int(gid), t=gg["stamp"].values, z=gg[["meas_x", "meas_y", "meas_z"]].values,
                                 depth=gg["depth"].values, Rot=Rot_all[ix],
                                 gd=gg["cand_gd"].values if "cand_gd" in gg else np.full(len(gg), np.nan)))
    return seqs, n0


def build_sequences(assoc, cands, args, refit=None, geom_cam=None, mode="tracker"):
    """Sequences of real (assigned) measurements per fine track for the offline filter replay.
    mode 'truth' (ML fit, round 4): see build_truth_sequences (association by GT label, not by the tracker).
    refit = (params dict a_d,b_d,a_l,b_l, CamModel): R is recomputed from the fitted R(z) model at the detection depth, rotated into the work frame with
    the camera rotation (pose mode); otherwise the R logged by the run is used."""
    if mode == "truth":
        return build_truth_sequences(cands, args, geom_cam)
    asg = assoc[assoc["assigned"] == 1][["track_id", "sk", "cand_idx", "cand_gt"]]
    c = cands.drop_duplicates(["sk", "cand_idx"])
    m = asg.merge(c[["sk", "cand_idx", "stamp", "meas_x", "meas_y", "meas_z", "depth", "R00", "R01", "R02", "R11", "R12", "R22"]], on=["sk", "cand_idx"], how="left")
    m = m[np.isfinite(m[["meas_x", "meas_y", "meas_z", "R00", "R22", "depth"]].values).all(axis=1)]
    n0 = len(m)
    if args.replay_gt_clean:
        m = m[m["cand_gt"] >= 0]
    m = m.sort_values(["track_id", "stamp"]).reset_index(drop=True)
    rcols = ["R00", "R01", "R02", "R11", "R12", "R22"]
    if refit is not None:
        par, cam = refit
        Rot = cam.rot_work_from_optical(m["stamp"].values)
        if Rot is not None:
            z = m["depth"].values
            sd2 = (par["a_d"] + par["b_d"] * z ** 2) ** 2
            sl2 = (par["a_l"] + par["b_l"] * z) ** 2
            Rc = np.zeros((len(m), 3, 3)); Rc[:, 0, 0] = sl2; Rc[:, 1, 1] = sl2; Rc[:, 2, 2] = sd2
            Rw = np.einsum("nij,njk,nlk->nil", Rot, Rc, Rot)
            m[rcols] = np.stack([Rw[:, 0, 0], Rw[:, 0, 1], Rw[:, 0, 2], Rw[:, 1, 1], Rw[:, 1, 2], Rw[:, 2, 2]], axis=1)
    seqs = []
    Rot_all = geom_cam.rot_work_from_optical(m["stamp"].values) if geom_cam is not None else None
    for tid, g in m.groupby("track_id"):
        ids = g["cand_gt"].values
        brk = np.concatenate([[0], np.where(ids[1:] != ids[:-1])[0] + 1, [len(g)]]) if args.replay_gt_clean else np.array([0, len(g)])
        for a, b in zip(brk[:-1], brk[1:]):
            if b - a >= 4:
                gg = g.iloc[a:b]
                if geom_cam is not None:  # ML fit: keep depth and the camera rotation so R can be recomputed per candidate parameter set
                    ix = g.index.values[a:b]
                    seqs.append(dict(tid=tid, t=gg["stamp"].values, z=gg[["meas_x", "meas_y", "meas_z"]].values, depth=gg["depth"].values, Rot=Rot_all[ix]))
                else:
                    seqs.append((gg["stamp"].values, gg[["meas_x", "meas_y", "meas_z"]].values, gg[rcols].values))
    return seqs, n0


def seq_loglik(seq, q_xy, q_z):
    """seq is in the WORK frame (z up), so Q = diag(q_xy, q_xy, q_z) per CWNA block is exactly Gb Q_grav Gb' of the nodes."""
    t, z, Rv = seq
    qa = np.array([q_xy, q_xy, q_z])
    H = np.hstack([np.eye(3), np.zeros((3, 3))])
    R0 = np.array([[Rv[0, 0], Rv[0, 1], Rv[0, 2]], [Rv[0, 1], Rv[0, 3], Rv[0, 4]], [Rv[0, 2], Rv[0, 4], Rv[0, 5]]])
    x = np.concatenate([z[0], np.zeros(3)])
    P = np.zeros((6, 6)); P[:3, :3] = R0; P[3:, 3:] = np.eye(3)
    ll, nis, lds = 0.0, [], []
    I6 = np.eye(6)
    for k in range(1, len(t)):
        dt = t[k] - t[k - 1]
        if dt <= 1e-9:
            continue
        F = I6.copy(); F[0, 3] = F[1, 4] = F[2, 5] = dt
        Q = np.zeros((6, 6))
        Q[:3, :3] = np.diag(qa * dt ** 3 / 3); Q[:3, 3:] = np.diag(qa * dt ** 2 / 2); Q[3:, :3] = Q[:3, 3:]; Q[3:, 3:] = np.diag(qa * dt)
        x = F @ x; P = F @ P @ F.T + Q
        R = np.array([[Rv[k, 0], Rv[k, 1], Rv[k, 2]], [Rv[k, 1], Rv[k, 3], Rv[k, 4]], [Rv[k, 2], Rv[k, 4], Rv[k, 5]]])
        S = P[:3, :3] + R
        nu = z[k] - x[:3]
        sol = np.linalg.solve(S, nu)
        d2 = float(nu @ sol)
        sgn, ld = np.linalg.slogdet(S)
        ll += -0.5 * (d2 + ld + 3 * math.log(2 * math.pi))
        nis.append(d2); lds.append(ld)
        K = np.linalg.solve(S, H @ P).T
        IKH = I6 - K @ H
        x = x + K @ nu
        P = IKH @ P @ IKH.T + K @ R @ K.T
    return ll, len(nis), nis


def profile_q(seqs, grid, fixed, which):
    lls = []
    for q in grid:
        tot, cnt = 0.0, 0
        for s in seqs:
            l, c, _ = seq_loglik(s, q if which == "xy" else fixed, q if which == "z" else fixed)
            tot += l; cnt += c
        lls.append(tot / max(cnt, 1))
    return np.array(lls)


def peak(grid, ll):
    i = int(np.argmax(ll))
    lg = np.log(grid)
    if 0 < i < len(grid) - 1:
        a, b, c = ll[i - 1], ll[i], ll[i + 1]
        den = a - 2 * b + c
        if den < 0:
            off = 0.5 * (a - c) / den
            return float(np.exp(lg[i] + off * (lg[1] - lg[0]))), False
    return float(grid[i]), True  # on the edge of the grid


def q_fit(gt, assoc, cands, fine_nis, args, out_dir, rep, summ, cam=None):
    rep.append("## 3. Process noise q: GT accelerations and replay profile (diagnostics; the recommended q is part 2M)")
    if args.up_axis.strip().lower() not in ("z", "+z"):
        rep.append("Frame: all quantities of this part are evaluated in the work frame in which z is vertical (log-frame up axis `%s`); q_xy is the mean "
                   "of the two horizontal axes, q_z the vertical one.  The replay's Q = diag(q_xy, q_xy, q_z) in the work frame equals the nodes' "
                   "Q_out = G Q_grav G' because G is a rotation and R and the measurements are rotated into the same frame." % args.up_axis)
    s3 = {}
    summ["q"] = s3
    # (a) GT accelerations
    gtres, Nw = q_from_gt(gt, args)
    prim = gtres[args.q_deltas[args.q_primary_index]]
    g_ = prim["g"]
    rep.append("### 3a. From GT accelerations (recommended)")
    rep.append("Model: discretised continuous white-noise acceleration, per axis Q(dt) = q [[dt^3/3, dt^2/2],[dt^2/2, dt]], so the velocity "
               "increment over a lag Delta has variance q Delta.  Procedure: each GT id is cut at gaps > %.2f s, resampled linearly to a %.3f s grid; "
               "velocity = Savitzky-Golay derivative of the position (window %d samples = %.2f s, polynomial order 2); acceleration "
               "a = (v(t+Delta) - v(t)) / Delta over all grid points; sigma_a^2 = mean(a^2) per axis; **q = sigma_a^2 * Delta / g**.  "
               "g = 1 would be unsmoothed white-noise acceleration; the smoother shrinks the increments, so g < 1 is the exact variance factor "
               "of the SG kernel under CWNA (computed from the integrated-Brownian-motion covariance, not fitted).  GT position noise "
               "subtracted: sigma = %.4g m (default 0 = none).  The primary row is Delta = %.2f s." %
               (args.gt_max_gap, 0.02, Nw, Nw * 0.02, args.gt_noise_sigma, args.q_deltas[args.q_primary_index]))
    rep.append("")
    rows = []
    for D, o in gtres.items():
        rows.append(["%.2f%s" % (D, " (primary)" if D == args.q_deltas[args.q_primary_index] else ""), "%.3f" % o["g"], o["n_x"],
                     fmt(o["q_x"]), fmt(o["q_y"]), fmt(o["q_xy"]), fmt(o["q_xy_robust"]), fmt(o["q_z"]), fmt(o["q_z_robust"])])
    rep.append(md_table(["Delta (s)", "g", "N increments", "q_x", "q_y", "q_xy (mean of x,y)", "q_xy robust (MAD)", "q_z", "q_z robust (MAD)"], rows))
    rep.append("")
    rep.append("If the accelerations were truly white, q would not depend on Delta.  A trend with Delta is the measured departure of human "
               "acceleration from the CWNA assumption (acceleration correlated over ~ a gait cycle makes q grow with Delta up to the correlation time "
               "and fall beyond it); the primary Delta is a choice and the filter's update interval (%.3f s median in the logs, if known) should "
               "guide it.  The robust (MAD) column is a lower bound that ignores manoeuvres.  On real mocap data GT z is the head marker, so q_z there "
               "measures head bob, not centroid height change." % (args.frame_dt if args.frame_dt else float("nan")))
    s3["gt"] = dict(primary_delta=args.q_deltas[args.q_primary_index], q_xy=prim["q_xy"], q_z=prim["q_z"], q_xy_robust=prim["q_xy_robust"],
                    sg_window_s=Nw * 0.02, table={str(k): v for k, v in gtres.items()})
    # (b) innovation likelihood on fine logs
    rep.append("")
    rep.append("### 3b. Cross-check: innovation likelihood of the fine stage")
    if fine_nis is not None and len(fine_nis):
        d2, ld = fine_nis["d2"].values, fine_nis["logdetS"].values
        ok = np.isfinite(d2) & np.isfinite(ld)
        ll = -0.5 * (d2[ok] + ld[ok] + 3 * math.log(2 * math.pi))
        s3["recorded"] = dict(n=int(ok.sum()), mean_loglik=float(ll.mean()), mean_nis=float(d2[ok].mean()), scale_star=float(d2[ok].mean() / 3))
        rep.append("**As recorded** (`fine_nis`, the filter that produced the logs, q and R as run): N = %d updates, mean innovation log-likelihood "
                   "-1/2 (d^2 + ln|S| + 3 ln 2pi) = %.4f per update, mean NIS = %.3f (expected 3).  If the whole innovation covariance were rescaled by "
                   "c the likelihood would peak at c* = mean(NIS)/3 = %.3f (c* > 1: S too small).  This does not separate q from R." %
                   (ok.sum(), ll.mean(), d2[ok].mean(), d2[ok].mean() / 3))
    else:
        rep.append("`fine_nis` missing: no recorded likelihood.")
    refit = None
    rzp = summ.get("rz", {}).get("params")
    if rzp and args.replay_r == "refit" and cam is not None and cam.mode == "pose":
        refit = (rzp, cam)
    seqs, n0 = ([], 0)
    seqs_logged = []
    if assoc is not None and cands is not None:
        seqs, n0 = build_sequences(assoc, cands, args, refit)
        if refit is not None:
            seqs_logged, _ = build_sequences(assoc, cands, args, None)

    def cap(sq):
        if sq and sum(len(x[0]) for x in sq) > args.replay_max_meas:
            keep, cnt = [], 0
            for x in sq:
                if cnt >= args.replay_max_meas:
                    break
                keep.append(x); cnt += len(x[0])
            return keep
        return sq
    seqs, seqs_logged = cap(seqs), cap(seqs_logged)
    tot = sum(len(x[0]) for x in seqs)

    def profile_both(sq, qz0):
        gxy = np.logspace(math.log10(args.replay_qxy_range[0]), math.log10(args.replay_qxy_range[1]), args.replay_grid)
        gz = np.logspace(math.log10(args.replay_qz_range[0]), math.log10(args.replay_qz_range[1]), args.replay_grid)
        llxy = profile_q(sq, gxy, qz0, "xy"); qxy_s, e1 = peak(gxy, llxy)
        llz = profile_q(sq, gz, qxy_s, "z"); qz_s, e2 = peak(gz, llz)
        llxy = profile_q(sq, gxy, qz_s, "xy"); qxy_s, e1 = peak(gxy, llxy)   # second coordinate-descent pass
        return dict(gxy=gxy, llxy=llxy, gz=gz, llz=llz, q_xy=qxy_s, q_z=qz_s, edge_xy=e1, edge_z=e2, qz_start=qz0)
    if len(seqs) >= 3:
        qz_fixed = prim["q_z"] if np.isfinite(prim["q_z"]) and prim["q_z"] > 0 else YAML_DEFAULTS["q_z"]
        t0 = time.time()
        pr = profile_both(seqs, qz_fixed)
        gxy, llxy, gz, llz, qxy_star, qz_star, edge1, edge2 = pr["gxy"], pr["llxy"], pr["gz"], pr["llz"], pr["q_xy"], pr["q_z"], pr["edge_xy"], pr["edge_z"]
        # NIS of the replay at its own maximum (association fixed, gated pairs only)
        nis_all = np.concatenate([np.array(seq_loglik(x, qxy_star, qz_star)[2]) for x in seqs])
        s3["replay"] = dict(n_sequences=len(seqs), n_measurements=int(tot), q_xy=qxy_star, q_z=qz_star, edge_xy=edge1, edge_z=edge2,
                            qz_start_for_profile=qz_fixed, R_used="refit R(z)" if refit is not None else "R logged by the run",
                            mean_nis_at_max=float(nis_all.mean()), n_nis=int(len(nis_all)))
        if refit is not None and len(seqs_logged) >= 3:
            pl = profile_both(seqs_logged, qz_fixed)
            s3["replay_logged_R"] = dict(q_xy=pl["q_xy"], q_z=pl["q_z"], edge_xy=pl["edge_xy"], edge_z=pl["edge_z"])
        # R-scale profile: refit R multiplied by c, q fixed at the 3a values (q_z: the 3a head-bob value is the only GT-based one)
        cgrid = np.logspace(-2, 0.5, 21)
        llc = []
        for cc in cgrid:
            tot_l, tot_n = 0.0, 0
            for x in seqs:
                l_, n_, _ = seq_loglik((x[0], x[1], x[2] * cc), prim["q_xy"], prim["q_z"])
                tot_l += l_; tot_n += n_
            llc.append(tot_l / max(tot_n, 1))
        cstar, cedge = peak(cgrid, np.array(llc))
        ncs = np.concatenate([np.array(seq_loglik((x[0], x[1], x[2] * cstar), prim["q_xy"], prim["q_z"])[2]) for x in seqs])
        s3["replay_R_scale"] = dict(c_star=cstar, edge=cedge, mean_nis_at_cstar=float(ncs.mean()), q_xy=prim["q_xy"], q_z=prim["q_z"])
        wp = summ.get("rz", {}).get("white")
        if wp and refit is not None:
            sw = cap(build_sequences(assoc, cands, args, (wp, cam))[0])
            if len(sw) >= 3:
                pw = profile_both(sw, qz_fixed)
                nw = np.concatenate([np.array(seq_loglik(x, pw["q_xy"], pw["q_z"])[2]) for x in sw])
                n3a = np.concatenate([np.array(seq_loglik(x, prim["q_xy"], prim["q_z"])[2]) for x in sw])
                n_fit = np.concatenate([np.array(seq_loglik(x, qxy_star, qz_star)[2]) for x in seqs])
                s3["replay_white_R"] = dict(q_xy=pw["q_xy"], q_z=pw["q_z"], edge_xy=pw["edge_xy"], edge_z=pw["edge_z"], mean_nis_at_max=float(nw.mean()),
                                            mean_nis_at_3a_q=float(n3a.mean()), llxy=pw["llxy"].tolist(), gxy=pw["gxy"].tolist(), llz=pw["llz"].tolist(), gz=pw["gz"].tolist())
        rep.append("")
        rep.append("**Replay profile** (maximising the innovation likelihood over q with association held fixed): the K1/K2 filter (CV state, "
                   "Q(dt) as above, per-measurement R = %s, Joseph update, P0 = R of the first measurement for position and 1.0 I for "
                   "velocity) is re-run offline over each track's sequence of assigned measurements (%d sequences, %d measurements, %s%s); "
                   "mean log-likelihood per update is evaluated on a log grid (%d points) of q_xy with q_z = %.3g, then of q_z at the best q_xy, then q_xy again at the best q_z (one coordinate-descent round)."
                   % ("the fitted R(z) of part 2 evaluated at the detection depth and rotated with the camera rotation" if refit is not None else "as logged by the run (fine_cands)",
                      len(seqs), tot, "measurements with no GT id dropped and sequences cut where the GT id changes" if args.replay_gt_clean else "no GT cleaning",
                      "" if tot < args.replay_max_meas else ", capped", args.replay_grid, qz_fixed))
        rep.append("")
        rep.append(md_table(["q_xy", "mean LL/update"], [["%.4g" % q, "%.4f" % l] for q, l in zip(gxy, llxy)]))
        rep.append("")
        rep.append(md_table(["q_z (q_xy = %.3g)" % qxy_star, "mean LL/update"], [["%.4g" % q, "%.4f" % l] for q, l in zip(gz, llz)]))
        rep.append("")
        rep.append("Maximum: q_xy = %.4g%s, q_z = %.4g%s.  Mean NIS of the replay at this maximum = %.2f over %d updates (association fixed, GT-cleaned sequences; expected 3).  Replay time %.0f s." % (
            qxy_star, " (edge of grid)" if edge1 else "", qz_star, " (edge of grid)" if edge2 else "", nis_all.mean(), len(nis_all), time.time() - t0))
        if "replay_logged_R" in s3:
            rl = s3["replay_logged_R"]
            rep.append("Sensitivity: with the R logged by the run (round-1 defaults) instead of the refitted R the maximum is q_xy = %.4g, q_z = %.4g." % (rl["q_xy"], rl["q_z"]))
        rc = s3["replay_R_scale"]
        rep.append("Sensitivity (R scale): with q fixed at the 3a values (q_xy %.3g, q_z %.3g) and the refitted R multiplied by c, the likelihood peaks at c* = %.3g%s, mean replay NIS there %.2f.  "
                   "c* << 1 means the refitted R (GT-residual spread) is much larger than the innovation sequence needs." % (rc["q_xy"], rc["q_z"], rc["c_star"], " (edge)" if rc["edge"] else "", rc["mean_nis_at_cstar"]))
        if "replay_white_R" in s3:
            rw = s3["replay_white_R"]
            rep.append("Sensitivity (R = the white-noise fit of part 2b instead): maximum q_xy = %.4g%s, q_z = %.4g%s; mean replay NIS %.2f at that maximum and %.2f at the 3a q (q_xy %.3g, q_z %.3g)." % (
                rw["q_xy"], " (edge)" if rw["edge_xy"] else "", rw["q_z"], " (edge)" if rw["edge_z"] else "", rw["mean_nis_at_max"], rw["mean_nis_at_3a_q"], prim["q_xy"], prim["q_z"]))
        fig, ax = plt.subplots(1, 2, figsize=(10, 3.4))
        ax[0].semilogx(gxy, llxy, "o-"); ax[0].axvline(qxy_star, c="r"); ax[0].set_xlabel("q_xy"); ax[0].set_ylabel("mean LL / update")
        ax[1].semilogx(gz, llz, "o-"); ax[1].axvline(qz_star, c="r"); ax[1].set_xlabel("q_z")
        fig.tight_layout(); fig.savefig(os.path.join(out_dir, "q_profile.png"), dpi=130); plt.close(fig)
        rep.append("")
        rep.append("![q profile](q_profile.png)")
    else:
        rep.append("\nReplay profile skipped: fewer than 3 usable measurement sequences (assigned fine rows joined to `fine_cands`, %d rows before cleaning)." % n0)
    rep.append("")
    qxy_gt, qz_gt = prim["q_xy"], prim["q_z"]
    rep_ok = "replay" in s3
    ratio_xy = s3["replay"]["q_xy"] / qxy_gt if rep_ok and qxy_gt > 0 else float("nan")
    ratio_z = s3["replay"]["q_z"] / qz_gt if rep_ok and qz_gt > 0 else float("nan")
    s3["ratio_replay_over_gt_xy"] = ratio_xy
    s3["ratio_replay_over_gt_z"] = ratio_z
    disagree_xy = bool(rep_ok and (ratio_xy > 3 or ratio_xy < 1 / 3))
    rec_xy = qxy_gt
    rec_z = s3["replay"]["q_z"] if rep_ok else qz_gt
    txt = ("**Round-2 rule (superseded in round 3 by the ML fit of part 2M; kept as a diagnostic): q_z = the innovation-likelihood replay value (3b) = %s%s; q_xy = the GT-acceleration value (3a, Delta = %.2f s) = %s, "
           "unless 3a and 3b disagree by more than 3x.**  " % (fmt(rec_z), " (at the edge of the grid: a bound, not a peak)" if rep_ok and s3["replay"]["edge_z"] else "",
                                                                args.q_deltas[args.q_primary_index], fmt(rec_xy)))
    if rep_ok:
        txt += ("q_xy: 3b = %s, %.2fx the 3a value, %s.  q_z: 3b = %s, 3a = %s (ratio %.2f; for information, the vertical GT is the head marker)." % (
            fmt(s3["replay"]["q_xy"]), ratio_xy, "**DISAGREE by more than 3x: the 3a value is kept as the rule says, but this is flagged for the coordinating session**" if disagree_xy else "within a factor 3, so 3a is kept",
            fmt(s3["replay"]["q_z"]), fmt(qz_gt), ratio_z))
    else:
        txt += "No replay available: q_z falls back to the 3a value."
    s3["recommended"] = dict(q_xy=rec_xy, q_z=rec_z, source="q_xy: GT accelerations (3a); q_z: innovation-likelihood replay (3b)", disagree_xy=disagree_xy)
    rep.append(txt)



# ----------------------------------------------------------------------------------------------- part 2M: maximum-likelihood noise fit
class MLData:
    """Padded batch of measurement sequences (one per fine track segment) for the vectorised replay of the node's fine-stage filter."""

    def __init__(self, seqs):
        self.B = len(seqs)
        self.L = max(len(s["t"]) for s in seqs)
        B, L = self.B, self.L
        self.t = np.zeros((B, L)); self.z = np.zeros((B, L, 3)); self.dep = np.zeros((B, L)); self.Rot = np.tile(np.eye(3), (B, L, 1, 1))
        self.mask = np.zeros((B, L), dtype=bool); self.tid = np.array([s["tid"] for s in seqs])
        self.gd = np.full((B, L), np.nan)
        for i, s in enumerate(seqs):
            n = len(s["t"])
            self.t[i, :n] = s["t"]; self.z[i, :n] = s["z"]; self.dep[i, :n] = s["depth"]; self.Rot[i, :n] = s["Rot"]; self.mask[i, :n] = True
            if "gd" in s: self.gd[i, :n] = s["gd"]
            self.t[i, n:] = s["t"][-1]
        self.n = int(self.mask.sum())

    def subset(self, idx):
        o = object.__new__(MLData)
        o.t, o.z, o.dep, o.Rot, o.mask, o.tid, o.gd = self.t[idx], self.z[idx], self.dep[idx], self.Rot[idx], self.mask[idx], self.tid[idx], self.gd[idx]
        o.B, o.L = len(idx), self.L
        o.n = int(o.mask.sum())
        return o


_CLIB = [None, False]


def _load_clib():
    """Compile ml_replay.c on first use (gcc, cached next to this file); None if that fails (then the numpy replay is used)."""
    if _CLIB[1]:
        return _CLIB[0]
    _CLIB[1] = True
    if os.environ.get("CALIB_NO_C"):
        return None
    try:
        import ctypes, subprocess, tempfile
        here = os.path.dirname(os.path.abspath(__file__))
        src = os.path.join(here, "ml_replay.c")
        so = os.path.join(tempfile.gettempdir(), "kf_llr_ml_replay_%d.so" % int(os.path.getmtime(src)))
        if not os.path.exists(so):
            tmp = so + ".%d" % os.getpid()
            subprocess.check_call(["gcc", "-O2", "-shared", "-fPIC", "-o", tmp, src, "-lm"])
            os.replace(tmp, so)
        lib = ctypes.CDLL(so)
        dp, ip = ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int)
        lib.ml_replay_c.argtypes = [ctypes.c_int, ctypes.c_int, ip, dp, dp, dp, dp, dp, ip, ip, dp, dp, dp]
        lib.ml_replay_c.restype = None
        _CLIB[0] = lib
    except Exception as e:  # noqa
        print("[calib] C replay unavailable (%s); using numpy" % e, file=sys.stderr)
    return _CLIB[0]


def ml_replay(D, th, collect=False):
    lib = _load_clib()
    if lib is not None:
        return ml_replay_c(lib, D, th, collect)
    return ml_replay_np(D, th, collect)


def ml_replay_c(lib, D, th, collect):
    import ctypes
    q_xy, q_z, a_d, a_l, b_d, b_l = th
    B, L = D.B, D.L
    sd2 = (a_d + b_d * D.dep ** 2) ** 2
    sl2 = (a_l + b_l * D.dep) ** 2
    Rc = np.zeros((B, L, 3, 3)); Rc[..., 0, 0] = sl2; Rc[..., 1, 1] = sl2; Rc[..., 2, 2] = sd2
    Rw = np.ascontiguousarray(np.einsum("blij,bljk,blmk->blim", D.Rot, Rc, D.Rot))
    n = np.ascontiguousarray(D.mask.sum(axis=1).astype(np.int32))
    t = np.ascontiguousarray(D.t, dtype=np.float64); z = np.ascontiguousarray(D.z, dtype=np.float64)
    qa = np.array([q_xy, q_xy, q_z], dtype=np.float64)
    ok = np.zeros((B, L), dtype=np.int32); d2 = np.zeros((B, L)); ld = np.zeros((B, L)); dt = np.zeros((B, L))
    ll = ctypes.c_double(0.0); cnt = ctypes.c_int(0)
    dp, ip = ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int)
    lib.ml_replay_c(B, L, n.ctypes.data_as(ip), t.ctypes.data_as(dp), z.ctypes.data_as(dp), Rw.ctypes.data_as(dp), qa.ctypes.data_as(dp),
                    ctypes.byref(ll), ctypes.byref(cnt), ok.ctypes.data_as(ip), d2.ctypes.data_as(dp), ld.ctypes.data_as(dp), dt.ctypes.data_as(dp))
    if not collect:
        return ll.value, cnt.value
    m = ok == 1
    bidx, kidx = np.nonzero(m)
    D._last_k = kidx
    return ll.value, cnt.value, d2[m], ld[m], dt[m], bidx


def ml_replay_np(D, th, collect=False):
    """Replay of the fine-stage filter over all sequences at once.  th = (q_xy, q_z, a_d, a_l, b_d, b_l).
    CV state (x y z vx vy vz in the work frame, z up), Q(dt) = q [[dt^3/3, dt^2/2],[dt^2/2, dt]] per axis with q = (q_xy, q_xy, q_z) (= G Q G' of the node,
    G a rotation), per-measurement R = C diag(sl^2, sl^2, sd^2) C' with sd = a_d + b_d z^2, sl = a_l + b_l z at the measurement's optical depth z and C the
    camera rotation at the stamp, P0 = R of the first measurement (position) and 1.0 I (velocity), Joseph update.
    Returns total log-likelihood, number of innovations, and (collect) arrays d2, ln|S|, dt-since-previous-measurement, sequence index."""
    q_xy, q_z, a_d, a_l, b_d, b_l = th
    B, L = D.B, D.L
    sd2 = (a_d + b_d * D.dep ** 2) ** 2
    sl2 = (a_l + b_l * D.dep) ** 2
    Rc = np.zeros((B, L, 3, 3)); Rc[..., 0, 0] = sl2; Rc[..., 1, 1] = sl2; Rc[..., 2, 2] = sd2
    Rw = np.einsum("blij,bljk,blmk->blim", D.Rot, Rc, D.Rot)
    x = np.zeros((B, 6)); x[:, :3] = D.z[:, 0]
    P = np.zeros((B, 6, 6)); P[:, :3, :3] = Rw[:, 0]; P[:, 3:, 3:] = np.eye(3)
    qa = np.array([q_xy, q_xy, q_z])
    I6 = np.eye(6)
    ll = 0.0; cnt = 0
    out_d2, out_ld, out_dt, out_b, out_k = [], [], [], [], []
    for k in range(1, L):
        dt = D.t[:, k] - D.t[:, k - 1]
        v = D.mask[:, k] & (dt > 1e-9)
        if not v.any():
            continue
        F = np.tile(I6, (B, 1, 1)); F[:, 0, 3] = F[:, 1, 4] = F[:, 2, 5] = dt
        Q = np.zeros((B, 6, 6))
        for a in range(3):
            Q[:, a, a] = qa[a] * dt ** 3 / 3; Q[:, a, a + 3] = Q[:, a + 3, a] = qa[a] * dt ** 2 / 2; Q[:, a + 3, a + 3] = qa[a] * dt
        xp = np.einsum("bij,bj->bi", F, x)
        Pp = np.einsum("bij,bjk,blk->bil", F, P, F) + Q
        S = Pp[:, :3, :3] + Rw[:, k]
        nu = D.z[:, k] - xp[:, :3]
        Sinv = np.linalg.inv(S)
        d2 = np.einsum("bi,bij,bj->b", nu, Sinv, nu)
        sg, ld = np.linalg.slogdet(S)
        K = np.einsum("bij,bjk->bik", Pp[:, :, :3], Sinv)                 # P H' S^-1
        IKH = np.tile(I6, (B, 1, 1)); IKH[:, :, :3] -= K
        xn = xp + np.einsum("bij,bj->bi", K, nu)
        Pn = np.einsum("bij,bjk,blk->bil", IKH, Pp, IKH) + np.einsum("bij,bjk,blk->bil", K, Rw[:, k], K)
        x = np.where(v[:, None], xn, x)
        P = np.where(v[:, None, None], Pn, P)
        ll += float((-0.5 * (d2 + ld + 3 * math.log(2 * math.pi)))[v].sum()); cnt += int(v.sum())
        if collect:
            out_d2.append(d2[v]); out_ld.append(ld[v]); out_dt.append(dt[v]); out_b.append(np.nonzero(v)[0]); out_k.append(np.full(int(v.sum()), k))
    if collect:
        D._last_k = np.concatenate(out_k)
        return ll, cnt, np.concatenate(out_d2), np.concatenate(out_ld), np.concatenate(out_dt), np.concatenate(out_b)
    return ll, cnt


class MLFit:
    """Bounded maximum-likelihood fit on log-parameters.  free_b = False: b_d = b_l = 0, u = log(q_xy, q_z, a_d, a_l);
    free_b = True: u additionally holds b_d, b_l (linear, >= 0)."""
    LO = dict(q_xy=1e-3, q_z=1e-4, a_d=1e-3, a_l=1e-3)
    HI = dict(q_xy=100.0, q_z=10.0, a_d=1.0, a_l=1.0)
    BMAX = 0.3

    def __init__(self, D, free_b=False):
        self.D, self.free_b = D, free_b
        self.names = ["q_xy", "q_z", "a_d", "a_l"] + (["b_d", "b_l"] if free_b else [])
        self.bounds = [(math.log(self.LO[n]), math.log(self.HI[n])) for n in self.names[:4]] + ([(0.0, self.BMAX)] * 2 if free_b else [])

    def theta(self, u):
        e = np.exp(np.asarray(u[:4], dtype=float))
        b = list(u[4:6]) if self.free_b else [0.0, 0.0]
        return (e[0], e[1], e[2], e[3], b[0], b[1])

    def nll(self, u, D=None):
        ll, n = ml_replay(self.D if D is None else D, self.theta(u))
        return -ll / max(n, 1)

    def optimise(self, u0, D=None, fixed=None):
        """L-BFGS-B from u0; fixed = {index: log value}: those coordinates are held (profile)."""
        D = self.D if D is None else D
        free = [i for i in range(len(u0)) if not fixed or i not in fixed]

        def f(v):
            u = np.array(u0, dtype=float)
            if fixed:
                for i, val in fixed.items(): u[i] = val
            u[free] = v
            return self.nll(u, D)
        v0 = np.array([u0[i] for i in free], dtype=float)
        r = optimize.minimize(f, v0, method="L-BFGS-B", bounds=[self.bounds[i] for i in free], options=dict(maxiter=200, ftol=1e-10, gtol=1e-7))
        u = np.array(u0, dtype=float)
        if fixed:
            for i, val in fixed.items(): u[i] = val
        u[free] = r.x
        return u, float(r.fun)

    def multistart(self, starts, D=None):
        res = []
        for u0 in starts:
            u, f = self.optimise(u0, D)
            res.append((f, u))
        res.sort(key=lambda r: r[0])
        # Nelder-Mead polish of the best
        best_f, best_u = res[0]
        def fnm(u):
            if any(not (lo <= ui <= hi) for ui, (lo, hi) in zip(u, self.bounds)): return 1e9
            return self.nll(u, D)
        r = optimize.minimize(fnm, best_u, method="Nelder-Mead", options=dict(xatol=1e-5, fatol=1e-10, maxiter=600))
        if r.fun < best_f:
            best_f, best_u = float(r.fun), r.x
        return best_u, best_f, res


def ml_hessian_se(fit, u, D, h=0.03):
    """Observed information of the TOTAL log-likelihood in the (log) parameters by central differences; SE = sqrt(diag(H^-1)).
    Coordinates sitting on a bound are held out of the matrix (reported as 'bound')."""
    n = len(u)
    N = D.n
    tot = lambda uu: -fit.nll(uu, D) * N
    onb = [i for i in range(n) if (u[i] - fit.bounds[i][0] < 1e-3) or (fit.bounds[i][1] - u[i] < 1e-3) or (i >= 4 and u[i] < 1e-4)]
    idx = [i for i in range(n) if i not in onb]
    steps = [h if i < 4 else 0.02 for i in range(n)]
    H = np.zeros((len(idx), len(idx)))
    f0 = tot(u)
    for a, i in enumerate(idx):
        for b, j in enumerate(idx):
            if b < a: continue
            def ev(si, sj):
                uu = np.array(u, dtype=float); uu[i] += si * steps[i]; uu[j] += sj * steps[j]; return tot(uu)
            if i == j:
                v = (ev(1, 0) - 2 * f0 + ev(-1, 0)) / steps[i] ** 2
            else:
                v = (ev(1, 1) - ev(1, -1) - ev(-1, 1) + ev(-1, -1)) / (4 * steps[i] * steps[j])
            H[a, b] = H[b, a] = v
    se = np.full(n, np.nan)
    ok = True
    try:
        cov = np.linalg.inv(-H)
        d = np.diag(cov)
        if (d <= 0).any(): ok = False
        else:
            for a, i in enumerate(idx): se[i] = math.sqrt(d[a])
    except np.linalg.LinAlgError:
        ok = False
    return se, onb, ok, f0


def ml_profile(fit, u_hat, D, pidx, grid_log, f_hat_total):
    """Profile total log-likelihood over parameter pidx (log value grid), other free coordinates re-optimised (warm start)."""
    N = D.n
    rows = []
    u_prev = np.array(u_hat, dtype=float)
    for g in grid_log:
        u, f = fit.optimise(u_prev, D, fixed={pidx: g})
        u_prev = u
        rows.append((g, -f * N - f_hat_total))
    return rows


def interval_from_profile(rows, drop=1.92):
    g = np.array([r[0] for r in rows]); l = np.array([r[1] for r in rows])
    i0 = int(np.argmax(l))
    def cross(side):
        rng = range(i0, len(g)) if side > 0 else range(i0, -1, -1)
        prev = None
        for i in rng:
            if l[i] < -drop:
                if prev is None: return None
                j = prev
                return g[j] + (g[i] - g[j]) * (l[j] + drop) / (l[j] - l[i]) if l[j] != l[i] else g[i]
            prev = i
        return None
    return cross(-1), cross(1)


def ml_nis_rows(d2, dt, bidx, args, rng):
    rows, s = [], []
    groups = [("all", np.ones(len(d2), dtype=bool))] + [("[%.2f, %s)" % (lo, "inf" if np.isinf(hi) else "%.2f" % hi), (dt >= lo) & (dt < hi)) for lo, hi in NIS_BINS]
    for name, m in groups:
        N = int(m.sum())
        if N == 0:
            rows.append([name, 0, 0, "n/a", "n/a", "n/a", "n/a"]); continue
        x, tk = d2[m], bidx[m]
        mean = float(x.mean())
        lo, hi = stats.chi2.ppf([0.025, 0.975], 3 * N) / N
        verdict = "within" if lo <= mean <= hi else ("below" if mean < lo else "above")
        ntr = len(np.unique(tk)); ci = "n/a"
        if ntr >= 5 and N >= 20:
            u, inv = np.unique(tk, return_inverse=True)
            sums = np.bincount(inv, weights=x); cnts = np.bincount(inv).astype(float)
            bs = []
            for _ in range(args.bootstrap):
                k = rng.integers(0, len(u), len(u)); bs.append(sums[k].sum() / cnts[k].sum())
            ci = "%.2f-%.2f" % tuple(np.percentile(bs, [2.5, 97.5]))
        rows.append([name, N, ntr, "%.3f" % mean, "%.3f-%.3f" % (lo, hi), verdict, ci])
        s.append(dict(bin=name, N=N, n_seq=ntr, mean_nis=mean, band_lo=float(lo), band_hi=float(hi), verdict=verdict))
    return rows, s


def ml_fit_report(assoc, cands, cam, args, out_dir, rep, summ):
    rep.append("## 2M. Maximum-likelihood noise fit (recommended R and q)")
    s2 = {}
    summ["ml"] = s2
    if assoc is None or cands is None or cam is None or cam.mode != "pose":
        rep.append("**SKIPPED**: needs fine_assoc + fine_cands and a camera pose (`--cam-pose`) so that R can be rotated per measurement.")
        return
    print('[calib] part 2M start', file=sys.stderr, flush=True)
    seqs, n0 = build_sequences(assoc, cands, args, None, geom_cam=cam, mode=args.assoc)
    if len(seqs) < 3:
        rep.append("**SKIPPED**: fewer than 3 usable sequences (%d assigned rows before cleaning)." % n0)
        return
    D = MLData(seqs)
    if args.assoc == "truth":
        assoc_txt = ("the **truth association** (round 4): for each GT person the sequence is ALL observed fine-stage candidates carrying that person's CLEAR-MOT label, in time "
                     "order, whatever the tracker did with them (a candidate the tracker gated out and used to start a new track is still in the sequence), no gate.  Candidates used: %d.  "
                     "The tracker-association fit of rounds 2-3 is selection-biased (a detection whose centroid jumped was gated out at run time, so it never entered the fitted sequences)." % n0)
        cut_txt = (" (CLEAR-MOT Hungarian labels; a person's sequence is cut only where two consecutive labelled candidates are more than %.2f s apart (MAX_TRACKER_AGE), so coasting gaps "
                   "inside a sequence stay in; unlabelled candidates are dropped)" % args.max_tracker_age)
    else:
        assoc_txt = "the recorded associations of the tracker (association held fixed; selection-biased, see the round-4 notes)."
        cut_txt = (" (CLEAR-MOT Hungarian labels; a sequence is cut where the label of the assigned candidate changes and measurements with no label are dropped)")
    t_start = time.time()
    rng = np.random.default_rng(args.seed + 7)
    rep.append("Method (Mehra 1970; Bar-Shalom, Li & Kirubarajan 2001, ch. 5): the noise parameters theta = (q_xy, q_z, a_d, a_l) maximise the mean innovation "
               "log-likelihood `1/N sum_k -1/2 (d_k^2 + ln|S_k| + 3 ln 2pi)` of the node's fine-stage filter replayed over " + assoc_txt + "  The replay is the node's: CV state, Q(dt) = q [[dt^3/3, dt^2/2],[dt^2/2, dt]] per axis in the vertical-aligned work frame (= G Q G' "
               "of the node), per-measurement R = C diag(s_l^2, s_l^2, s_d^2) C' with s_d = a_d + b_d z^2 and s_l = a_l + b_l z at each candidate's optical depth "
               "and C the camera rotation at its stamp, P0 = R of the first measurement (position) and 1.0 I (velocity), Joseph update.  b_d = b_l = 0 in the main "
               "fit; a second fit with b_d, b_l free is the check.  **GT is used only to label and cut the sequences**" + cut_txt + "; GT positions never enter the likelihood.  "
               "Sequences: %d, measurements %d, innovations %d (first measurement of each sequence initialises the filter), up to %d per sequence.  "
               "Bounded L-BFGS-B on log-parameters (bounds q_xy [%g, %g], q_z [%g, %g], a_d [%g, %g], a_l [%g, %g]) from %d starts, then a Nelder-Mead polish of the best.  "
               "The time-since-update below is the gap to the previous measurement *in the replayed sequence* (a cut or a dropped unlabelled measurement makes it "
               "larger than the node's t_since_update)." % (
                   D.B, D.n, D.n - D.B, D.L, MLFit.LO["q_xy"], MLFit.HI["q_xy"], MLFit.LO["q_z"], MLFit.HI["q_z"], MLFit.LO["a_d"], MLFit.HI["a_d"],
                   MLFit.LO["a_l"], MLFit.HI["a_l"], args.ml_starts))
    fit = MLFit(D, free_b=False)
    starts = [np.log([1.0, 0.05, 0.05, 0.03]), np.log([0.34, 0.1, 0.11, 0.14]), np.log([0.03, 0.001, 0.01, 0.01]), np.log([10.0, 1.0, 0.3, 0.3])]
    lo = np.array([math.log(fit.LO[n]) for n in fit.names]); hi = np.array([math.log(fit.HI[n]) for n in fit.names])
    while len(starts) < args.ml_starts:
        starts.append(lo + rng.random(4) * (hi - lo))
    starts = starts[:args.ml_starts]
    u_hat, f_hat, allres = fit.multistart(starts)
    th = fit.theta(u_hat)
    ll_tot = -f_hat * D.n
    rep.append("")
    srows = [[("%.4g" % math.exp(u[0]), "%.4g" % math.exp(u[1]), "%.4g" % math.exp(u[2]), "%.4g" % math.exp(u[3]), "%.5f" % (-f))] for f, u in allres]
    rep.append("Optimum over the starts (mean LL per innovation): " + "; ".join("(%s) -> %s" % (", ".join(r[0][:4]), r[0][4]) for r in srows[:args.ml_starts]) + ".")
    near = [u for f, u in allres if f <= allres[0][0] + 1e-4]
    rep.append("%d of %d starts reached the optimum within 1e-4 per innovation." % (len(near), len(allres)))
    # curvature SE
    print("[calib] multistart done t=%.0fs" % (time.time() - t_start), file=sys.stderr, flush=True)
    se, onb, ok, _ = ml_hessian_se(fit, u_hat, D)
    # profile ranges
    prof = {}
    for pi, nme in enumerate(fit.names):
        g0 = u_hat[pi]
        if args.ml_profile_points <= 0:
            prof[nme] = (np.array([g0]), [(g0, 0.0)], (None, None)); continue
        grid = np.linspace(max(fit.bounds[pi][0], g0 - 1.6), min(fit.bounds[pi][1], g0 + 1.6), args.ml_profile_points)
        grid = np.unique(np.concatenate([grid, [g0]]))
        rows = ml_profile(fit, u_hat, D, pi, grid, ll_tot)
        prof[nme] = (grid, rows, interval_from_profile(rows))
    print("[calib] hessian+profile done t=%.0fs" % (time.time() - t_start), file=sys.stderr, flush=True)
    # cluster bootstrap
    boots = []
    for b in range(args.ml_bootstrap):
        idx = rng.integers(0, D.B, D.B)
        Db = D.subset(idx)
        ub, fb = fit.optimise(u_hat, Db)
        boots.append(ub)
    print("[calib] param bootstrap done t=%.0fs" % (time.time() - t_start), file=sys.stderr, flush=True)
    boots = np.array(boots) if boots else np.zeros((0, 4))
    rows = []
    for i, nme in enumerate(fit.names):
        v = math.exp(u_hat[i])
        sev = v * se[i] if np.isfinite(se[i]) else float("nan")
        plo, phi = prof[nme][2]
        if args.ml_profile_points <= 0:
            pr = "n/a"
        else:
            g_ = prof[nme][0]
            pr = "%s - %s" % (("%.4g" % math.exp(plo)) if plo is not None else "<%.3g (edge)" % math.exp(g_[0]),
                              ("%.4g" % math.exp(phi)) if phi is not None else ">%.3g (edge)" % math.exp(g_[-1]))
        bs = ("%.4g - %.4g" % tuple(np.exp(np.percentile(boots[:, i], [2.5, 97.5])))) if len(boots) >= 10 else "n/a"
        flag = "AT BOUND" if i in onb else ""
        rows.append([nme, "%.5g" % v, ("%.3g" % sev) if np.isfinite(sev) else "n/a", pr, bs, flag, ("%.4g" % YAML_DEFAULTS[nme] if nme in YAML_DEFAULTS else "0")])
    rep.append("")
    rep.append(md_table(["parameter", "ML optimum", "curvature SE (delta method)", "profile-likelihood 95% range (drop 1.92)", "sequence-bootstrap 95%% (%d resamples)" % len(boots), "flag", "round-1 yaml default"], rows))
    rep.append("")
    rep.append("Mean innovation log-likelihood at the optimum %.5f per innovation (total %.2f over %d innovations).  Curvature SE %s.  The SEs treat the innovations as "
               "independent (they are not: one person is tracked for many frames), so the profile range and the sequence-clustered bootstrap, which resamples whole "
               "sequences, are the honest ones.  A parameter at its bound is a bound, not a peak." % (-f_hat, ll_tot, D.n, "computed from the full 4x4 observed information" if ok and not onb else ("computed with bound coordinates held out (%s)" % [fit.names[i] for i in onb] if ok else "not available (information matrix singular)")))
    s2["theta"] = dict(zip(fit.names, [math.exp(x) for x in u_hat]))
    s2["se_delta"] = {n: (math.exp(u_hat[i]) * se[i] if np.isfinite(se[i]) else None) for i, n in enumerate(fit.names)}
    s2["profile_range"] = {n: [None if v is None else math.exp(v) for v in prof[n][2]] for n in fit.names}
    s2["bootstrap_range"] = {n: list(np.exp(np.percentile(boots[:, i], [2.5, 97.5]))) for i, n in enumerate(fit.names)} if len(boots) >= 10 else None
    s2["bound_flags"] = [fit.names[i] for i in onb]
    s2["mean_ll"] = -f_hat; s2["n_innov"] = int(D.n - D.B); s2["n_seq"] = int(D.B)
    s2["n_starts_at_optimum"] = len(near)
    # profile figure
    fig, ax = plt.subplots(1, 4, figsize=(13, 3))
    for i, nme in enumerate(fit.names):
        g, r, _ = prof[nme]
        ax[i].plot(np.exp([x[0] for x in r]), [x[1] for x in r], "o-"); ax[i].axhline(-1.92, c="gray", ls="--"); ax[i].set_xscale("log"); ax[i].set_xlabel(nme)
        ax[i].set_ylim(-8, 0.5)
    ax[0].set_ylabel("profile dLL (total)")
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "ml_profile.png"), dpi=120); plt.close(fig)
    rep.append("")
    rep.append("![ML profile](ml_profile.png)")
    # replayed NIS at the optimum
    ll, cnt, d2, ld, dt, bidx = ml_replay(D, th, collect=True)
    nis_rows, nis_s = ml_nis_rows(d2, dt, bidx, args, rng)
    rep.append("")
    rep.append("**Replayed NIS at the optimum** (innovation d^2 of the replay, expected mean 3, Bar-Shalom 95 % band chi2.ppf([.025,.975], 3N)/N; bins by the gap to the previous "
               "measurement of the sequence; bins above 0.05 s are the coasting cases that matter for re-acquisition; the CI resamples whole sequences):")
    rep.append("")
    rep.append(md_table(["gap (s)", "N", "sequences", "mean NIS", "95% band", "verdict", "sequence-bootstrap CI"], nis_rows))
    s2["nis_replay"] = nis_s
    print("[calib] nis replay done t=%.0fs" % (time.time() - t_start), file=sys.stderr, flush=True)
    # b free: likelihood-ratio check + sequence bootstrap decision (rule fixed before looking, round 4)
    fb = MLFit(D, free_b=True)
    ub0 = np.concatenate([u_hat, [0.0, 0.0]])
    cands_b = [ub0, np.concatenate([u_hat, [0.01, 0.01]]), np.concatenate([u_hat, [0.05, 0.05]])]
    ub, fbv, _ = fb.multistart(cands_b)
    thb = fb.theta(ub)
    llb = -fbv * D.n
    lr = 2 * (llb - ll_tot)
    p = float(stats.chi2.sf(max(lr, 0.0), 2))
    rep.append("")
    rep.append("**Fit with b_d, b_l free** (depth terms s_d = a_d + b_d z^2, s_l = a_l + b_l z; b >= 0, 3 starts): q_xy %.4g, q_z %.4g, a_d %.4g, a_l %.4g, b_d %.4g, b_l %.4g; "
               "mean LL %.5f (b = 0: %.5f), in-sample delta LL = %.5f per innovation; likelihood-ratio statistic 2 dLL = %.2f on 2 dof, p = %.3g (reference only: the innovations are "
               "dependent, so this p is optimistic).  Depth range of the used measurements: 5-95 %% = %.2f-%.2f m." % (
                   thb[0], thb[1], thb[2], thb[3], thb[4], thb[5], -fbv, -f_hat, -fbv + f_hat, lr, p, *np.percentile(D.dep[D.mask], [5, 95])))
    s2["b_free"] = dict(theta=dict(zip(fb.names, thb)), mean_ll=-fbv, lr_stat=lr, p=p, dll_in_sample=-fbv + f_hat)
    keep_b = False
    if args.ml_b_bootstrap > 0 and D.B >= 3:
        rngb = np.random.default_rng(args.seed + 11)
        oob, ins, nb_ok, n_skip = [], [], 0, 0
        for _ in range(args.ml_b_bootstrap):
            idx = rngb.integers(0, D.B, D.B)
            out_idx = np.setdiff1d(np.arange(D.B), idx)
            if len(out_idx) == 0:
                n_skip += 1; continue
            Db, Do = D.subset(idx), D.subset(out_idx)
            u0b, f0b = fit.optimise(u_hat, Db)
            best = None
            for st in (np.concatenate([u0b, [0.0, 0.0]]), ub):
                ubb, fbb = fb.optimise(st, Db)
                if best is None or fbb < best[1]:
                    best = (ubb, fbb)
            ins.append(f0b - best[1])
            l0, n0o = ml_replay(Do, fit.theta(u0b)); l1, _ = ml_replay(Do, fb.theta(best[0]))
            if n0o > 0:
                oob.append((l1 - l0) / n0o)
        oob, ins = np.array(oob), np.array(ins)
        # fixed-parameter resample of sequence contributions (heterogeneity across sequences only; no refit)
        l0f, c0f, d2a, lda, dta, ba = ml_replay(D, th, collect=True)
        l1f, c1f, d2b, ldb, dtb, bb = ml_replay(D, thb, collect=True)
        ll_seq0 = np.bincount(ba, weights=-0.5 * (d2a + lda + 3 * math.log(2 * math.pi)), minlength=D.B)
        ll_seq1 = np.bincount(bb, weights=-0.5 * (d2b + ldb + 3 * math.log(2 * math.pi)), minlength=D.B)
        n_seq = np.bincount(ba, minlength=D.B).astype(float)
        fx = []
        for _ in range(2000):
            k = rngb.integers(0, D.B, D.B)
            fx.append((ll_seq1[k].sum() - ll_seq0[k].sum()) / max(n_seq[k].sum(), 1))
        fx = np.array(fx)
        ci_o = np.percentile(oob, [2.5, 97.5]) if len(oob) >= 10 else (float("nan"), float("nan"))
        ci_i = np.percentile(ins, [2.5, 97.5]) / D.n if len(ins) >= 10 else (float("nan"), float("nan"))
        ci_f = np.percentile(fx, [2.5, 97.5])
        keep_b = bool(len(oob) >= 10 and ci_o[0] > 0)
        rep.append("")
        rep.append("**Decision on b_d, b_l (rule fixed before the fit: keep b free only if the 95 %% sequence-bootstrap CI of the delta LL per innovation excludes 0, otherwise b = 0).**  "
                   "An in-sample delta LL of a nested pair is >= 0 by construction, so the primary statistic is the out-of-bag one: resample the %d sequences with replacement "
                   "(%d resamples, %d skipped for an empty out-of-bag set), refit the b = 0 model and the b-free model on the resample, evaluate both on the sequences left out, "
                   "delta LL per innovation = (LL_free - LL_b0) / N_oob.  Two more views are given for reference: the in-sample delta LL of the refits, and the fixed-parameter "
                   "resample of per-sequence log-likelihoods (full-sample optimum, no refit; shows between-sequence spread only)." % (D.B, len(oob), n_skip))
        rep.append("")
        rep.append(md_table(["statistic", "median", "95% CI", "excludes 0"], [
            ["**out-of-bag delta LL per innovation (primary)**", "%.5f" % np.median(oob), "%.5f to %.5f" % tuple(ci_o), "yes" if ci_o[0] > 0 else "no"],
            ["in-sample delta LL per innovation (refit each resample; >= 0 by construction)", "%.5f" % np.median(ins / D.n), "%.5f to %.5f" % tuple(ci_i), "yes" if ci_i[0] > 0 else "no"],
            ["fixed-parameter sequence resample (no refit)", "%.5f" % np.median(fx), "%.5f to %.5f" % tuple(ci_f), "yes" if ci_f[0] > 0 else "no"]]))
        rep.append("")
        rep.append("**Verdict (rule): b %s.**  %s" % ("kept free" if keep_b else "= 0", "The out-of-bag CI excludes 0." if keep_b else "The out-of-bag CI of the delta LL includes 0 (or too few resamples), so the b = 0 fit is used."))
        s2["b_decision"] = dict(keep_b=keep_b, oob_median=float(np.median(oob)) if len(oob) else None, oob_ci=[float(x) for x in ci_o], insample_ci=[float(x) for x in ci_i],
                                fixed_theta_ci=[float(x) for x in ci_f], n_resamples=int(len(oob)), n_skipped=int(n_skip), oob_samples=[float(x) for x in oob])
    else:
        rep.append("")
        rep.append("b decision skipped (--ml-b-bootstrap 0 or fewer than 3 sequences); b = 0 kept.")
    print("[calib] b decision done t=%.0fs" % (time.time() - t_start), file=sys.stderr, flush=True)
    # tail of the innovations under the chosen parameters
    th_sel = thb if keep_b else th
    ll_s, cnt_s, d2s, lds, dts, bs_ = ml_replay(D, th_sel, collect=True)
    gate = args.fine_gate_chi2
    thr = [("11.34 (chi2_3 99%)", gate, 0.01), ("16.27 (chi2_3 99.9%)", float(stats.chi2.ppf(0.999, 3)), 0.001), ("21.11 (chi2_3 99.99%)", float(stats.chi2.ppf(0.9999, 3)), 0.0001), ("50", 50.0, float(stats.chi2.sf(50.0, 3)))]
    uq, inv = np.unique(bs_, return_inverse=True)
    rngt = np.random.default_rng(args.seed + 13)
    trows = []
    tail = {}
    for name, c, pe in thr:
        fr = float((d2s > c).mean())
        cnt_seq = np.bincount(inv, weights=(d2s > c).astype(float)); n_seqs = np.bincount(inv).astype(float)
        bsf = []
        for _ in range(500):
            k = rngt.integers(0, len(uq), len(uq)); bsf.append(cnt_seq[k].sum() / n_seqs[k].sum())
        lo_, hi_ = np.percentile(bsf, [2.5, 97.5])
        trows.append([name, "%.3f%%" % (100 * pe), "%.2f%%" % (100 * fr), "%.2f%% - %.2f%%" % (100 * lo_, 100 * hi_), int((d2s > c).sum()), "%.1f" % (fr / pe) if pe > 0 else "n/a"])
        tail[name] = dict(frac=fr, ci=[float(lo_), float(hi_)], n=int((d2s > c).sum()), expected=pe)
    qs = np.percentile(d2s, [50, 90, 95, 99, 99.9, 100]); qe = stats.chi2.ppf([0.5, 0.9, 0.95, 0.99, 0.999, 1 - 1.0 / max(len(d2s), 1)], 3)
    # what the tail is made of: candidate-to-GT distance and isolation (truth association only; needs the C replay or the numpy side channel)
    if args.assoc == "truth" and np.isfinite(D.gd).any() and hasattr(D, "_last_k") and len(D._last_k) == len(d2s):
        gdv = D.gd[bs_, D._last_k]
        tl = d2s > gate
        # isolation: is the previous / next innovation of the same sequence also beyond the gate?
        key = {(int(b), int(k)): bool(f) for b, k, f in zip(bs_, D._last_k, tl)}
        iso = [not (key.get((int(b), int(k) - 1), False) or key.get((int(b), int(k) + 1), False)) for b, k in zip(bs_[tl], D._last_k[tl])]
        far = gdv > 0.5
        rep.append("")
        rep.append("**What the tail is made of** (truth association; candidate-to-GT distance = horizontal distance of the candidate to the GT person that labels it, the label gate is %.1f m, so every "
                   "candidate in a sequence is within it; a mislabelled clutter detection or a box merged with a neighbour sits at 0.5-1.0 m, a detector jump of the person's own box is also possible there):" % args.gt_radius)
        rep.append("")
        rep.append(md_table(["group", "N", "median distance to GT (m)", "90 % (m)", "share with distance > 0.5 m"], [
            ["innovations beyond %.2f" % gate, int(tl.sum()), "%.3f" % np.nanmedian(gdv[tl]), "%.3f" % np.nanpercentile(gdv[tl], 90), "%.1f %%" % (100 * np.nanmean(far[tl]))],
            ["other innovations", int((~tl).sum()), "%.3f" % np.nanmedian(gdv[~tl]), "%.3f" % np.nanpercentile(gdv[~tl], 90), "%.1f %%" % (100 * np.nanmean(far[~tl]))]]))
        rep.append("")
        rep.append("Isolated tail innovations (neighbours in the sequence are not beyond the gate): %.0f %% of %d.  Share of ALL innovations with distance > 0.5 m: %.1f %%; of these, %.0f %% are beyond the gate." % (
            100 * float(np.mean(iso)) if len(iso) else float("nan"), int(tl.sum()), 100 * float(np.nanmean(far)), 100 * float(np.mean(tl[far])) if far.any() else float("nan")))
        s2["tail_made_of"] = dict(n_tail=int(tl.sum()), median_gd_tail=float(np.nanmedian(gdv[tl])), share_far_tail=float(np.nanmean(far[tl])), median_gd_other=float(np.nanmedian(gdv[~tl])),
                                  share_far_other=float(np.nanmean(far[~tl])), isolated=float(np.mean(iso)) if len(iso) else None, share_far_all=float(np.nanmean(far)))
    gate_rows = []
    for gname, (glo, ghi) in [("[%.2f, %s)" % (lo_b, "inf" if np.isinf(hi_b) else "%.2f" % hi_b), (lo_b, hi_b)) for lo_b, hi_b in NIS_BINS]:
        m = (dts >= glo) & (dts < ghi)
        if m.sum():
            gate_rows.append([gname, int(m.sum()), "%.2f%%" % (100 * float((d2s[m] > gate).mean())), "%.2f" % float(d2s[m].mean()), "%.2f" % float(np.median(d2s[m]))])
    rep.append("")
    rep.append("**Tail of the replayed innovations at the %s parameters** (is the Gaussian model adequate, or is the detection noise heavy-tailed?  Under a correct Gaussian filter d^2 ~ chi2(3): "
               "1 %% beyond 11.34.  N = %d innovations, %d sequences; CI resamples whole sequences; model unchanged).  The mean NIS is dominated by this tail, see the median row." % (
                   "b-free" if keep_b else "b = 0 (selected)", len(d2s), len(uq)))
    rep.append("")
    rep.append(md_table(["d^2 threshold", "expected under chi2(3)", "observed fraction", "sequence-bootstrap 95% CI", "count", "observed / expected"], trows))
    rep.append("")
    rep.append(md_table(["quantile of d^2", "50%", "90%", "95%", "99%", "99.9%", "max"], [["observed"] + ["%.2f" % v for v in qs], ["chi2(3) (max: 1 - 1/N)"] + ["%.2f" % v for v in qe]]))
    rep.append("")
    rep.append(md_table(["gap (s)", "N", "fraction beyond %.2f" % gate, "mean d^2", "median d^2 (chi2(3): 2.37)"], gate_rows))
    s2["tail"] = dict(params="b_free" if keep_b else "b0", thresholds=tail, quantiles=dict(zip(["p50", "p90", "p95", "p99", "p99.9", "max"], [float(v) for v in qs])), N=int(len(d2s)))
    s2["keep_b"] = keep_b
    # cross-evaluation: the selected parameters replayed on the OTHER association (no refit).  A tracker-association fit evaluated on the truth sequences
    # shows the selection bias directly: NIS well above 3 means the fitted S is too small for the detections the tracker never saw.
    other = "tracker" if args.assoc == "truth" else "truth"
    try:
        seqs_o, _ = build_sequences(assoc, cands, args, None, geom_cam=cam, mode=other)
        if len(seqs_o) >= 3:
            Do = MLData(seqs_o)
            _, _, d2o, _, _, bo = ml_replay(Do, th_sel, collect=True)
            fro = float((d2o > gate).mean())
            rep.append("")
            rep.append("**Cross-evaluation (no refit).** The parameters above replayed on the %s-association sequences (%d sequences, %d innovations): mean NIS %.2f, median %.2f (chi2(3): 3 / 2.37), "
                       "fraction beyond %.2f %.2f %% (expected 1 %%)." % (other, Do.B, len(d2o), float(d2o.mean()), float(np.median(d2o)), gate, 100 * fro))
            s2["cross_eval"] = dict(on=other, n_seq=int(Do.B), n=int(len(d2o)), mean_nis=float(d2o.mean()), median_nis=float(np.median(d2o)), frac_gate=fro)
    except Exception as e:  # noqa
        rep.append("")
        rep.append("Cross-evaluation failed: %s" % e)
    # diagnostic: the GT-residual R fit evaluated through the same replay
    rzp = summ.get("rz", {}).get("params")
    ths = thb if keep_b else th
    s2["recommended"] = dict(q_xy=ths[0], q_z=ths[1], a_d=ths[2], b_d=ths[4] if keep_b else 0.0, a_l=ths[3], b_l=ths[5] if keep_b else 0.0)
    s2["theta_b0"] = dict(zip(["q_xy", "q_z", "a_d", "a_l"], [float(x) for x in th[:4]]))
    s2["time_s"] = time.time() - t_start
    rep.append("")
    rep.append("Fit time %.0f s." % s2["time_s"])
    return D, fit, u_hat


def ml_gt_residual_diag(D, fit, u_hat, summ, rep, args):
    """Diagnostic appended after part 2: the round-2 GT-residual R through the same replay."""
    rzp = summ.get("rz", {}).get("params")
    if not rzp or D is None:
        return
    q_xy, q_z = summ["ml"]["recommended"]["q_xy"], summ["ml"]["recommended"]["q_z"]
    th = (q_xy, q_z, rzp["a_d"], rzp["a_l"], rzp["b_d"], rzp["b_l"])
    ll, cnt, d2, ld, dt, b = ml_replay(D, th, collect=True)
    rep.append("")
    rep.append("Diagnostic (not used): the GT-residual R of part 2 (a_d %.4g, b_d %.3g, a_l %.4g, b_l %.3g) with the ML q through the same replay gives mean NIS %.2f and mean LL %.4f "
               "per innovation, against %.4f at the ML optimum: the GT-residual R carries the slowly varying centroid-minus-marker offset that the filter state absorbs, so it is "
               "too large as a filter R." % (rzp["a_d"], rzp["b_d"], rzp["a_l"], rzp["b_l"], float(d2.mean()), ll / cnt, summ["ml"]["mean_ll"]))
    summ["ml"]["gt_residual_R_diag"] = dict(mean_nis=float(d2.mean()), mean_ll=ll / cnt)


# ----------------------------------------------------------------------------------------------- part 4: NIS
def trunc_chi2_band(c, N, df=3):
    p = stats.chi2.cdf(c, df)
    m1 = df * stats.chi2.cdf(c, df + 2) / p
    m2 = df * (df + 2) * stats.chi2.cdf(c, df + 4) / p
    sd = math.sqrt(m2 - m1 ** 2)
    return m1, m1 - 1.96 * sd / math.sqrt(N), m1 + 1.96 * sd / math.sqrt(N)


def nis_rows(stage, df, args, truncated, rng):
    rows, summ_rows = [], []
    d2 = df["d2"].values
    tsu = df["t_since_update"].values
    trk = df["track_id"].values
    groups = [("all", np.isfinite(d2))] + [("[%.2f, %s)" % (lo, "inf" if np.isinf(hi) else "%.2f" % hi), np.isfinite(d2) & (tsu >= lo) & (tsu < hi)) for lo, hi in NIS_BINS]
    for name, m in groups:
        N = int(m.sum())
        if N == 0:
            rows.append([stage, name, 0, 0, "n/a", "n/a", "n/a", "n/a", "n/a", "n/a"]); continue
        x, tk = d2[m], trk[m]
        mean = float(x.mean())
        lo, hi = stats.chi2.ppf([0.025, 0.975], 3 * N) / N
        verdict = "within" if lo <= mean <= hi else ("below" if mean < lo else "above")
        ntr = len(np.unique(tk))
        # track-clustered bootstrap CI
        ci = "n/a"
        if ntr >= 5 and N >= 20:
            u, inv = np.unique(tk, return_inverse=True)
            sums = np.bincount(inv, weights=x); cnts = np.bincount(inv).astype(float)
            bs = []
            for _ in range(args.bootstrap):
                k = rng.integers(0, len(u), len(u))
                bs.append(sums[k].sum() / cnts[k].sum())
            ci = "%.2f-%.2f" % tuple(np.percentile(bs, [2.5, 97.5]))
        frac99 = float((x > 11.34).mean())
        extra = ""
        if truncated:
            mt, lt, ht = trunc_chi2_band(args.fine_gate_chi2, N)
            vt = "within" if lt <= mean <= ht else ("below" if mean < lt else "above")
            extra = "%.2f-%.2f (mean %.2f): %s" % (lt, ht, mt, vt)
        rows.append([stage, name, N, ntr, "%.3f" % mean, "%.3f-%.3f" % (lo, hi), verdict, ci, "%.3f" % frac99, extra if truncated else "-"])
        summ_rows.append(dict(stage=stage, bin=name, N=N, n_tracks=ntr, mean_nis=mean, band_lo=float(lo), band_hi=float(hi), verdict=verdict))
    return rows, summ_rows


def nis_report(coarse_nis, fine_nis, args, rep, summ):
    rep.append("## 4. Filter consistency (NIS)")
    rep.append("NIS = d^2 = nu' S^-1 nu with S the innovation covariance used by the filter (before the update); expected mean 3 (3 dof).  For N "
               "samples the 95 %% two-sided band on the mean NIS is chi2.ppf([0.025, 0.975], 3N)/N (Bar-Shalom).  Verdict: within / below "
               "(S too large, filter over-cautious) / above (S too small, over-confident).  The band assumes independent samples; consecutive updates of "
               "one track are correlated, so the band is optimistic.  The track-clustered bootstrap CI of the mean (resampling whole tracks) is "
               "shown next to it.  Bins are by time since the track's last real update.  'frac > 11.34' is the share of samples above the chi2(3) 99 %% "
               "point, expected 1 %% (it equals the gate for the fine stage).  Fine-stage updates only exist for pairs that passed the chi2 gate "
               "(%.2f), which truncates the NIS distribution and lowers its mean to ~2.89; the last column gives the band for that truncated "
               "distribution (CLT)." % args.fine_gate_chi2)
    rep.append("")
    rng = np.random.default_rng(args.seed + 1)
    allrows, srows = [], []
    for stage, df, trunc in (("coarse", coarse_nis, False), ("fine", fine_nis, True)):
        if df is None or len(df) == 0:
            rep.append("`%s_nis` missing or empty." % stage); rep.append("")
            continue
        need(df, ["stamp", "track_id", "t_since_update", "d2"], stage + "_nis")
        r, s = nis_rows(stage, df, args, trunc, rng)
        allrows += r; srows += s
    if allrows:
        rep.append(md_table(["stage", "t since update (s)", "N", "tracks", "mean NIS", "95% band (Bar-Shalom)", "verdict", "track-bootstrap CI", "frac > 11.34", "gate-truncated band (fine)"], allrows))
    summ["nis"] = srows


# ----------------------------------------------------------------------------------------------- part 6: beta
def gt_valid_count(gt, stamps):
    c = np.zeros(len(stamps), dtype=int)
    for gid in gt.ids:
        c += np.isfinite(gt.at(gid, stamps)[:, 0]).astype(int)
    return c


def beta_fit(fc, assoc, ftk, ev, gt, logs, args, rep, summ):
    """beta = (observed fine candidates that are not the continuation of a GT-identified track) / frames / V   (1/m^3)."""
    rep.append("## 6. beta (density of new or false candidates)")
    t_lo, t_hi = gt.span()
    stamps = []
    for nme in ("coarse_dets", "fine_cands", "fine_tracks"):
        if logs[nme] is not None and len(logs[nme]):
            stamps.append(logs[nme]["stamp"].values)
    allst = np.unique(skey(np.concatenate(stamps)))
    in_span = lambda sk: (sk >= skey(t_lo)) & (sk <= skey(t_hi))
    n_frames = int(in_span(allst).sum())
    c = fc[in_span(fc["sk"].values)].copy()
    asg = assoc[assoc["assigned"] == 1][["sk", "cand_idx", "track_id"]].drop_duplicates(["sk", "cand_idx"])
    c = c.merge(asg, on=["sk", "cand_idx"], how="left")
    c["assigned"] = c["track_id"].notna()
    # label of every published track row as of strictly before its stamp, and its first stamp
    tr = ftk[["stamp", "track_id"]].copy(); tr["sk"] = skey(tr["stamp"].values)
    first = tr.groupby("track_id")["sk"].min().rename("first_sk")
    tr = tr.join(first, on="track_id")
    e = ev.rename(columns={"sk": "sk_ev"}).assign(sk=lambda d: d["sk_ev"]).sort_values("sk")
    q = tr.copy(); q["row"] = np.arange(len(q)); q = q.sort_values("sk")
    m = pd.merge_asof(q, e[["sk", "track_id", "last_gt"]], on="sk", by="track_id", direction="backward", allow_exact_matches=False).sort_values("row")
    tr["prev_gt"] = m["last_gt"].values
    existing = tr[(tr["first_sk"] < tr["sk"]) & tr["prev_gt"].notna() & (tr["prev_gt"] >= 0)]
    live = existing.groupby("sk")["prev_gt"].apply(lambda x: set(int(v) for v in x)).to_dict()
    cls = []
    for sk, gid, asg_ in zip(c["sk"].values, c["cand_gt"].values, c["assigned"].values):
        if gid < 0:
            cls.append("no_gt")
        elif asg_:
            cls.append("continuation")
        elif gid in live.get(sk, ()):
            cls.append("duplicate_of_tracked_person")
        else:
            cls.append("birth_untracked_person")
    c["cls"] = cls
    cnt = c["cls"].value_counts().to_dict()
    n_no, n_birth, n_dup, n_cont = cnt.get("no_gt", 0), cnt.get("birth_untracked_person", 0), cnt.get("duplicate_of_tracked_person", 0), cnt.get("continuation", 0)
    # frustum volume
    thx, thy = args.img_w / 2.0 / args.cam_fx, args.img_h / 2.0 / args.cam_fy
    V = 4.0 / 3.0 * thx * thy * args.max_depth ** 3
    hfov, vfov = 2 * math.degrees(math.atan(thx)), 2 * math.degrees(math.atan(thy))
    num = n_no + n_birth
    per_frame = num / n_frames
    beta = per_frame / V
    se = math.sqrt(num) / n_frames / V if num > 0 else float("nan")
    beta_incl = (num + n_dup) / n_frames / V
    nvalid = gt_valid_count(gt, c["stamp"].values)
    no_gt_by_valid = {int(k): int(((nvalid == k) & (c["cls"] == "no_gt")).sum()) for k in np.unique(nvalid)}
    frames_by_valid = {}
    fs = np.unique(allst[in_span(allst)]) / 1e6
    fv = gt_valid_count(gt, fs)
    for k in np.unique(fv):
        frames_by_valid[int(k)] = int((fv == k).sum())
    summ["beta"] = dict(n_frames=n_frames, n_observed_candidates=int(len(c)), n_no_gt=n_no, n_birth_untracked_person=n_birth, n_duplicate_of_tracked_person=n_dup,
                        n_continuation=n_cont, per_frame=per_frame, V_m3=V, hfov_deg=hfov, vfov_deg=vfov, max_depth_m=args.max_depth, beta=beta, beta_se_poisson=se,
                        beta_including_duplicates=beta_incl, no_gt_by_n_gt_valid=no_gt_by_valid, frames_by_n_gt_valid=frames_by_valid)
    rep.append("Definition (decision 3 of the coordinating session): beta = [N_no_gt + N_birth] / (N_frames * V).  A fine-stage candidate is counted in the numerator when it is "
               "observed (`fine_cands.observed = 1`) and (a) has no GT id under the per-frame Hungarian labelling of part 0 (clutter / false), or (b) has a GT id g, is not "
               "assigned to any track, and no fine track that existed before this frame carries label g (label = GT id of the track's last real measurement; "
               "= birth of a GT person that is not currently tracked).  Not counted: assigned candidates (continuations), and unassigned candidates whose GT person already has a live track "
               "(duplicates / fragmentation births; they are reported separately and enter the sensitivity line).  Frames = distinct stamps of coarse_dets, fine_cands and fine_tracks inside the GT "
               "time span [%.3f, %.3f]." % (t_lo, t_hi))
    rep.append("")
    rep.append("V = camera frustum truncated at the depth image's max_dist: hfov = 2 atan(W / (2 fx)) = %.1f deg, vfov = 2 atan(H / (2 fy)) = %.1f deg (W x H = %d x %d, fx = %.2f, fy = %.2f, "
               "`umap_node.camera` of rosbag_v11_real.yaml), depth cut %.2f m (`umap_node.max_dist` = 4500 mm / `depth_factor` 1000), planar far face, so V = (4/3) tan(hfov/2) tan(vfov/2) z_max^3 = %.2f m^3." %
               (hfov, vfov, args.img_w, args.img_h, args.cam_fx, args.cam_fy, args.max_depth, V))
    rep.append("")
    rep.append(md_table(["quantity", "value"], [
        ["frames in the GT span", n_frames], ["observed fine candidates in the span", len(c)],
        ["continuation (assigned)", n_cont], ["no GT id (false / clutter)", n_no], ["GT person, untracked, unassigned (birth)", n_birth],
        ["GT person already tracked, unassigned (duplicate / fragmentation)", n_dup],
        ["numerator = no GT + birth", num], ["per frame", "%.4f" % per_frame], ["V (m^3)", "%.2f" % V],
        ["**beta = per frame / V (1/m^3)**", "**%.5f**  (Poisson SE %.5f; frames are autocorrelated, so the SE is optimistic)" % (beta, se)],
        ["sensitivity: also counting duplicates", "%.5f" % beta_incl], ["yaml default", YAML_DEFAULTS["beta"]]]))
    rep.append("")
    rep.append("GT coverage check: no-GT candidates by the number of GT persons with a valid GT sample at the stamp = %s; frames by the same number = %s.  "
               "A no-GT candidate in a frame where a person has no GT sample may be that person, which would inflate beta." % (no_gt_by_valid, frames_by_valid))
    return c


# ----------------------------------------------------------------------------------------------- part 7: tau_v
def gt_speed(gt, gids, stamps, h):
    """Horizontal GT speed (m/s) of person gids[i] at stamps[i]: central difference over +-h (a 2h smoothing window); NaN where GT is not valid at both ends."""
    out = np.full(len(stamps), np.nan)
    for gid in np.unique(gids[gids >= 0]):
        sel = gids == gid
        a, b = gt.at(gid, stamps[sel] - h), gt.at(gid, stamps[sel] + h)
        out[sel] = np.hypot(b[:, 0] - a[:, 0], b[:, 1] - a[:, 1]) / (2 * h)
    return out


def roc_table(speed, moving, static, grid):
    rows = []
    for t in grid:
        tp, fp = int(((speed > t) & moving).sum()), int(((speed > t) & static).sum())
        tpr, fpr = tp / max(moving.sum(), 1), fp / max(static.sum(), 1)
        rows.append((float(t), tp, fp, tpr, fpr, tpr - fpr))
    return rows


def tau_v_report(cd, fc_all, ftk, ev, gt, logs, args, rep, summ):
    rep.append("## 7. Coarse dynamic speed threshold tau_v")
    t_lo, t_hi = gt.span()
    d = cd[(cd["stamp"] >= t_lo) & (cd["stamp"] <= t_hi)].copy()
    xyz = d[["meas_x", "meas_y", "meas_z"]].values
    gid, _, _ = assoc_gt(gt, d["stamp"].values, xyz, args.gt_radius)
    spd = gt_speed(gt, gid, d["stamp"].values, args.tau_gt_halfwindow)
    moving = (gid >= 0) & (spd > args.tau_moving)
    static = (gid < 0) | ((gid >= 0) & (spd < args.tau_static))
    amb = ~(moving | static)
    d["sk"] = skey(d["stamp"].values)
    # the coarse dynamic decision as visible in the logs: the detection reappears as an observed fine candidate at the same stamp
    fo = fc_all[fc_all["observed"] == 1][["sk", "meas_x", "meas_y", "meas_z"]]
    dm = d.reset_index(drop=True).reset_index().rename(columns={"index": "i"}).merge(fo, on="sk", how="left", suffixes=("", "_f"))
    dm["dd"] = np.sqrt((dm["meas_x"] - dm["meas_x_f"]) ** 2 + (dm["meas_y"] - dm["meas_y_f"]) ** 2 + (dm["meas_z"] - dm["meas_z_f"]) ** 2)
    dyn = np.zeros(len(d), dtype=bool)
    dyn[dm.loc[dm["dd"] < 1e-3, "i"].unique()] = True
    s7 = dict(columns_coarse_dets=list(cd.columns), columns_coarse_nis=list(logs["coarse_nis"].columns) if logs["coarse_nis"] is not None else None,
              n_dets=len(d), n_moving=int(moving.sum()), n_static=int(static.sum()), n_static_no_gt=int(((gid < 0)).sum()), n_ambiguous_excluded=int(amb.sum()))
    summ["tau_v"] = s7
    rep.append("Criterion fixed before looking (decision 4): a coarse detection is labelled **moving** if it has a GT id (per-frame Hungarian) and the horizontal GT speed there is > %.2f m/s, "
               "**static** if it has no GT id or the GT speed is < %.2f m/s; in between = excluded.  GT speed = central difference of the interpolated GT over +-%.2f s.  "
               "Choose tau_v maximising Youden's J = TPR - FPR of the rule 'dynamic if coarse speed > tau_v'." % (args.tau_moving, args.tau_static, args.tau_gt_halfwindow))
    rep.append("")
    rep.append("**Coarse track velocities are not in the logs.**  `coarse_dets` columns: %s; `coarse_nis` columns: %s.  Neither carries a coarse-track velocity "
               "(`coarse_nis` has only the innovation nu, which is a position residual).  The ROC of the coarse speed against tau_v therefore cannot be computed from this run, and "
               "**no tau_v is recommended from it**.  Missing: a per-coarse-track-update log `coarse_tracks.csv.gz` with `stamp, track_id, box_idx, vx, vy, vz` "
               "(velocity of the coarse filter state after the update, the quantity the dynamic test compares with DYNAMIC_VELOCITY_THRESHOLD) and the resulting `dynamic` flag; "
               "`box_idx` is the join key to `coarse_dets` (and thus to GT labels)." % (list(cd.columns), s7["columns_coarse_nis"]))
    rep.append("")
    tp, fp = int((dyn & moving).sum()), int((dyn & static).sum())
    s7.update(composite_at_current=dict(tp=tp, fp=fp, tpr=tp / max(moving.sum(), 1), fpr=fp / max(static.sum(), 1), J=tp / max(moving.sum(), 1) - fp / max(static.sum(), 1)))
    rep.append("What the logs do show: the coarse stage's own composite decision at the run's tau_v = 0.10 (together with its IoU / distance / status tests, which are unchanged), read as "
               "'the detection re-appears as an observed fine candidate at the same stamp'.  Detections: %d (moving %d, static %d of which no GT id %d, excluded as ambiguous %d).  "
               "**TPR = %d/%d = %.3f, FPR = %d/%d = %.3f, J = %.3f** (a single operating point, not an ROC)." %
               (len(d), moving.sum(), static.sum(), (gid < 0).sum(), amb.sum(), tp, moving.sum(), tp / max(moving.sum(), 1), fp, static.sum(), fp / max(static.sum(), 1), s7["composite_at_current"]["J"]))
    # proxy: fine-track velocities of updated rows
    ft = ftk[ftk["updated"] == 1].copy(); ft["sk"] = skey(ft["stamp"].values)
    e = ev.rename(columns={"sk": "sk"})[["track_id", "sk", "last_gt"]].drop_duplicates(["track_id", "sk"])
    ft = ft.merge(e, on=["track_id", "sk"], how="left")
    ft["last_gt"] = ft["last_gt"].fillna(-1).astype(np.int64)
    ft = ft[(ft["stamp"] >= t_lo) & (ft["stamp"] <= t_hi)]
    gsp = gt_speed(gt, ft["last_gt"].values, ft["stamp"].values, args.tau_gt_halfwindow)
    fsp = np.hypot(ft["vx"].values, ft["vy"].values)  # work frame: x, y horizontal
    mv = (ft["last_gt"].values >= 0) & (gsp > args.tau_moving)
    st = (ft["last_gt"].values < 0) | ((ft["last_gt"].values >= 0) & (gsp < args.tau_static))
    grid = [0.0, 0.05, 0.10, 0.15, 0.20, 0.30, 0.40, 0.50, 0.75, 1.0]
    roc = roc_table(fsp, mv, st, grid)
    s7["fine_proxy"] = dict(n_rows=len(ft), n_moving=int(mv.sum()), n_static=int(st.sum()), roc=roc,
                            median_speed_moving=float(np.median(fsp[mv])) if mv.any() else None, median_speed_static=float(np.median(fsp[st])) if st.any() else None)
    rep.append("")
    rep.append("Proxy considered and **rejected as a basis for tau_v**: horizontal speed of the *fine* tracks (`fine_tracks` vx, vy on updated rows; %d rows, moving %d, static %d).  The fine filter has "
               "the same model and nearly the same measurements as the coarse filter, but its population is only the candidates that the coarse stage already called dynamic at tau_v = 0.10, "
               "so static objects are censored below the selection boundary and the FPR column is conditional on having passed the very test being tuned; the warm-start velocity "
               "(5 m/s cap, report round 1 item 5) also enters.  The table is shown only to document that; do not read a threshold from it." % (len(ft), mv.sum(), st.sum()))
    rep.append("")
    rep.append(md_table(["speed > tau (m/s)", "TP", "FP", "TPR", "FPR", "J"], [["%.2f" % r[0], r[1], r[2], "%.3f" % r[3], "%.3f" % r[4], "%+.3f" % r[5]] for r in roc]))


def tau_v_roc(ct, cd, gt, args, out_dir, rep, summ):
    """Round-3 tau_v from the coarse_tracks log.  Criterion fixed before looking (round-3 work package):
    each coarse-track frame that was updated by a detection (matched = 1, not a birth) is labelled by the GT person of that detection (CLEAR-MOT Hungarian
    label of the detection in coarse_dets, via box_idx): **moving** if the smoothed GT horizontal speed (central difference over +-0.25 s) > 0.20 m/s,
    **static** if the detection has no GT id or the GT speed < 0.05 m/s, excluded in between.  ROC of the rule 'speed > tau' with speed = |v| of the
    coarse KF state after the update (the quantity the dynamic test compares with DYNAMIC_VELOCITY_THRESHOLD); tau_v = argmax Youden J = TPR - FPR."""
    rep.append("## 7. Coarse dynamic speed threshold tau_v (ROC of the coarse KF speed)")
    t_lo, t_hi = gt.span()
    d = cd[(cd["stamp"] >= t_lo) & (cd["stamp"] <= t_hi)].copy().reset_index(drop=True)
    gid, _, _ = assoc_gt(gt, d["stamp"].values, d[["meas_x", "meas_y", "meas_z"]].values, args.gt_radius)
    spd_gt = gt_speed(gt, gid, d["stamp"].values, args.tau_gt_halfwindow)
    d["gid"], d["gt_speed"] = gid, spd_gt
    d["sk"] = skey(d["stamp"].values)
    c = ct.copy(); c["sk"] = skey(c["stamp"].values)
    n_all = len(c)
    c = c[(c["stamp"] >= t_lo) & (c["stamp"] <= t_hi)]
    n_born = int((c["born"] == 1).sum()) if "born" in c else 0
    n_unm = int(((c["box_idx"] < 0)).sum())
    c = c[(c["matched"] == 1) & (c["box_idx"] >= 0)]
    m = c.merge(d[["sk", "box_idx", "gid", "gt_speed"]], on=["sk", "box_idx"], how="left")
    n_nolabel = int(m["gid"].isna().sum())
    m = m[m["gid"].notna()]
    gidv, gsp = m["gid"].values.astype(np.int64), m["gt_speed"].values
    moving = (gidv >= 0) & (gsp > args.tau_moving)
    static = (gidv < 0) | ((gidv >= 0) & (gsp < args.tau_static))
    amb = ~(moving | static)
    sp = m["speed"].values
    fine_grid = np.round(np.arange(0.0, 3.0001, 0.01), 4)
    roc = roc_table(sp, moving, static, fine_grid)
    J = np.array([r[5] for r in roc])
    ib = int(np.argmax(J))
    tau_star = float(fine_grid[ib])
    near = fine_grid[J >= J[ib] - 0.02]
    def at(t):
        j = int(np.argmin(np.abs(fine_grid - t))); return roc[j]
    cur = at(0.10)
    # AUC of the speed as a score for moving vs static
    sc_m, sc_s = sp[moving], sp[static]
    auc = float(stats.mannwhitneyu(sc_m, sc_s, alternative="greater").statistic / (len(sc_m) * len(sc_s))) if len(sc_m) and len(sc_s) else float("nan")
    # the coarse composite decision (is_dynamic after isDynamicTracker) as it ran, one operating point
    dyn = m["is_dynamic"].values == 1
    tp, fp = int((dyn & moving).sum()), int((dyn & static).sum())
    comp = (tp / max(moving.sum(), 1), fp / max(static.sum(), 1))
    rep.append("Population: coarse_tracks rows %d; inside the GT span and updated by an association match (matched = 1, box_idx >= 0): %d (excluded: births %d, tracker rows without a detection this frame %d, "
               "rows whose detection is not in coarse_dets %d); labelled moving %d, static %d (of which no GT id %d), ambiguous GT speed in [%.2f, %.2f] excluded %d.  "
               "Criterion fixed before looking: moving = GT id and smoothed GT speed (central difference +-%.2f s) > %.2f m/s; static = no GT id or GT speed < %.2f m/s; tau_v = argmax of Youden's J = TPR - FPR of "
               "'dynamic if coarse speed > tau' over a 0.01 m/s grid.  Speed = |v| of the coarse KF state after the update (3-D norm, as in the node's test)." % (
                   n_all, len(c), n_born, n_unm, n_nolabel, int(moving.sum()), int(static.sum()), int((gidv < 0).sum()), args.tau_static, args.tau_moving, int(amb.sum()),
                   args.tau_gt_halfwindow, args.tau_moving, args.tau_static))
    rep.append("")
    rep.append("**tau_v = %.2f m/s (Youden J = %.3f, TPR %.3f, FPR %.3f).  At the current 0.10: J = %.3f (TPR %.3f, FPR %.3f).**  J within 0.02 of its maximum for tau in [%.2f, %.2f] "
               "(the maximum is a plateau of that width, not a sharp peak).  AUC of the speed as a moving-vs-static score: %.3f.  The node's composite decision as it ran "
               "(is_dynamic after isDynamicTracker, which adds the sustained-velocity, displacement and status-history tests to the speed test): TPR %.3f, FPR %.3f, J %.3f." % (
                   tau_star, roc[ib][5], roc[ib][3], roc[ib][4], cur[5], cur[3], cur[4], near.min(), near.max(), auc, comp[0], comp[1], comp[0] - comp[1]))
    rep.append("")
    grid_show = [0.0, 0.025, 0.05, 0.075, 0.10, 0.125, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50, 0.75, 1.0, 1.5, 2.0]
    rows = []
    for t in sorted(set(grid_show + [tau_star])):
        r = at(t)
        rows.append(["%.3f" % r[0] + (" (chosen)" if abs(r[0] - tau_star) < 1e-9 else "") + (" (current)" if abs(r[0] - 0.10) < 1e-9 else ""), r[1], r[2], "%.3f" % r[3], "%.3f" % r[4], "%+.3f" % r[5]])
    rep.append(md_table(["speed > tau (m/s)", "TP", "FP", "TPR", "FPR", "J"], rows))
    rep.append("")
    rep.append("Speed quantiles (m/s) moving / static: median %.3f / %.3f, 25-75 %% %s / %s." % (
        np.median(sc_m) if len(sc_m) else float("nan"), np.median(sc_s) if len(sc_s) else float("nan"),
        "%.3f-%.3f" % tuple(np.percentile(sc_m, [25, 75])) if len(sc_m) else "n/a", "%.3f-%.3f" % tuple(np.percentile(sc_s, [25, 75])) if len(sc_s) else "n/a"))
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.4))
    ax[0].plot([r[4] for r in roc], [r[3] for r in roc], "-"); ax[0].plot([cur[4]], [cur[3]], "ro"); ax[0].plot([roc[ib][4]], [roc[ib][3]], "gs")
    ax[0].plot([0, 1], [0, 1], "k:"); ax[0].set_xlabel("FPR"); ax[0].set_ylabel("TPR"); ax[0].set_title("ROC of coarse speed (red 0.10, green chosen)")
    ax[1].plot(fine_grid, J); ax[1].axvline(tau_star, c="g"); ax[1].axvline(0.10, c="r"); ax[1].set_xlabel("tau (m/s)"); ax[1].set_ylabel("Youden J")
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "tau_v_roc.png"), dpi=120); plt.close(fig)
    rep.append("")
    rep.append("![tau_v ROC](tau_v_roc.png)")
    summ["tau_v"] = dict(mode="coarse_tracks", tau_star=tau_star, J_star=roc[ib][5], tpr_star=roc[ib][3], fpr_star=roc[ib][4], J_at_0p10=cur[5], tpr_at_0p10=cur[3], fpr_at_0p10=cur[4],
                         plateau=[float(near.min()), float(near.max())], auc=auc, n_moving=int(moving.sum()), n_static=int(static.sum()), n_ambiguous=int(amb.sum()),
                         composite=dict(tpr=comp[0], fpr=comp[1]), roc=[list(map(float, r)) for r in roc[::5]])


# ----------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run-dir", required=True, help="dir with the K6 logs")
    ap.add_argument("--gt", required=True, help="GT csv: t,gt_id,x,y,z in the tracker output frame")
    ap.add_argument("--backbone", required=True, choices=["clip_vitb32", "dinov2_vits14", "resnet50"])
    ap.add_argument("--domain", required=True, choices=["real", "sim"])
    ap.add_argument("--out", required=True, help="output dir (created; refuses to reuse one with report.md)")
    ap.add_argument("--cam-pose", help="csv t,x,y,z,qx,qy,qz,qw = odom<-camera_optical")
    ap.add_argument("--cam-origin", nargs=3, type=float, metavar=("X", "Y", "Z"), help="fixed camera origin in odom when no --cam-pose (default 0 0 0)")
    ap.add_argument("--cam-axis", nargs=2, type=float, metavar=("AX", "AY"), help="fixed horizontal optical-axis direction in odom when no --cam-pose")
    ap.add_argument("--up-axis", default="z", help="log-frame axis that points UP: z (default, odom/legacy), -y (camera optical frame x right, y down, z forward). "
                    "GT, detections, tracks, cam pose and R are rotated into a z-up work frame before any horizontal/vertical split")
    ap.add_argument("--gt-radius", type=float, default=1.0, help="GT association radius, horizontal (m)")
    ap.add_argument("--label-rule", choices=["hungarian", "nearest"], default="hungarian",
                    help="GT labelling: hungarian = CLEAR-MOT one-to-one per frame (default); nearest = round-1 rule (nearest GT person within the radius, per row)")
    ap.add_argument("--gt-max-gap", type=float, default=0.2, help="max gap between GT samples bracketing a query (s)")
    ap.add_argument("--gt-time-offset", type=float, default=0.0, help="add to GT sample times (s)")
    ap.add_argument("--gt-noise-sigma", type=float, default=0.0, help="GT position noise std (m), subtracted in the q fit")
    ap.add_argument("--bin-width", type=float, default=0.04, help="appearance histogram bin width on [-1,1]")
    ap.add_argument("--smooth-sigma", type=float, default=1.0, help="gaussian smoothing of histogram counts (bins)")
    ap.add_argument("--floor-count", type=float, default=0.5, help="floor for smoothed bin counts")
    ap.add_argument("--grid-step", type=float, default=0.01, help="step of the s grid in the output llr csv")
    ap.add_argument("--llr-clip", type=float, default=4.0, help="L used only for the clipped-fraction diagnostic")
    ap.add_argument("--no-birth-bootstrap", dest="birth_bootstrap", action="store_false", help="do not use the first fine_tracks row as a track's first measurement")
    ap.add_argument("--track-label-window", type=int, default=1, help="track GT id = majority of the labels of its last K real measurements (1 = the last one only, spec rule)")
    ap.add_argument("--truth-cands", help="TEST HOOK for synthetic data only: csv stamp,cand_idx,true_gid replacing the nearest-GT candidate labels")
    ap.add_argument("--reacq-gap", type=float, default=0.5, help="re-acquisition pairs: t_since_update >= this (s)")
    ap.add_argument("--cam-fx", type=float, default=605.3289, help="depth camera fx (beta volume)")
    ap.add_argument("--cam-fy", type=float, default=603.8844, help="depth camera fy (beta volume)")
    ap.add_argument("--img-w", type=int, default=640)
    ap.add_argument("--img-h", type=int, default=480)
    ap.add_argument("--max-depth", type=float, default=4.5, help="sensing depth cut (m), umap_node.max_dist / depth_factor")
    ap.add_argument("--tau-moving", type=float, default=0.20, help="tau_v labels: GT speed above this = moving (m/s)")
    ap.add_argument("--tau-static", type=float, default=0.05, help="tau_v labels: no GT id or GT speed below this = static (m/s)")
    ap.add_argument("--tau-gt-halfwindow", type=float, default=0.25, help="GT speed = central difference over +-this (s)")
    ap.add_argument("--rz-bin-width", type=float, default=0.5)
    ap.add_argument("--rz-min-bin", type=int, default=30)
    ap.add_argument("--rz-trunc-frac", type=float, default=3.0, help="bins with robust spread >= gt-radius/this are not fitted")
    ap.add_argument("--gt-ambig-margin", type=float, default=0.0, help="exclude candidates whose 2nd-nearest GT person is within this margin (m) of the nearest (0 = off, spec rule)")
    ap.add_argument("--bootstrap", type=int, default=200)
    ap.add_argument("--no-scan-offset", dest="scan_offset", action="store_false")
    ap.add_argument("--q-smooth", type=float, default=0.2, help="SG window for GT velocity (s)")
    ap.add_argument("--q-deltas", type=float, nargs="+", default=[0.1, 0.2, 0.5, 1.0], help="lags Delta (s) of the velocity increments")
    ap.add_argument("--q-primary-index", type=int, default=1, help="index into --q-deltas of the recommended lag (default 0.2 s)")
    ap.add_argument("--frame-dt", type=float, default=None, help="tracker update interval, for the report text only")
    ap.add_argument("--replay-max-meas", type=int, default=40000)
    ap.add_argument("--replay-grid", type=int, default=21)
    ap.add_argument("--replay-r", choices=["refit", "logged"], default="refit", help="R used in the q replay: the R(z) refitted in part 2 (default; needs --cam-pose) or the R logged by the run")
    ap.add_argument("--replay-qxy-range", type=float, nargs=2, default=[0.01, 30.0])
    ap.add_argument("--replay-qz-range", type=float, nargs=2, default=[0.0001, 3.0])
    ap.add_argument("--no-replay-gt-clean", dest="replay_gt_clean", action="store_false")
    ap.add_argument("--fine-gate-chi2", type=float, default=11.34)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--ml-profile-points", type=int, default=13, help="grid points per parameter of the ML profile likelihood (0 = off)")
    ap.add_argument("--ml-starts", type=int, default=8, help="number of starts of the ML fit")
    ap.add_argument("--assoc", choices=["truth", "tracker"], default="truth",
                    help="part 2M association: 'truth' (default, round 4) = all observed fine candidates carrying a GT person's CLEAR-MOT label, cut only at gaps > --max-tracker-age; "
                         "'tracker' = the tracker's recorded assignments (rounds 2-3; selection-biased: candidates it gated out never enter)")
    ap.add_argument("--max-tracker-age", type=float, default=1.0, help="truth association: cut a person's sequence at gaps longer than this (s) (MAX_TRACKER_AGE)")
    ap.add_argument("--ml-b-bootstrap", type=int, default=100, help="sequence bootstrap resamples of the b_d,b_l likelihood-ratio decision (0 = off)")
    ap.add_argument("--ml-bootstrap", type=int, default=30, help="sequence-clustered bootstrap resamples of the ML fit (0 = off)")
    ap.set_defaults(birth_bootstrap=True, scan_offset=True, replay_gt_clean=True)
    argv = sys.argv[1:]
    for i, tok in enumerate(argv):  # argparse reads a bare "-y" as a flag: accept "--up-axis -y" as well as "--up-axis=-y"
        if tok == "--up-axis" and i + 1 < len(argv) and re.fullmatch(r"-[xyz]", argv[i + 1]):
            argv[i:i + 2] = ["--up-axis=" + argv[i + 1]]
            break
    args = ap.parse_args(argv)

    guard_paths([args.run_dir, args.gt, args.cam_pose, args.out])
    out = args.out
    if os.path.exists(os.path.join(out, "report.md")):
        sys.exit("output dir %s already has a report.md; use a new dir" % out)
    os.makedirs(out, exist_ok=True)

    global LABEL_RULE
    LABEL_RULE = args.label_rule
    W = up_rotation(args.up_axis)
    gtdf = pd.read_csv(args.gt)
    apply_W_points(gtdf, W, ["x", "y", "z"])
    args.gt_df = gtdf
    gt = GT(gtdf, args.gt_max_gap, args.gt_time_offset)
    cam = CamModel(args.cam_pose, args.cam_origin, args.cam_axis, W)

    logs, paths = {}, {}
    for nme in LOG_NAMES:
        logs[nme], paths[nme] = read_log(args.run_dir, nme)
    # log-frame -> work frame (z up); identity for --up-axis z
    R6 = ["R00", "R01", "R02", "R11", "R12", "R22"]
    if logs["coarse_dets"] is not None:
        apply_W_points(logs["coarse_dets"], W, ["meas_x", "meas_y", "meas_z"]); apply_W_cov(logs["coarse_dets"], W, R6)
    if logs["fine_cands"] is not None:
        apply_W_points(logs["fine_cands"], W, ["meas_x", "meas_y", "meas_z"]); apply_W_cov(logs["fine_cands"], W, R6)
    if logs["fine_tracks"] is not None:
        apply_W_points(logs["fine_tracks"], W, ["x", "y", "z"])
    rep, summ = [], dict(backbone=args.backbone, domain=args.domain, run_dir=os.path.abspath(args.run_dir), gt=os.path.abspath(args.gt),
                         cam=cam.note, argv=sys.argv[1:])
    rep.append("# KF / LLR calibration report")
    rep.append("")
    rep.append("Generated %s by `calib.py`.  **Development data only** (spec section 4): the path guard refused the test bags' names, but the "
               "operator is responsible for the run being a development run." % time.strftime("%Y-%m-%d %H:%M:%S"))
    rep.append("")
    rep.append("## 0. Inputs")
    rows = [["run dir", os.path.abspath(args.run_dir)], ["backbone / domain", "%s / %s" % (args.backbone, args.domain)],
            ["up axis of the log frame", "%s; work frame rows (x_w, y_w, z_w=up) in log coordinates = %s" % (args.up_axis, np.round(W, 3).tolist())]]
    for nme in LOG_NAMES:
        rows.append([nme, "%s (%d rows)" % (paths[nme], len(logs[nme])) if logs[nme] is not None else "MISSING"])
    t_lo, t_hi = gt.span()
    rows += [["GT", "%s: %d samples, %d ids, t in [%.3f, %.3f]; query valid only between samples <= %.2f s apart; clock offset applied %+.3f s" %
              (os.path.abspath(args.gt), len(gtdf), len(gt.ids), t_lo, t_hi, args.gt_max_gap, args.gt_time_offset)],
             ["camera for the R(z) decomposition", cam.note]]
    # stamp overlap check
    for nme in ("fine_assoc", "coarse_dets"):
        if logs[nme] is not None and len(logs[nme]) and "stamp" in logs[nme]:
            st = logs[nme]["stamp"].values
            ov = float(((st >= t_lo) & (st <= t_hi)).mean())
            rows.append(["%s stamps inside the GT time span" % nme, "%.1f %%  (t in [%.3f, %.3f])" % (100 * ov, st.min(), st.max())])
            if ov < 0.5:
                rep.append("**WARNING: less than half of the %s stamps lie inside the GT time span; the time bases probably differ.**" % nme)
    if logs["fine_tracks"] is not None:
        ft = logs["fine_tracks"]
        pcols = [c for c in ft.columns if re.fullmatch(r"P\d*", c) or re.fullmatch(r"P_?\d+(_?\d+)?", c)]
        nanP = int(ft[pcols].isna().sum().sum()) if pcols else None
        rows.append(["NaN in fine_tracks P columns (%s)" % ",".join(pcols), nanP if nanP is not None else "no P columns found"])
        summ["fine_tracks_nan_P"] = nanP
        nonfin = int((~np.isfinite(ft[["x", "y", "z"]].values)).sum()) if all(c in ft.columns for c in "xyz") else None
        rows.append(["non-finite fine_tracks positions", nonfin])
    rep.append("")
    rep.append(md_table(["item", "value"], rows))
    rep.append("")

    # prepare pair table for part 1
    fa, fc, ftk = logs["fine_assoc"], logs["fine_cands"], logs["fine_tracks"]
    assoc, fc_all, ev, ft2 = None, None, None, None
    if fa is not None and fc is not None and len(fa):
        need(fa, ["stamp", "track_id", "cand_idx", "assigned", "s"], "fine_assoc")
        need(fc, ["stamp", "cand_idx", "meas_x", "meas_y", "meas_z"], "fine_cands")
        fa = fa.copy(); fc = fc.copy()
        fa["sk"] = skey(fa["stamp"]); fc["sk"] = skey(fc["stamp"])
        fc = fc.drop_duplicates(["sk", "cand_idx"])
        fc_all = fc.copy()
        if "observed" in fc:
            fc = fc[fc["observed"] == 1]
        gid, d1, _ = assoc_gt(gt, fc["stamp"].values, fc[["meas_x", "meas_y", "meas_z"]].values, args.gt_radius)
        with np.errstate(invalid="ignore"):
            amb = (assoc_gt.last_second - d1) < max(args.gt_ambig_margin, 0.3)
        summ["n_candidates_gt_ambiguous_0.3m"] = int((amb & (gid >= 0)).sum())
        summ["n_candidates_gt_matched"] = int((gid >= 0).sum())
        if args.gt_ambig_margin > 0:
            gid = np.where(amb, -1, gid)
        cg = fc[["sk", "cand_idx"]].copy(); cg["cand_gt"] = gid; cg["cand_gd"] = d1
        if args.truth_cands:  # synthetic-validation hook only: exact candidate labels instead of nearest-GT labels
            tcd = pd.read_csv(args.truth_cands); tcd["sk"] = skey(tcd["stamp"])
            cg = cg.drop(columns="cand_gt").merge(tcd[["sk", "cand_idx", "true_gid"]].rename(columns={"true_gid": "cand_gt"}), on=["sk", "cand_idx"], how="left")
            cg["cand_gt"] = cg["cand_gt"].fillna(-1).where(cg["cand_gt"] > 0, -1).astype(np.int64)
            args.birth_bootstrap = False
        fc = fc.merge(cg, on=["sk", "cand_idx"], how="left")
        fc["cand_gt"] = fc["cand_gt"].fillna(-1).astype(np.int64)
        assoc = fa.merge(cg, on=["sk", "cand_idx"], how="left")
        assoc["cand_gt"] = assoc["cand_gt"].fillna(-1).astype(np.int64)
        ft2 = None
        if ftk is not None and all(c in ftk.columns for c in ("stamp", "track_id", "x", "y", "z", "updated")):
            ft2 = ftk
        cand_pos = fc[["sk", "meas_x", "meas_y", "meas_z"]].copy(); cand_pos["cand_gt"] = gid
        assoc["trk_gt"], nb = build_last_measurement_gt(assoc, cand_pos, ft2, gt, args.gt_radius, args.birth_bootstrap, args.track_label_window)
        ev, _ = track_events(assoc, cand_pos, ft2, args.birth_bootstrap)
        rep.append("(Part 1 setup: %d track-birth measurements bootstrapped from fine_tracks.)" % nb)
        rep.append("")
        appearance_calibration(assoc, args, out, rep, summ)
    else:
        rep.append("## 1. Appearance LLR\n\n**SKIPPED**: fine_assoc / fine_cands missing or empty.")
    rep.append("")
    mlres = ml_fit_report(assoc, fc, cam, args, out, rep, summ)
    rep.append("")
    if logs["coarse_dets"] is not None and len(logs["coarse_dets"]):
        rz_fit(logs["coarse_dets"], gt, cam, args, out, rep, summ)
        if mlres:
            ml_gt_residual_diag(*mlres, summ, rep, args)
    else:
        rep.append("## 2. R(z)\n\n**SKIPPED**: coarse_dets missing or empty.")
    rep.append("")
    print('[calib] q_fit start', file=sys.stderr, flush=True)
    q_fit(gt, assoc, fc, logs["fine_nis"], args, out, rep, summ, cam)
    rep.append("")
    nis_report(logs["coarse_nis"], logs["fine_nis"], args, rep, summ)
    rep.append("")
    if assoc is not None and ft2 is not None and ev is not None:
        beta_fit(fc, assoc, ft2, ev, gt, logs, args, rep, summ)
        rep.append("")
        if logs["coarse_dets"] is not None and logs["coarse_tracks"] is not None and len(logs["coarse_tracks"]):
            need(logs["coarse_tracks"], ["stamp", "track_id", "box_idx", "speed", "is_dynamic", "matched"], "coarse_tracks")
            tau_v_roc(logs["coarse_tracks"], logs["coarse_dets"], gt, args, out, rep, summ)
            rep.append("")
        elif logs["coarse_dets"] is not None and "observed" in fc_all:
            tau_v_report(logs["coarse_dets"], fc_all, ft2, ev, gt, logs, args, rep, summ)
            rep.append("")
    # recommended yaml: round 3 = ML fit (part 2M); fall back to the round-2 sources only when the ML fit could not run
    rep.append("## 5. Parameters to carry into the yaml (all from this report; verdicts are the operator's)")
    y = []
    mlr = summ.get("ml", {}).get("recommended")
    p = summ.get("rz", {}).get("params")
    if mlr:
        y += ["# ML fit (part 2M), association = %s, b decision: %s" % (args.assoc, "b free" if summ["ml"].get("keep_b") else "b_d = b_l = 0"), "kf/q_xy: %.5g" % mlr["q_xy"], "kf/q_z: %.5g" % mlr["q_z"], "kf/a_d: %.5g" % mlr["a_d"], "kf/b_d: %.5g" % mlr["b_d"],
              "kf/a_l: %.5g" % mlr["a_l"], "kf/b_l: %.5g" % mlr["b_l"]]
    else:
        if p:
            y += ["kf/a_d: %.4f" % p["a_d"], "kf/b_d: %.4f" % p["b_d"], "kf/a_l: %.4f" % p["a_l"], "kf/b_l: %.4f" % p["b_l"]]
        if "recommended" in summ.get("q", {}):
            y += ["kf/q_xy: %s" % fmt(summ["q"]["recommended"]["q_xy"]), "kf/q_z: %s" % fmt(summ["q"]["recommended"]["q_z"])]
    if "beta" in summ:
        y += ["rematch/BETA: %.5f" % summ["beta"]["beta"]]
    if summ.get("appearance", {}).get("written"):
        y += ["rematch/APPEARANCE_CALIB_FILE: <path to> %s" % summ["appearance"]["file"]]
    rep.append("```yaml\n" + "\n".join(y) + "\n```")
    rep.append("")
    rep.append("Not fitted here: the coarse stage's own gate; tau_v is a recommendation of part 7 when coarse_tracks was logged, never applied by the tool.  The sensor-noise "
               "numbers include the offsets and clock effects listed in part 2.")
    if mlr:
        with open(os.path.join(out, "params_proposed.yaml"), "w") as f:
            f.write("# Proposed v1.1 noise parameters from calib.py part 2M (maximum likelihood on the innovation sequence), run %s\n# Development data only; not applied.\n" % os.path.abspath(args.run_dir))
            f.write("kf:\n")
            for k in ("q_xy", "q_z", "a_d", "b_d", "a_l", "b_l"):
                f.write("  %s: %.5g\n" % (k, mlr[k]))
            if "beta" in summ:
                f.write("rematch:\n  BETA: %.5f\n" % summ["beta"]["beta"])
    with open(os.path.join(out, "report.md"), "w") as f:
        f.write("\n".join(rep) + "\n")
    with open(os.path.join(out, "calib_summary.json"), "w") as f:
        json.dump(summ, f, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o))
    print("wrote", os.path.join(out, "report.md"))


if __name__ == "__main__":
    main()
