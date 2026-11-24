#!/usr/bin/env python3
"""Identity metrics of a tracker output against mocap GT, for the v1 vs v1.1 comparison.  Standalone (numpy, pandas, scipy).

Tracker CSV : columns stamp, track_id, x, y, z (tracker output frame, one row per published track per frame).
GT CSV      : columns t, gt_id, x, y, z (same frame; GT is interpolated linearly to every frame stamp, valid only between two samples <= --gt-max-gap apart).
Frames      : the distinct stamps of the tracker CSV, plus the stamps of --frames files (csv with a `stamp` column) so that frames in which the tracker published nothing still count
              their GT persons as misses.  Only frames inside the GT time span are scored.
Assignment  : per frame, Hungarian between the published tracks and the GT persons valid at that stamp, cost = horizontal distance, gate --radius (1.0 m); the assignment first maximises the
              number of gated matches, then minimises the summed distance (CLEAR-MOT).  --continuity additionally keeps the previous frame's (GT, track) pairs that are still within the gate
              (the original CLEAR-MOT rule) before assigning the rest; default is the pure per-frame Hungarian.
Reported     : n_ids (distinct tracker ids inside the scored frames), GT person-frames, FN, FP, IDSW (a GT person matched to a track id different from the one it was last matched to),
               MOTA = 1 - (FN + FP + IDSW) / GT, IDF1 (global one-to-one assignment of GT identities to track ids maximising the number of frames matched within the gate; IDF1 = 2 IDTP / (GT + hypotheses)),
               and per GT person: distinct track ids matched to it.
--frustum    : count a GT person only while it is inside the depth camera's view (optical frame: z in (0.2, max-depth], |x/z| < W/2fx; no vertical test because the GT point is the head marker); persons outside cannot be detected, so they are no misses.
               Requires the input frame to be the camera optical frame.  Occluded-but-in-view persons still count.
Adapter      : --format fine_tracks reads fine_tracks.csv.gz of the K6 logs (columns stamp, track_id, x, y, z, updated, ...).  Default uses ALL rows (the published track state, including
               predict-only coasting rows, which is what the downstream planner receives); --updated-only keeps rows with updated = 1 (tracks only at frames in which they were matched).
               The frame set then also includes the stamps of coarse_dets / fine_cands / fine_tracks in the same directory.
Usage        : python3 id_metrics.py --tracks fine_tracks.csv.gz --format fine_tracks --gt gt.csv --up-axis -y [--frustum] [--continuity] [--json out.json]
"""
import argparse
import json
import os
import re
import sys

import numpy as np
import pandas as pd
from scipy import optimize


def up_horizontal(spec):
    """Indices (a, b) of the two horizontal axes given the up axis (z, -y, ...)."""
    m = re.fullmatch(r"([+-]?)([xyz])", spec.strip().lower())
    if not m:
        sys.exit("--up-axis must look like z or -y")
    up = "xyz".index(m.group(2))
    return [i for i in range(3) if i != up]


def gt_at(gdf, stamps, max_gap):
    """dict gt_id -> (n,3) interpolated positions, NaN where invalid."""
    out = {}
    for gid, g in gdf.dropna(subset=["t", "x", "y", "z"]).groupby("gt_id"):
        g = g.sort_values("t").drop_duplicates("t")
        if len(g) < 2:
            continue
        t, p = g["t"].values.astype(float), g[["x", "y", "z"]].values.astype(float)
        i1 = np.clip(np.searchsorted(t, stamps, side="left"), 1, len(t) - 1)
        i0 = i1 - 1
        gap = t[i1] - t[i0]
        ok = (stamps >= t[0] - 1e-9) & (stamps <= t[-1] + 1e-9) & (gap <= max_gap)
        w = np.clip(np.where(gap > 0, (stamps - t[i0]) / np.where(gap > 0, gap, 1), 0.0), 0, 1)
        q = p[i0] + w[:, None] * (p[i1] - p[i0])
        q[~ok] = np.nan
        out[gid] = q
    return out


def match(D, radius):
    """Max-cardinality gated matching minimising the summed distance.  D: (n_hyp, n_gt) distances (inf = not allowed).  Returns list of (i, j)."""
    ok = D <= radius
    if not ok.any():
        return []
    C = np.where(ok, D - 1e6, 0.0)
    r, c = optimize.linear_sum_assignment(C)
    return [(i, j) for i, j in zip(r, c) if ok[i, j]]


def compute(trk, gdf, frames, args):
    ha, hb = up_horizontal(args.up_axis)
    gts = gt_at(gdf, frames, args.gt_max_gap)
    gids = sorted(gts)
    tl, th = gdf["t"].min(), gdf["t"].max()
    sel = (frames >= tl) & (frames <= th)
    frames_s = frames[sel]
    if args.frustum:
        tx = args.img_w / 2 / args.cam_fx  # horizontal FOV only: the GT point is the mocap head marker (about 1 m above the body centroid), so a vertical test would cut valid persons
    trk = trk.copy()
    trk["fk"] = np.round(trk["stamp"].values * 1e6).astype(np.int64)
    fk_all = np.round(frames * 1e6).astype(np.int64)
    by_frame = {k: g for k, g in trk.groupby("fk")}
    FN = FP = IDSW = n_gt = n_hyp = n_match = 0
    last = {}                 # gt id -> last matched track id
    prev_pairs = {}           # previous frame: gt id -> track id
    pair_frames = {}          # (gt, track) -> frames both present within gate
    gt_frames = {g: 0 for g in gids}
    hyp_frames = {}
    ids_seen = set()
    per_gt_ids = {g: set() for g in gids}
    for fi in np.where(sel)[0]:
        g_pos, g_id = [], []
        for gid in gids:
            p = gts[gid][fi]
            if not np.isfinite(p[0]):
                continue
            if args.frustum:
                z = p[2]
                if not (0.2 < z <= args.max_depth and abs(p[0] / z) < tx):
                    continue
            g_pos.append(p); g_id.append(gid)
        h = by_frame.get(fk_all[fi])
        h_id = h["track_id"].values if h is not None else np.array([], dtype=int)
        h_pos = h[["x", "y", "z"]].values if h is not None else np.zeros((0, 3))
        n_gt += len(g_id); n_hyp += len(h_id)
        for g in g_id:
            gt_frames[g] += 1
        for t in h_id:
            hyp_frames[t] = hyp_frames.get(t, 0) + 1
            ids_seen.add(t)
        if len(g_id) and len(h_id):
            gp = np.array(g_pos)
            D = np.hypot(h_pos[:, ha][:, None] - gp[:, ha][None, :], h_pos[:, hb][:, None] - gp[:, hb][None, :])
            # IDF1 co-occurrence: every (gt, track) pair within the gate in this frame
            for i, j in zip(*np.where(D <= args.radius)):
                key = (g_id[j], h_id[i]); pair_frames[key] = pair_frames.get(key, 0) + 1
            pairs = []
            fixed_h, fixed_g = set(), set()
            if args.continuity:
                hpos = {t: i for i, t in enumerate(h_id)}
                for j, g in enumerate(g_id):
                    t = prev_pairs.get(g)
                    if t is not None and t in hpos and D[hpos[t], j] <= args.radius:
                        pairs.append((hpos[t], j)); fixed_h.add(hpos[t]); fixed_g.add(j)
            rest_h = [i for i in range(len(h_id)) if i not in fixed_h]
            rest_g = [j for j in range(len(g_id)) if j not in fixed_g]
            if rest_h and rest_g:
                sub = D[np.ix_(rest_h, rest_g)]
                pairs += [(rest_h[i], rest_g[j]) for i, j in match(sub, args.radius)]
        else:
            pairs = []
        cur = {}
        for i, j in pairs:
            g, t = g_id[j], h_id[i]
            cur[g] = t
            per_gt_ids[g].add(t)
            if g in last and last[g] != t:
                IDSW += 1
            last[g] = t
        n_match += len(pairs)
        FN += len(g_id) - len(pairs)
        FP += len(h_id) - len(pairs)
        prev_pairs = cur
    # IDF1
    hids = sorted(hyp_frames)
    idtp = 0
    if pair_frames and hids:
        M = np.zeros((len(gids), len(hids)))
        gi = {g: k for k, g in enumerate(gids)}; hi = {t: k for k, t in enumerate(hids)}
        for (g, t), c in pair_frames.items():
            M[gi[g], hi[t]] = c
        r, c = optimize.linear_sum_assignment(-M)
        idtp = int(M[r, c].sum())
    res = dict(frames_scored=int(sel.sum()), t_span=[float(frames_s.min()) if len(frames_s) else None, float(frames_s.max()) if len(frames_s) else None],
               n_ids=len(ids_seen), n_gt_persons=len(gids), gt_person_frames=n_gt, hyp_rows=n_hyp, matches=n_match, FN=FN, FP=FP, IDSW=IDSW,
               MOTA=1 - (FN + FP + IDSW) / max(n_gt, 1), IDTP=idtp, IDF1=2 * idtp / max(n_gt + n_hyp, 1),
               ids_per_gt={int(g): len(v) for g, v in per_gt_ids.items()}, gt_frames_per_person={int(g): int(v) for g, v in gt_frames.items()})
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tracks", required=True, help="tracker csv / csv.gz (stamp, track_id, x, y, z)")
    ap.add_argument("--gt", required=True, help="GT csv (t, gt_id, x, y, z)")
    ap.add_argument("--format", choices=["csv", "fine_tracks"], default="csv")
    ap.add_argument("--updated-only", action="store_true", help="fine_tracks adapter: keep rows with updated = 1 only (default: all published rows)")
    ap.add_argument("--no-dir-frames", action="store_true", help="fine_tracks adapter: do not add the stamps of the other K6 logs in the same dir to the frame set")
    ap.add_argument("--frames", nargs="*", default=[], help="extra csv files with a `stamp` column whose stamps are scored as frames")
    ap.add_argument("--up-axis", default="z", help="axis of the input frame that points up (z, -y for the optical frame)")
    ap.add_argument("--radius", type=float, default=1.0)
    ap.add_argument("--gt-max-gap", type=float, default=0.2)
    ap.add_argument("--continuity", action="store_true")
    ap.add_argument("--frustum", action="store_true")
    ap.add_argument("--cam-fx", type=float, default=605.3289)
    ap.add_argument("--cam-fy", type=float, default=603.8844)
    ap.add_argument("--img-w", type=int, default=640)
    ap.add_argument("--img-h", type=int, default=480)
    ap.add_argument("--max-depth", type=float, default=4.5)
    ap.add_argument("--json", help="write the result dict here")
    argv = sys.argv[1:]
    for i, tok in enumerate(argv):
        if tok == "--up-axis" and i + 1 < len(argv) and re.fullmatch(r"-[xyz]", argv[i + 1]):
            argv[i:i + 2] = ["--up-axis=" + argv[i + 1]]
            break
    args = ap.parse_args(argv)
    if re.search(r"pure_transverse|multi_2(?![0-9])|(?<![A-Za-z0-9])occlusion\.bag", args.tracks + " " + args.gt):
        sys.exit("REFUSED: input names a test bag")
    trk = pd.read_csv(args.tracks)
    trk.columns = [c.strip() for c in trk.columns]
    extra = list(args.frames)
    if args.format == "fine_tracks":
        if args.updated_only:
            trk = trk[trk["updated"] == 1]
        if not args.no_dir_frames:
            d = os.path.dirname(os.path.abspath(args.tracks))
            for n in ("coarse_dets", "fine_cands", "fine_tracks"):
                for ext in (".csv.gz", ".csv"):
                    if os.path.exists(os.path.join(d, n + ext)):
                        extra.append(os.path.join(d, n + ext)); break
    for c in ("stamp", "track_id", "x", "y", "z"):
        if c not in trk.columns:
            sys.exit("tracker csv lacks column %s (has %s)" % (c, list(trk.columns)))
    gdf = pd.read_csv(args.gt)
    st = [np.unique(np.round(trk["stamp"].values * 1e6).astype(np.int64))]
    for f in extra:
        st.append(np.unique(np.round(pd.read_csv(f, usecols=["stamp"])["stamp"].values * 1e6).astype(np.int64)))
    frames = np.unique(np.concatenate(st)) / 1e6
    res = compute(trk, gdf, frames, args)
    res["settings"] = dict(radius=args.radius, continuity=args.continuity, frustum=args.frustum, rows_used=int(len(trk)), updated_only=args.updated_only, up_axis=args.up_axis)
    for k, v in res.items():
        print("%-18s %s" % (k, ("%.4f" % v) if isinstance(v, float) else v))
    if args.json:
        with open(args.json, "w") as f:
            json.dump(res, f, indent=1)


if __name__ == "__main__":
    main()
