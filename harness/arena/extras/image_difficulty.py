"""DanceTrack-style association-difficulty measures (A2, A3, A4) + their rank composite, computed offline in the ROBOT CAMERA IMAGE from the small
files of an Arena run dir (GT pedestrian positions, camera pose per depth frame, intrinsics, skins, static map, clutter).  ROS-free, numpy / pandas only.

Definitions (plan_dancetrack_metrics.md; DanceTrack = Sun et al., "DanceTrack: Multi-Object Tracking in Uniform Appearance and Diverse Motion",
CVPR 2022, Eq. 2-3; MOTCOM = Zhang et al., composite of three bounded sub-metrics):
  A2  adjacent-frame IoU of an object's image box (Eq. 2).  Lower = harder.  Deviation: the paper's normaliser N(T-1) assumes every object in every
      frame; here the mean runs over the transitions that exist (object in view at t and t+1).
  A3  relative-position-switch frequency (Eq. 3): S = n_switch / (N (N-1) (T-1)), n_switch = number of (unordered pair, frame transition) in which the box
      centres swap left-right OR top-down order and the two boxes overlap (IoU > 0 at t or t+1; our reading of "only objects with overlap").  N = objects
      ever in view, T = frames of the window.  Other normalisations (per overlap transition, per minute) are diagnostics only.
  A4  occlusion (MOT visibility convention): fraction of in-view object-frames with visibility < 0.5, and the duration of maximal occlusion runs.
      Visibility = visible fraction of the object's (in-image) box area, measured by casting 32 column rays in the floor plane and taking the HEIGHT of
      every occluder into account (low clutter covers the lower body, a shorter agent only its height).  This differs from the oracle front end's binary
      per-ray rule, which ignores low/mid clutter.
  Presence ("in view"): the oracle's geometric rule without occlusion (part of the disc inside the horizontal FOV and >= 1 of 7 sample rays returning inside
      [min_depth, max_depth]) and a non-empty in-image box.  Occluded objects stay in view with their amodal box (MOT17 convention).
  Composite: mean of within-set percentile ranks (rank / n, ties averaged) of (1 - A2), A3, A4_frac.  Computed per evaluation set, never pooled.
The camera is assumed level (|pitch| <= 0.02 rad, else ValueError): column rays use the floor-plane bearing.
"""
import json
import math
import os
import sys
from collections import namedtuple

import numpy as np
import pandas as pd
import yaml

Intrinsics = namedtuple("Intrinsics", "fx fy cx cy W H")
CamPose = namedtuple("CamPose", "x y z yaw pitch")

K_COLUMNS = 32
N_RIM = 64
VIS_THRESH = 0.5
RAY_STEP = 0.025        # same as gt_frontend.RAY_STEP
RAY_END_GAP = 0.05      # same as gt_frontend.RAY_END_GAP
N_RAYS = 7              # same as gt_frontend.N_RAYS
NEAR_Z = 0.05
MAX_PITCH = 0.02
DEFINITION = ("A2: mean adjacent-frame IoU of in-image boxes over existing transitions (DanceTrack Eq. 2). A3: n_switch / (N (N-1) (T-1)) (DanceTrack Eq. 3), "
              "switch = left-right or top-down order of box centres swaps between adjacent frames, pair counted only if the boxes overlap (IoU>0) at t or t+1. "
              "A4: share of in-view object-frames with visibility < 0.5 (visible fraction of the box area by 32 floor-plane column rays; occluders: other agents "
              "with their heights, ALL clutter polygons with their heights, static map as infinite height) and occlusion-run durations. Unlike the oracle front end "
              "(binary per-ray, low/mid clutter ignored), low clutter covers the lower body and a shorter agent covers only its height. In view = oracle disc/FOV/depth "
              "rule, occlusion ignored (MOT17 convention).")


# ------------------------------------------------------------------------------------------------------------------------------ geometry
def optical_axes(yaw, pitch):
    """(forward, right, down) unit vectors of the optical frame in the world (same construction as arena_task_metrics.optical_quats)."""
    f = np.array([math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), math.sin(pitch)])
    r = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    return f, r, np.cross(f, r)


def project_cylinder(cxy, r, h, floor, pose, K, n_rim=N_RIM):
    """Amodal image box (u0, v0, u1, v1) of a vertical cylinder (radius r, height h, standing on `floor` at cxy), from the rim samples of the bottom and top circles.
    None if any sample has axial depth <= NEAR_Z (behind or straddling the image plane)."""
    f, rt, dn = optical_axes(pose.yaw, pose.pitch)
    a = np.linspace(0.0, 2 * np.pi, n_rim, endpoint=False)
    px = np.concatenate([cxy[0] + r * np.cos(a)] * 2)
    py = np.concatenate([cxy[1] + r * np.sin(a)] * 2)
    pz = np.concatenate([np.full(n_rim, floor), np.full(n_rim, floor + h)])
    d = np.stack([px - pose.x, py - pose.y, pz - pose.z], 1)
    Z = d @ f
    if np.any(Z <= NEAR_Z):
        return None
    u = K.cx + K.fx * (d @ rt) / Z
    v = K.cy + K.fy * (d @ dn) / Z
    return float(u.min()), float(v.min()), float(u.max()), float(v.max())


def box_area(b):
    return max(b[2] - b[0], 0.0) * max(b[3] - b[1], 0.0)


def clip_box(b, K):
    """Intersection with the image [0, W] x [0, H]; None if empty."""
    if b is None:
        return None
    c = (max(b[0], 0.0), max(b[1], 0.0), min(b[2], float(K.W)), min(b[3], float(K.H)))
    return c if box_area(c) > 0 else None


def iou(a, b):
    iw, ih = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    if iw <= 0 or ih <= 0:
        return 0.0
    inter = iw * ih
    return inter / (box_area(a) + box_area(b) - inter)


def in_view_disc(pose, centre, radius, K, min_depth=0.3, max_depth=7.0, n_rays=N_RAYS):
    """Port of gt_frontend.sample_rays' reason test: None (in view), 'fov' or 'depth'."""
    cam = np.array([pose.x, pose.y])
    fwd = np.array([math.cos(pose.yaw), math.sin(pose.yaw)])
    right = np.array([math.sin(pose.yaw), -math.cos(pose.yaw)])
    dv = np.asarray(centre, float) - cam
    d = float(np.hypot(*dv))
    if d <= radius:
        return "depth"
    a = math.atan2(float(dv @ right), float(dv @ fwd))
    beta = math.asin(min(1.0, radius / d))
    hf = math.atan2(0.5 * float(K.W), float(K.fx))
    lo, hi = max(a - beta, -hf), min(a + beta, hf)
    if lo > hi + 1e-12:
        return "fov"
    b = np.array([0.5 * (lo + hi)]) if n_rays <= 1 else lo + (hi - lo) * np.arange(n_rays) / (n_rays - 1)
    u = fwd[None, :] * np.cos(b)[:, None] + right[None, :] * np.sin(b)[:, None]
    proj = u @ dv
    perp2 = d * d - proj * proj
    ok = (perp2 <= radius * radius + 1e-9) & (proj > 0.0)
    s = proj - np.sqrt(np.maximum(radius * radius - perp2, 0.0))
    ok &= (s * np.cos(b) >= min_depth) & (s * np.cos(b) <= max_depth)
    return None if ok.any() else "depth"


def _disc_entry(C, w, P, r):
    """Axial depth Z (ray = C + Z w, w = fwd + a right so Z is the axial depth) of the first hit of each column ray with a disc; inf where it misses or is behind."""
    p = np.asarray(P, float) - C
    ww = (w * w).sum(1)
    b = w @ p
    disc = b * b - ww * (p @ p - r * r)
    ok = disc >= 0
    Z = (b - np.sqrt(np.where(ok, disc, 0.0))) / ww
    return np.where(ok & (Z > 1e-3), Z, np.inf)


def _polygon_entries(C, w, polys):
    """(K, P) axial depth of the first edge crossing of each column ray with each polygon (inf = no hit)."""
    pts, starts, cnt = [], [], 0
    for poly in polys:
        poly = np.asarray(poly, float)
        starts.append(cnt)
        pts.append(np.stack([poly, np.roll(poly, -1, axis=0)], 1))
        cnt += len(poly)
    E = np.concatenate(pts, 0)                      # (E, 2 endpoints, 2)
    p, d = E[:, 0, :] - C, E[:, 1, :] - E[:, 0, :]
    wx, wy = w[:, 0:1], w[:, 1:2]
    denom = wx * d[None, :, 1] - wy * d[None, :, 0]
    with np.errstate(divide="ignore", invalid="ignore"):
        Z = (p[None, :, 0] * d[None, :, 1] - p[None, :, 1] * d[None, :, 0]) / denom
        e = (p[None, :, 0] * wy - p[None, :, 1] * wx) / denom
    ok = (np.abs(denom) > 1e-12) & (e >= 0) & (e <= 1) & (Z > 1e-3)
    return np.minimum.reduceat(np.where(ok, Z, np.inf), starts, axis=1)


def column_visibility(box_img, target, others, clutter, static_occ, pose, K, floor=0.0, n_columns=K_COLUMNS, gap=RAY_END_GAP, step=RAY_STEP):
    """Visible fraction of the in-image part of one object's box by occlusion, plus info.  box_img = clipped box (u0, v0, u1, v1); target = (centre xy, r, h);
    others = [(centre xy, r, h)]; clutter = [(polygon (n, 2), h)] (h may be inf); static_occ = object with lookup(xs, ys) -> bool (infinite height) or None.
    n_columns floor-plane rays through the centres of equal image-column bins; each occluder hit before the target covers the target column from its foot up to
    the occluder's top row.  Returns (vis, info), vis = NaN if no column hits the target."""
    cxy, r, h = target
    u0, _, u1, _ = box_img
    edges = np.linspace(u0, u1, n_columns + 1)
    u = 0.5 * (edges[:-1] + edges[1:])
    fxy = np.array([math.cos(pose.yaw), math.sin(pose.yaw)])
    rxy = np.array([math.sin(pose.yaw), -math.cos(pose.yaw)])
    w = fxy[None, :] + ((u - K.cx) / K.fx)[:, None] * rxy[None, :]
    wn = np.sqrt((w * w).sum(1))
    C = np.array([pose.x, pose.y])
    zc = pose.z
    Zt = _disc_entry(C, w, cxy, r)
    hit = np.isfinite(Zt)
    info = {"n_cols": int(hit.sum()), "blocked": {"agent": 0, "clutter": 0, "map": 0}}
    if not hit.any():
        return float("nan"), info
    Zt_s = np.where(hit, Zt, 1.0)
    st = Zt_s * wn
    v_top = np.clip(K.cy - K.fy * (h + floor - zc) / Zt_s, 0, K.H)
    v_bot = np.clip(K.cy + K.fy * (zc - floor) / Zt_s, 0, K.H)
    L = np.where(hit, np.maximum(v_bot - v_top, 0.0), 0.0)
    top_cov = np.full(len(u), np.inf)

    def _apply(Zo, ho, kind):
        nonlocal top_cov
        m = np.isfinite(Zo) & (Zo * wn < st - gap) & hit
        with np.errstate(divide="ignore", invalid="ignore"):
            top = K.cy - K.fy * (ho + floor - zc) / np.where(m, Zo, 1.0)
        top = np.where(m, top, np.inf)
        info["blocked"][kind] += int(m.sum())
        top_cov = np.minimum(top_cov, top)

    for c, ro, ho in others:
        _apply(_disc_entry(C, w, c, ro), ho, "agent")
    if clutter:
        Zp = _polygon_entries(C, w, [p for p, _ in clutter])
        for j, (_, ho) in enumerate(clutter):
            _apply(Zp[:, j], ho, "clutter")
    if static_occ is not None:
        n = np.floor((st - gap) / step).astype(int)
        nmax = int(n[hit].max()) if hit.any() else 0
        if nmax >= 1:
            s = step * np.arange(1, nmax + 1)
            ux, uy = w[:, 0] / wn, w[:, 1] / wn
            occ = static_occ.lookup(C[0] + ux[:, None] * s[None, :], C[1] + uy[:, None] * s[None, :])
            occ &= (np.arange(1, nmax + 1)[None, :] <= n[:, None])
            blk = occ.any(1) & hit
            info["blocked"]["map"] += int(blk.sum())
            top_cov = np.where(blk, -np.inf, top_cov)
    covered = np.clip(v_bot - np.maximum(v_top, top_cov), 0.0, L)
    if L.sum() <= 0:
        return float("nan"), info
    return float((L - covered).sum() / L.sum()), info


# ------------------------------------------------------------------------------------------------------------------------------ metrics
# frames: list (one per camera frame in the window) of {id: (box_img, in_view, vis)}; an id missing from the dict or with in_view False is not in view.
def _present(fr):
    return {i: v for i, v in fr.items() if v[1] and v[0] is not None}


def adjacent_iou(frames):
    """A2 = mean over {(i, t): i in view at t and t+1} of IoU(B_i^t, B_i^{t+1}).  Returns dict(value, n_transitions, per_object {id: [mean, n]})."""
    per = {}
    for t in range(len(frames) - 1):
        a, b = _present(frames[t]), _present(frames[t + 1])
        for i in a.keys() & b.keys():
            per.setdefault(i, []).append(iou(a[i][0], b[i][0]))
    allv = [x for v in per.values() for x in v]
    return {"value": float(np.mean(allv)) if allv else float("nan"), "n_transitions": len(allv),
            "per_object": {str(i): [float(np.mean(v)), len(v)] for i, v in sorted(per.items())}}


def _centre(b):
    return 0.5 * (b[0] + b[2]), 0.5 * (b[1] + b[3])


def relative_position_switch(frames, window_s=None):
    """A3 (DanceTrack Eq. 3).  Returns dict(value = paper, paper, per_overlap, per_min, n_switch, n_switch_lr, n_switch_ud, n_overlap_transitions, N, T)."""
    T = len(frames)
    N = len(set().union(*[set(_present(f)) for f in frames])) if frames else 0
    n_sw = n_lr = n_ud = n_ov = 0
    for t in range(T - 1):
        a, b = _present(frames[t]), _present(frames[t + 1])
        ids = sorted(a.keys() & b.keys())
        for x in range(len(ids)):
            for y in range(x + 1, len(ids)):
                i, j = ids[x], ids[y]
                if not (iou(a[i][0], a[j][0]) > 0 or iou(b[i][0], b[j][0]) > 0):
                    continue
                n_ov += 1
                (ax, ay), (aj_x, aj_y) = _centre(a[i][0]), _centre(a[j][0])
                (bx, by), (bj_x, bj_y) = _centre(b[i][0]), _centre(b[j][0])
                lr = (ax - aj_x) * (bx - bj_x) < 0
                ud = (ay - aj_y) * (by - bj_y) < 0
                n_lr += lr
                n_ud += ud
                n_sw += lr or ud
    paper = n_sw / (N * (N - 1) * (T - 1)) if N >= 2 and T >= 2 else 0.0
    return {"value": float(paper), "paper": float(paper), "per_overlap": float(n_sw / n_ov) if n_ov else float("nan"),
            "per_min": float(n_sw / (window_s / 60.0)) if window_s else float("nan"), "n_switch": int(n_sw), "n_switch_lr": int(n_lr),
            "n_switch_ud": int(n_ud), "n_overlap_transitions": int(n_ov), "N": int(N), "T": int(T), "n_objects_lt_2": bool(N < 2)}


def occlusion_stats(frames, stamps, thresh=VIS_THRESH, frame_dt=None):
    """A4: frac of in-view object-frames with vis < thresh and the maximal occlusion runs (duration = stamp after the run's last frame - first stamp; a run
    reaching the last frame: t_last - t_first + frame_dt, censored; a run ended because the object left view: ended_by_exit)."""
    stamps = np.asarray(stamps, float)
    dt = float(np.median(np.diff(stamps))) if frame_dt is None and len(stamps) > 1 else (frame_dt or 0.0)
    n_in = n_occ = 0
    runs = []   # (duration, censored, exit)
    ids = set().union(*[set(_present(f)) for f in frames]) if frames else set()
    T = len(frames)
    for i in sorted(ids):
        t = 0
        while t < T:
            p = _present(frames[t]).get(i)
            if p is None:
                t += 1
                continue
            n_in += 1
            if not (p[2] is not None and p[2] < thresh):
                t += 1
                continue
            n_occ += 1
            s = t
            while t + 1 < T and (_present(frames[t + 1]).get(i) is not None) and _present(frames[t + 1])[i][2] is not None and _present(frames[t + 1])[i][2] < thresh:
                t += 1
                n_in += 1
                n_occ += 1
            if t == T - 1:
                runs.append((float(stamps[t] - stamps[s] + dt), True, False))
            else:
                nxt = _present(frames[t + 1]).get(i)
                runs.append((float(stamps[t + 1] - stamps[s]), False, nxt is None))
            t += 1
    d = [r[0] for r in runs]
    return {"frac_lt_0p5": float(n_occ / n_in) if n_in else float("nan"), "mean_duration_s": float(np.mean(d)) if d else float("nan"),
            "max_duration_s": float(np.max(d)) if d else float("nan"), "n_runs": len(runs), "n_censored": int(sum(r[1] for r in runs)),
            "n_ended_by_exit": int(sum(r[2] for r in runs)), "durations_s": d, "n_in_view_object_frames": int(n_in)}


def rank_composite(table):
    """C = mean(pct-rank(1 - A2), pct-rank(A3), pct-rank(A4_frac)), pct-rank = average rank / n over the rows of `table` (one evaluation set); larger = harder."""
    cols = [1.0 - pd.Series(table["A2"], dtype=float), pd.Series(table["A3"], dtype=float), pd.Series(table["A4_frac"], dtype=float)]
    return pd.concat([c.rank(method="average", pct=True) for c in cols], axis=1).mean(axis=1, skipna=False)


# ------------------------------------------------------------------------------------------------------------------------------ run dir
def _load_known_static(map_dir):
    try:
        import known_static as ks
    except ImportError:
        here = os.path.dirname(os.path.abspath(__file__))
        for d in (os.path.normpath(os.path.join(here, *[".."] * 4, "harness", "arena", "scot")), "/scripts"):
            if os.path.exists(os.path.join(d, "known_static.py")):
                sys.path.insert(0, d)
                break
        import known_static as ks
    return ks.KnownStatic(map_dir, None)


def _agent_radii_heights(scene, skins):
    """{id: (radius, height, kind)}.  Persons: skins.csv radius_m / height_m (scene radius fallback).  Non-persons: enclosing circle of the footprint, height size[2]
    (raises if absent: no invented height)."""
    out = {}
    for p in (scene or {}).get("pedestrians", []) or []:
        i = int(p["id"])
        kind = str(p.get("kind", "person") or "person")
        size = p.get("size")
        if kind != "person":
            if size is None or len(size) < 3:
                raise ValueError("non-person agent %d (%s) has no size[2] in scene.yaml: cannot give it an occluder height" % (i, kind))
            out[i] = (0.5 * math.hypot(float(size[0]), float(size[1])), float(size[2]), kind)
        else:
            out[i] = (float(p.get("radius", 0.25)), None, kind)
    if skins is not None:
        for _, row in skins.iterrows():
            i = int(row["ped_id"])
            kind = str(row.get("kind", "person"))
            if kind == "person":
                r0 = out.get(i, (0.25, None, kind))[0]
                r = float(row["radius_m"]) if "radius_m" in row and pd.notna(row["radius_m"]) else r0
                out[i] = (r, float(row["height_m"]), kind)
    for i, (r, h, k) in out.items():
        if h is None:
            raise ValueError("person %d has no height_m in skins.csv" % i)
    return out


def _clutter(R, scene):
    """[(polygon, h)] from clutter.csv (h blank -> inf) or, for runs without it, scene.yaml arena.clutter + occluders."""
    path = os.path.join(R, "clutter.csv")
    out = []
    if os.path.exists(path):
        for row in pd.read_csv(path).to_dict("records"):
            pts = [tuple(float(v) for v in q.split()) for q in str(row["polygon_xy"]).split(";") if q.strip()]
            if len(pts) < 3:
                continue
            h = row.get("h_m")
            out.append((np.array(pts), float(h) if h is not None and pd.notna(h) else math.inf))
        return out, "clutter.csv"
    from scot_bench.static_layout import entry_polygon
    arena = (scene or {}).get("arena") or {}
    off = arena.get("offset", [0.0, 0.0])
    for e in arena.get("clutter", []) or []:
        out.append((np.asarray(entry_polygon(e, off), float), float(e["h"]) if e.get("h") is not None else math.inf))
    for o in (scene or {}).get("occluders", []) or []:
        out.append((np.asarray(o["polygon"], float) + np.asarray(off, float), math.inf))
    return out, "scene.yaml"


def episode_metrics(run_dir, map_dir=None, t_go=None, scene_path=None):
    """All three measures for one run dir.  Returns (dict of plan section 5, per-object-per-frame DataFrame).  Raises ValueError for a camera with |pitch| > MAX_PITCH."""
    R = run_dir
    csvd = os.path.join(R, "csv")
    meta = json.load(open(os.path.join(csvd, "meta.json")))
    K = Intrinsics(float(meta["fx"]), float(meta["fy"]), float(meta["cx"]), float(meta["cy"]), int(meta["width"]), int(meta["height"]))
    scene = yaml.safe_load(open(scene_path or os.path.join(R, "scene.yaml")))
    cam = scene.get("camera", {}) or {}
    dmin, dmax = float(cam.get("min_depth", 0.3)), float(cam.get("max_depth", 7.0))
    zf = os.path.join(R, "floor_z.txt")
    floor = float(open(zf).read().strip()) if os.path.exists(zf) else 0.0
    if t_go is None:
        t_go = float(json.load(open(os.path.join(R, "planning_metrics.json")))["t_go"])
    skins = pd.read_csv(os.path.join(R, "skins.csv")) if os.path.exists(os.path.join(R, "skins.csv")) else None
    agents = _agent_radii_heights(scene, skins)
    scored = sorted(i for i, a in agents.items() if a[2] == "person")
    clut, clut_src = _clutter(R, scene)
    mdir = map_dir or (os.path.join(R, "static_map") if os.path.exists(os.path.join(R, "static_map", "map.yaml")) else None)
    static = _load_known_static(mdir) if mdir else None
    gt = pd.read_csv(os.path.join(csvd, "gt.csv"))
    traj = {int(i): (g["t"].values, g["x"].values, g["y"].values) for i, g in gt.groupby("id")}
    for i in traj:
        if i not in agents:
            raise ValueError("gt id %d is not in scene.yaml / skins.csv" % i)
    camdf = pd.read_csv(os.path.join(csvd, "camera_optical.csv"))
    t_end = min(float(camdf["t"].max()), float(gt["t"].max()))
    camdf = camdf[(camdf["t"] >= t_go) & (camdf["t"] <= t_end)].reset_index(drop=True)
    if len(camdf) == 0:
        raise ValueError("no camera frame in [t_go, t_end]")
    if np.abs(camdf["pitch"].values).max() > MAX_PITCH:
        raise ValueError("camera |pitch| %.3f rad > %.2f: the column visibility assumes a level camera" % (np.abs(camdf["pitch"].values).max(), MAX_PITCH))
    stamps = camdf["t"].values
    dts = np.diff(stamps)
    dt_med = float(np.median(dts)) if len(dts) else float("nan")
    n_gaps = int((dts > 1.5 * dt_med).sum()) if len(dts) else 0

    frames, rows, n_dropped = [], [], 0
    for fi in range(len(camdf)):
        t = float(stamps[fi])
        pose = CamPose(*(float(camdf[c].iloc[fi]) for c in ("x", "y", "z", "yaw", "pitch")))
        state = {}
        for i, (tt, xx, yy) in traj.items():
            if tt[0] <= t <= tt[-1]:
                state[i] = (float(np.interp(t, tt, xx)), float(np.interp(t, tt, yy)))
        fr = {}
        for i in scored:
            if i not in state:
                continue
            r, h, _ = agents[i]
            row = {"t": t, "id": i, "in_view": 0}
            reason = in_view_disc(pose, state[i], r, K, dmin, dmax)
            box = None
            if reason is None:
                box = project_cylinder(state[i], r, h, floor, pose, K)
                if box is None:
                    n_dropped += 1
            if box is not None:
                row.update(u0=box[0], v0=box[1], u1=box[2], v1=box[3])
                bi = clip_box(box, K)
                if bi is not None:
                    others = [(state[j], agents[j][0], agents[j][1]) for j in state if j != i]
                    vis, inf = column_visibility(bi, (state[i], r, h), others, clut, static, pose, K, floor)
                    row.update(in_view=1, u0_img=bi[0], v0_img=bi[1], u1_img=bi[2], v1_img=bi[3], vis=vis, trunc=1.0 - box_area(bi) / box_area(box),
                               n_cols=inf["n_cols"], blk_agent=inf["blocked"]["agent"], blk_clutter=inf["blocked"]["clutter"], blk_map=inf["blocked"]["map"])
                    fr[i] = (bi, True, vis)
            rows.append(row)
        frames.append(fr)
    cols = ["t", "id", "in_view", "u0", "v0", "u1", "v1", "u0_img", "v0_img", "u1_img", "v1_img", "vis", "trunc",
            "n_cols", "blk_agent", "blk_clutter", "blk_map"]    # last four: debugging (columns of the box blocked by agent / clutter / map)
    boxes = pd.DataFrame(rows, columns=cols)
    win = float(stamps[-1] - stamps[0] + dt_med) if len(stamps) > 1 else 0.0
    a2 = adjacent_iou(frames)
    a3 = relative_position_switch(frames, win)
    a4 = occlusion_stats(frames, stamps, frame_dt=dt_med)
    iv = boxes[boxes["in_view"] == 1]
    out = {"version": 1,
           "params": {"K_columns": K_COLUMNS, "n_rim_samples": N_RIM, "vis_thresh": VIS_THRESH, "min_depth": dmin, "max_depth": dmax, "floor_z": floor,
                      "objects": "kind == person", "presence": "in view (FOV + depth range), occlusion ignored", "overlap": "IoU > 0 at t or t+1",
                      "clutter_source": clut_src, "n_clutter_polygons": len(clut), "static_map": mdir, "definition": DEFINITION},
           "window": {"t_go": float(t_go), "t_end": float(stamps[-1]), "T": int(len(frames)), "frame_dt_median": dt_med, "n_gaps": n_gaps,
                      "n_dropped_near": int(n_dropped)},
           "N": a3["N"], "n_in_view_object_frames": int(len(iv)),
           "A2": a2,
           "A3": {k: a3[k] for k in ("value", "paper", "per_overlap", "per_min", "n_switch", "n_switch_lr", "n_switch_ud", "n_overlap_transitions")},
           "A4": {k: a4[k] for k in ("frac_lt_0p5", "mean_duration_s", "max_duration_s", "n_runs", "n_censored", "n_ended_by_exit", "durations_s")},
           "trunc_mean": float(iv["trunc"].mean()) if len(iv) else float("nan")}
    if static is None:
        out["params"]["warning"] = "no static map: walls / racks do not occlude"
    return out, boxes
