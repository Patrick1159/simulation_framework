#!/usr/bin/env python3
"""Offline replay of the SCOT tracker on recorded detections + ghost-mover / mover-latency table.

  replay_report.py [--bin track_replay] [--models legacy,extent,full] [--out-dir DIR] RUN_DIR [RUN_DIR ...]

RUN_DIR = .../scot_v2/run_N (needs csv/detections.csv, csv/camera_optical.csv, csv/gt.csv; the image-box columns
u_min,u_max,img_w of detections.csv are needed for the truncation handling of --models full, see
scot_bench bag_to_csv.py). `track_replay` is built from code/DOA/src/umap/test/track_replay.cpp (g++ + Eigen only):
the real scot::TrackStore on the detections of the run, depth-image occlusion P_D and appearance not replayed.

Models: legacy = extent-free R, no truncation handling, Euclidean range limit (tracker of 2026-11-06);
        extent = R with the detection's width / thickness; full = extent + image-border truncation, axial-depth FOV
        (the deployed model).
Per run and model: ghost movers = tracks with mover=true while >= 0.8 m from every GT pedestrian (count of track
ids, total seconds, max speed; `object-derived` = the track was never within 0.8 m of a GT pedestrian at any frame, otherwise it is a
pedestrian track that kept coasting / drifted); per GT pedestrian the mover latency = first mover track within 0.8 m of it minus the
first detection within 0.6 m of it (and minus the first frame inside the FOV, axial depth 0.3-7 m, 43.5 deg).
Writes <out-dir>/<run>_<model>.csv (replay output) and a JSON summary; prints a markdown table.
"""
import argparse
import csv
import json
import math
import os
import subprocess
import sys

import numpy as np


def rd(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def load_gt(csv_dir):
    by = {}
    for r in rd(os.path.join(csv_dir, "gt.csv")):
        by.setdefault(int(r["id"]), []).append((float(r["t"]), float(r["x"]), float(r["y"])))
    return {k: np.array(sorted(v)) for k, v in by.items()}


def gt_at(g, t):
    return np.array([np.interp(t, g[:, 0], g[:, 1]), np.interp(t, g[:, 0], g[:, 2])])


def analyse(csv_dir, replay_csv, ghost_dist=0.8, det_tol=0.6, trk_tol=0.8, fov_half_deg=43.5, depth=(0.3, 7.0)):
    gt = load_gt(csv_dir)
    rows = rd(replay_csv)
    T = np.array([float(r["t"]) for r in rows])
    ID = np.array([int(r["track_id"]) for r in rows])
    MV = np.array([int(r["mover"]) for r in rows]) == 1
    XY = np.array([[float(r["x"]), float(r["y"])] for r in rows]).reshape(-1, 2)
    SP = np.array([math.hypot(float(r["vx"]), float(r["vy"])) for r in rows])
    ST = np.array([int(r["status"]) for r in rows])
    frames = sorted(set(float(r["t"]) for r in rd(os.path.join(csv_dir, "detections.csv"))))
    dt = float(np.median(np.diff(frames))) if len(frames) > 1 else 0.067
    # ghost movers
    d_min = np.full(len(rows), np.inf)
    for g in gt.values():
        ok = (T >= g[0, 0]) & (T <= g[-1, 0])
        gx = np.interp(T, g[:, 0], g[:, 1])
        gy = np.interp(T, g[:, 0], g[:, 2])
        d = np.hypot(XY[:, 0] - gx, XY[:, 1] - gy)
        d_min = np.minimum(d_min, np.where(ok, d, np.inf))
    gh = MV & (d_min >= ghost_dist)
    ghost_ids = sorted(set(ID[gh].tolist()))
    ghosts = []
    for i in ghost_ids:
        m = gh & (ID == i)
        # ped_derived: the track was within ghost_dist of a GT pedestrian at some frame (any status), i.e. a pedestrian
        # track that kept coasting / drifted away; otherwise it never touched a pedestrian (a static object or wall).
        ped_derived = bool(np.any((ID == i) & (d_min < ghost_dist)))
        ghosts.append({"track": i, "seconds": round(float(m.sum() * dt), 2), "t0": round(float(T[m][0]), 2),
                       "max_speed": round(float(SP[m].max()), 2), "mean_xy": XY[m].mean(axis=0).round(2).tolist(),
                       "ped_derived": ped_derived})
    # pedestrian latencies
    cam = rd(os.path.join(csv_dir, "camera_optical.csv"))
    ct = np.array([float(r["t"]) for r in cam])
    cp = np.array([[float(r["x"]), float(r["y"]), float(r["yaw"])] for r in cam])
    dets = {}
    for r in rd(os.path.join(csv_dir, "detections.csv")):
        if int(r["det_id"]) >= 0:
            dets.setdefault(float(r["t"]), []).append((float(r["x"]), float(r["y"])))
    lat = {}
    for pid, g in gt.items():
        t_fov = None
        for t in frames:
            c = cp[int(np.argmin(np.abs(ct - t)))]
            d = gt_at(g, t) - c[:2]
            z = d[0] * math.cos(c[2]) + d[1] * math.sin(c[2])
            lt = -d[0] * math.sin(c[2]) + d[1] * math.cos(c[2])
            if depth[0] <= z <= depth[1] and abs(math.atan2(lt, z)) <= math.radians(fov_half_deg) and g[0, 0] <= t <= g[-1, 0]:
                t_fov = t
                break
        t_det = next((t for t in frames if t in dets and g[0, 0] <= t <= g[-1, 0]
                      and min(math.hypot(x - gt_at(g, t)[0], y - gt_at(g, t)[1]) for x, y in dets[t]) < det_tol), None)
        t_mv = None
        for k in np.nonzero(MV)[0]:
            if g[0, 0] <= T[k] <= g[-1, 0] and np.hypot(*(XY[k] - gt_at(g, T[k]))) < trk_tol:
                t_mv = float(T[k])
                break
        lat[pid] = {"t_fov": t_fov, "t_det": t_det, "t_mover": t_mv,
                    "mover_minus_det": None if (t_det is None or t_mv is None) else round(t_mv - t_det, 3),
                    "mover_minus_fov": None if (t_fov is None or t_mv is None) else round(t_mv - t_fov, 3)}
    obj = [x for x in ghosts if not x["ped_derived"]]
    return {"n_ghost_tracks": len(ghosts), "ghost_seconds": round(sum(x["seconds"] for x in ghosts), 2),
            "ghost_max_speed": max([x["max_speed"] for x in ghosts] or [0.0]), "ghosts": ghosts,
            "n_object_ghost_tracks": len(obj), "object_ghost_seconds": round(sum(x["seconds"] for x in obj), 2),
            "object_ghost_max_speed": max([x["max_speed"] for x in obj] or [0.0]), "peds": lat,
            "frame_dt": round(dt, 4), "n_rows": len(rows)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--bin", default="track_replay")
    ap.add_argument("--models", default="legacy,extent,full")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--set", action="append", default=[], help="key=value passed to track_replay (repeatable)")
    a = ap.parse_args(argv)
    os.makedirs(a.out_dir, exist_ok=True)
    res = {}
    for run in a.runs:
        run = os.path.normpath(run)
        csv_dir = os.path.join(run, "csv")
        if not os.path.isdir(csv_dir):
            sys.exit("no csv dir in %s" % run)
        parts = run.split(os.sep)
        hit = next((p for p in parts if "arena-scot-" in p), None)   # run id, also inside "<scene>-arena-scot-<id>" (reproc dirs)
        name = hit.split("arena-scot-", 1)[1] if hit else (parts[-2] if parts[-1].startswith("run_") else parts[-1])
        for model in a.models.split(","):
            out = os.path.join(a.out_dir, "%s_%s.csv" % (name, model))
            cmd = [a.bin, csv_dir, out, "--model", model, "--fov", "euclid" if model == "legacy" else "axial"]
            for kv in a.set:
                cmd += ["--set", kv]
            p = subprocess.run(cmd, capture_output=True, text=True)
            if p.returncode != 0:
                sys.exit("replay failed: %s\n%s" % (" ".join(cmd), p.stderr))
            info = p.stderr.strip().splitlines()[-1]
            r = analyse(csv_dir, out)
            r["replay_info"] = info
            res.setdefault(name, {})[model] = r
    json.dump(res, open(os.path.join(a.out_dir, "replay_summary.json"), "w"), indent=1)
    models = a.models.split(",")
    print("| run | model | ghost tracks (all / object-derived) | ghost s (all / object) | object ghost max v [m/s] | ped mover latency from first det [s] (101 / 102) |")
    print("|---|---|---|---|---|---|")
    for name, per in res.items():
        for m in models:
            r = per[m]
            lat = " / ".join("%s" % r["peds"][p]["mover_minus_det"] for p in sorted(r["peds"]))
            print("| %s | %s | %d / %d | %.1f / %.1f | %.2f | %s |" % (name, m, r["n_ghost_tracks"], r["n_object_ghost_tracks"], r["ghost_seconds"],
                                                                 r["object_ghost_seconds"], r["object_ghost_max_speed"], lat))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
