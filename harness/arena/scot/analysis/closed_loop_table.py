#!/usr/bin/env python3
"""One-line-per-run table of closed-loop Arena runs (validity, goal, clearance, ghost movers, latency, MOT, MPC).

  closed_loop_table.py RUN_DIR [RUN_DIR ...]      RUN_DIR = .../scot_v2/run_N (planning_metrics.json, tracking_metrics.json,
                                                  scene.yaml, csv/, raw.bag) or a parent that contains exactly one such dir
Needs numpy, pyyaml and `rosbags` (reads /scot/tracks from raw.bag for the ghost movers).

Ghost mover = a published track with mover=true that is >= 0.8 m from every GT pedestrian at that stamp (a static box / wall /
clutter treated as a moving obstacle, or a pedestrian track that drifted away). Reported per run: number of track ids, total
seconds (sum of frame periods), max speed [m/s], min distance of such a track to the robot [m]. Latency columns are the
per-pedestrian chain from tracking_metrics.json (first visible frame -> detection / published track / confirmed track / mover
track / planner obstacle), mean over pedestrians.
"""
import collections
import glob
import json
import os
import sys

import numpy as np
import yaml


def find_run(p):
    if os.path.exists(os.path.join(p, "planning_metrics.json")):
        return p
    c = sorted(glob.glob(os.path.join(p, "data", "*", "scot_v2", "run_*")) + glob.glob(os.path.join(p, "data", "*", "*", "scot_v2", "run_*")))
    if len(c) != 1:
        sys.exit("expected exactly one run dir under %s, found %d" % (p, len(c)))
    return c[0]


def ghosts(D, ghost_dist=0.8):
    from rosbags.highlevel import AnyReader
    from pathlib import Path
    gt = np.genfromtxt(os.path.join(D, "csv/gt.csv"), delimiter=",", names=True)
    cam = np.genfromtxt(os.path.join(D, "csv/camera.csv"), delimiter=",", names=True)
    gtt = np.unique(gt["t"])
    rows = collections.defaultdict(list)
    stamps = []
    with AnyReader([Path(D) / "raw.bag"]) as rd:
        cons = [c for c in rd.connections if c.topic == "/scot/tracks"]
        for c, ts, raw in rd.messages(connections=cons):
            m = rd.deserialize(raw, c.msgtype)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            stamps.append(t)
            k = int(np.argmin(np.abs(gtt - t)))
            g = gt[np.abs(gt["t"] - gtt[k]) < 1e-6]
            for tr in m.tracks:
                if not tr.mover or not len(tr.modes):
                    continue
                x = tr.modes[0].x
                d = float(np.min(np.hypot(g["x"] - x[0], g["y"] - x[1]))) if len(g) else 99.0
                if d >= ghost_dist:
                    j = int(np.argmin(np.abs(cam["t"] - t)))
                    rows[int(tr.id)].append((t, float(np.hypot(x[2], x[3])), float(np.hypot(cam["x"][j] - x[0], cam["y"][j] - x[1]))))
    dt = float(np.median(np.diff(sorted(stamps)))) if len(stamps) > 1 else 0.067
    n = len(rows)
    secs = sum(len(v) for v in rows.values()) * dt
    vmax = max([max(r[1] for r in v) for v in rows.values()] or [0.0])
    dmin = min([min(r[2] for r in v) for v in rows.values()] or [float("nan")])
    return n, secs, vmax, dmin


def f(x, fmt="%.2f"):
    return "-" if x is None or (isinstance(x, float) and np.isnan(x)) else fmt % x


def main(argv):
    hdr = ("| run | valid | goal (t_goal s) | min clear ped / static m | coll ped/static | ghost movers n / s / vmax / min dist robot | "
           "ped latency det/track/conf/mover/planner s | MOT all MOTA/IDF1/idsw | MOT confirmed MOTA/IDF1/idsw | MPC succ | max v |")
    print(hdr)
    print("|" + "---|" * (hdr.count("|") - 1))
    for p in argv:
        D = find_run(p)
        pm = json.load(open(os.path.join(D, "planning_metrics.json")))
        tm = json.load(open(os.path.join(D, "tracking_metrics.json")))
        try:
            gn, gs, gv, gd = ghosts(D)
            gtxt = "%d / %.1f / %s / %s" % (gn, gs, f(gv), f(gd))
        except Exception as e:  # missing bag / rosbags
            gtxt = "n/a (%s)" % type(e).__name__
        lc = tm.get("latency_chain") or {}
        keys = ["detection", "track_published", "track_confirmed_published", "track_mover_published", "planner_obstacle"]
        lat = " / ".join(f(np.nanmean([np.nan if v.get("lat_%s_s" % k) is None else v["lat_%s_s" % k] for v in lc.values()]) if lc else None, "%.2f")
                         for k in keys)
        def mot(key):
            m = tm.get(key) or {}
            return "%s/%s/%s" % (f(m.get("mota")), f(m.get("idf1")), m.get("idsw", "-"))
        name = os.path.basename(os.path.dirname(os.path.dirname(D))) + "/" + os.path.basename(D)
        run_id = [x for x in D.split(os.sep) if "arena-scot-" in x or "reproc-" in x]
        name = (run_id[0] if run_id else name).replace("arena-scot-", "")
        print("| %s | %s | %s (%s) | %s / %s | %s/%s | %s | %s | %s | %s | %s | %s |" % (
            name, "VALID" if pm.get("valid") else "INVALID " + ",".join(pm.get("invalid_reasons", [])),
            "yes" if pm.get("goal_success") else "no", f(pm.get("t_goal_reached_s"), "%.1f"),
            f(pm.get("min_clearance_ped_m")), f(pm.get("min_clearance_static_m")),
            pm.get("collision_events_ped"), pm.get("collision_events_static"), gtxt, lat, mot("mot_all_published"),
            mot("mot_confirmed_only"), f(pm.get("mpc_success_frac")), f(pm.get("max_speed_mps"))))


if __name__ == "__main__":
    main(sys.argv[1:])
