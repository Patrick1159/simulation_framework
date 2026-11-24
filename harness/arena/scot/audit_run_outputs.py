#!/usr/bin/env python3
"""H7 audit: does a run dir hold every log Part D needs? Prints one line per item (OK / MISSING, file, columns, rows, rate) and exits 1 when something is missing.
  audit_run_outputs.py RUN_DIR [--frontend-kf]      (csv/*.csv may also be .csv.gz after CLEAN=batch)
Items: GT pedestrians (gt.csv + skins.csv radius), robot pose (robot.csv), camera (meta.json intrinsics, camera_extrinsic.json, camera_optical.csv), static map (static_map.json, static_map/,
clutter.csv), front-end tracks (tracker.csv), planner obstacle input (slots.csv, static grid), closed-loop metrics (planning_metrics.json keys), reference path, K6 logs (v11 only), videos."""
import csv
import glob
import gzip
import json
import os
import sys


def rd(p):
    for q in (p, p + ".gz"):
        if os.path.exists(q):
            return (gzip.open if q.endswith(".gz") else open)(q, "rt")
    return None


def table(run, rel, tcol="t"):
    f = rd(os.path.join(run, rel))
    if f is None:
        return None
    r = csv.reader(f)
    head = next(r, [])
    ts = []
    n = 0
    ti = head.index(tcol) if tcol in head else None
    for row in r:
        n += 1
        if ti is not None and row[ti] not in ("", "nan"):
            ts.append(float(row[ti]))
    ts_u = sorted(set(ts))
    rate = (len(ts_u) - 1) / (ts_u[-1] - ts_u[0]) if len(ts_u) > 1 and ts_u[-1] > ts_u[0] else None
    return head, n, rate


def main():
    run = sys.argv[1]
    miss = 0

    def line(item, ok, detail):
        nonlocal miss
        miss += 0 if ok else 1
        print("%-7s %-34s %s" % ("OK" if ok else "MISSING", item, detail))

    for item, rel in (("GT pedestrians (id,pose,velocity)", "csv/gt.csv"), ("robot pose + twist", "csv/robot.csv"), ("camera pose per detection frame", "csv/camera_optical.csv"),
                      ("front-end tracks with ids", "csv/tracker.csv"), ("planner obstacle input (slots)", "csv/slots.csv"), ("detections (2D/3D boxes)", "csv/detections.csv"),
                      ("planner command", "csv/cmd.csv"), ("static lethal cells (perceived grid)", "csv/static_lethal.csv")):
        t = table(run, rel)
        line(item, t is not None, "%s columns=%s rows=%d rate=%s Hz" % (rel, ",".join(t[0][:12]) + ("..." if len(t[0]) > 12 else ""), t[1], "%.1f" % t[2] if t[2] else "-") if t else rel)
    sk = table(run, "skins.csv", tcol="none")
    line("pedestrian table (kind, skin, radius)", sk is not None, "skins.csv columns=%s rows=%d" % (",".join(sk[0]), sk[1]) if sk else "skins.csv")
    for item, rel in (("camera intrinsics (+ image size)", "csv/meta.json"), ("camera extrinsic robot->camera", "camera_extrinsic.json"), ("static map description", "static_map.json"),
                      ("static map image + yaml", "static_map/map.yaml"), ("clutter list", "clutter.csv"), ("reference path (dense)", "ref_path_dense.csv"), ("reference path (published)", "ref_path_points.csv"),
                      ("reference path info", "ref_path_astar.json"), ("scene (pedestrian scripts)", "scene.yaml"), ("encounter", "encounter.json"), ("difficulty (survivability)", "difficulty.json")):
        p = os.path.join(run, rel)
        extra = ""
        if rel == "csv/meta.json" and os.path.exists(p):
            m = json.load(open(p))
            extra = " fx=%s fy=%s cx=%s cy=%s %sx%s" % (m.get("fx"), m.get("fy"), m.get("cx"), m.get("cy"), m.get("width"), m.get("height"))
        line(item, os.path.exists(p), rel + extra)
    pm = os.path.join(run, "planning_metrics.json")
    if os.path.exists(pm):
        d = json.load(open(pm))
        keys = ["valid", "goal_success", "time_to_goal_s", "path_length_m", "collision_events_ped", "collision_events_static", "min_clearance_ped_m", "min_clearance_static_m",
                "encounter_happened", "rtf", "ref_path"]
        line("closed-loop metrics", all(k in d for k in keys), "planning_metrics.json " + " ".join("%s=%s" % (k, d.get(k) if k != "rtf" else (d.get(k) or {}).get("rtf")) for k in keys))
    else:
        line("closed-loop metrics", False, "planning_metrics.json")
    tm = os.path.join(run, "tracking_metrics.json")
    line("tracking metrics (IDF1/IDSW/...)", os.path.exists(tm), "tracking_metrics.json keys=%s" % (list(json.load(open(tm)).keys())[:6] if os.path.exists(tm) else ""))
    if os.path.exists(os.path.join(run, "kf_log")) or open(os.path.join(run, "frontend.txt")).read().strip() == "v11":
        kf = sorted(glob.glob(os.path.join(run, "kf_log", "*.csv*")))
        line("K6 logs (v11)", len(kf) >= 7, "kf_log: %s" % " ".join(os.path.basename(x) for x in kf))
    if os.path.exists(os.path.join(run, "videos_dir.txt")):
        vt = os.path.join(run, "videos.txt")
        line("videos", os.path.exists(vt) and bool(open(vt).read().strip()), open(vt).read().strip().replace("\n", " | ") if os.path.exists(vt) else "videos.txt")
    return 1 if miss else 0


if __name__ == "__main__":
    sys.exit(main())
