#!/usr/bin/env python3
"""One row per run from a runs root (any layout <root>/<run-id>/data/<scene>/scot_v2/run_<k>/): validity, goal, time, collisions split,
static collisions, clearances, MPC success, planner/obstacle counts, detections / tracks BEFORE the GT motion onset (must be 0), GT velocity check,
scene validator, map check, survivability.   usage: collect_runs.py ROOT [--glob 'q-g1p1-*'] [--csv out.csv]"""
import csv, glob, json, os, sys

def load(p):
    try:
        return json.load(open(p))
    except Exception:
        return None

def rows(root, pat):
    out = []
    for rd in sorted(glob.glob(os.path.join(root, pat, "data", "*", "scot_v2", "run_*"))):
        run_id = rd.split(os.sep + "data" + os.sep)[0].split(os.sep)[-1]
        pm = load(os.path.join(rd, "planning_metrics.json")) or {}
        tm = load(os.path.join(rd, "tracking_metrics.json")) or {}
        sc = load(os.path.join(rd, "scene_check.json")) or {}
        mt = load(os.path.join(rd, "csv", "meta.json")) or {}
        mc = load(os.path.join(rd, "map_check.json")) or {}
        lc = (tm.get("latency_chain") or {})
        gv = mt.get("gt_velocity_check") or {}
        det_pre = sum(int(v.get("n_det_before_onset") or 0) for v in lc.values())
        trk_pre = sum(int(v.get("n_track_before_onset") or 0) for v in lc.values())
        lat = [v.get("lat_planner_obstacle_s") for v in lc.values() if v.get("lat_planner_obstacle_s") is not None]
        d = pm.get("difficulty") or {}
        out.append(dict(
            run=run_id, scene=pm.get("scene_id"), variant=(open(os.path.join(rd, "export_variant.txt")).read().strip() if os.path.exists(os.path.join(rd, "export_variant.txt")) else None),
            valid=pm.get("valid"), invalid=";".join(pm.get("invalid_reasons") or []), goal=pm.get("goal_success"), t_goal=pm.get("time_to_goal_s"),
            path=pm.get("path_length_m"), coll_ped=pm.get("collision_events_ped"), coll_ped_induced=pm.get("collisions_ped_induced"),
            coll_robot_moving=pm.get("collisions_robot_moving"), coll_static=pm.get("collision_events_static"),
            clr_ped=pm.get("min_clearance_ped_m"), clr_static=pm.get("min_clearance_static_m"), mpc_ok=pm.get("mpc_success_frac"),
            solve_ms=pm.get("mpc_solve_time_mean_ms"), plan_obs_msgs=pm.get("planner_obstacle_msgs"), plan_obs_nonempty=pm.get("planner_obstacle_nonempty_msgs"),
            rematch=pm.get("rematch_msgs"), n_ped=len(lc), det_before_onset=det_pre, trk_before_onset=trk_pre,
            lat_plan_med=(sorted(lat)[len(lat) // 2] if lat else None), n_lat=len(lat),
            gt_flagged=gv.get("n_flagged"), validator=sc.get("validator_ok"), static_occ_ok=sc.get("static_occluders_ok"),
            map_check_ok=(None if not mc else (mc.get("fatal") in (None, False, []) if "fatal" in mc else True)),
            S=d.get("S"), difficulty=d.get("difficulty_0_10"), render=(open(os.path.join(rd, "render.txt")).read().split()[0] if os.path.exists(os.path.join(rd, "render.txt")) else None),
            dir=rd))
    return out

if __name__ == "__main__":
    root = sys.argv[1]
    pat = sys.argv[sys.argv.index("--glob") + 1] if "--glob" in sys.argv else "*"
    rs = rows(root, pat)
    cols = [k for k in rs[0] if k != "dir"] if rs else []
    for r in rs:
        print(" ".join("%s=%s" % (c, ("%.3g" % r[c]) if isinstance(r[c], float) else r[c]) for c in cols))
    if "--csv" in sys.argv:
        with open(sys.argv[sys.argv.index("--csv") + 1], "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rs[0].keys())); w.writeheader(); [w.writerow(r) for r in rs]
