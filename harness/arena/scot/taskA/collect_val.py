#!/usr/bin/env python3
"""Tables of a Task A validation queue: sampled values (scene yaml `sampled`) and per-run metrics. Run on omen (python3 with yaml):
  collect_val.py ~/SCOT/runs/taskA-val-20261107-*   (run dirs)"""
import glob, json, sys, yaml
rows = []
for r in sorted(sum([glob.glob(a) for a in sys.argv[1:]], [])):
    for d in glob.glob(r + "/data/*/scot_v2/run_*"):
        try:
            sc = yaml.safe_load(open(d + "/scene.yaml")); s = sc["sampled"]
            pm = json.load(open(d + "/planning_metrics.json")); ck = json.load(open(d + "/scene_check.json")); tm = json.load(open(d + "/tracking_metrics.json"))
        except Exception as e:
            print(r, "ERR", e); continue
        c = next(iter(ck["crossings"].values())); ev = tm.get("events") or [{}]
        occ = ck.get("static_occluders", {})
        print("%s | %s | speed %.2f ang %.1f off %.2f(err %+.3f) t_cross %.2f(err %+.3f) start (%.2f,%.2f,%.2f) skins %s | occ %s | VALID %s val_ok %s path %.2f goal_min %.2f t_goal %s clear ped %.2f static %.2f coll %d rematch %d planobs %d | events %s | occl %s | occ_ok %s maxdev %.4f" % (
            sc["scenario_id"], s["occlusion_target"][:8], s["ped_speed"], s["angle_deg"], s["lateral_offset"], c["offset_err_m"], s["t_cross"], c["time_err_s"],
            *s["robot_start"], s["skins"], [(o["model"], o["role"]) for o in s["occluders"]], pm["valid"], ck["validator_ok"], pm["path_length_m"], pm["min_goal_distance_m"],
            pm.get("t_goal_reached_s"), pm["min_clearance_ped_m"], pm["min_clearance_static_m"], pm["collision_events"], pm["rematch_msgs"], pm["planner_obstacle_msgs"],
            [(round(e.get("t", 0), 2), e.get("decision_relevant"), e.get("occluded_in_window"), round(e.get("robot_dist", 0), 2)) for e in ev],
            [(o["ped_id"], round(o["t0"], 2), round(o["t1"], 2), o["by"]) for o in tm["labels"]["occlusions"]], ck.get("static_occluders_ok"),
            max([v.get("max_dev_m", 9) for v in occ.values()] or [0])))
