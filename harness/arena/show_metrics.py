import json, sys, glob
for D in sys.argv[1:]:
    print("=====", D.split("/")[-4], D.split("/")[-3])
    d = json.load(open(D + "/planning_metrics.json"))
    for k in ["valid","invalid_reasons","path_length_m","start_xy","end_xy","final_goal_distance_m","goal_success","time_to_goal_s","mean_speed_mps","min_clearance_ped_m","min_center_distance_ped_m","collision_events","min_clearance_static_m","scot_tracks_msgs","scot_tracks_nonempty_msgs","scot_tracks_rate_hz","umap_boxes_rate_hz","umap_boxes_nonempty_msgs","planner_obstacle_msgs","planner_obstacle_nonempty_msgs","mpc_success_frac","mpc_solve_time_mean_ms","safety_gate_closed_msgs"]: print(" ", k, d.get(k))
    t = json.load(open(D + "/tracking_metrics.json"))
    if "error" in t: print(t["error"][-600:])
    m = t.get("mot_visible_gt", {}); print("  MOT", {k: m.get(k) for k in ["mota","idf1","idsw","fp","fn","n_gt","n_match","motp_m"]})
    print("  gt->track", t.get("gt_to_track_frame_counts"), "visible samples", t.get("n_visible_gt_samples"))
    for e in t["labels"]["events"]: print("  event", {k: (round(v,2) if isinstance(v,float) else v) for k, v in e.items() if k in ("t","lateral_offset","t_separate","robot_dist","robot_speed","min_ttr","decision_relevant","both_in_fov","occluded_in_window")})
    print("  in_fov", [(i["ped_id"], round(i["t0"],1), round(i["t1"],1)) for i in t["labels"]["in_fov"]], "occl", [(i["ped_id"], round(i["t0"],1), round(i["t1"],1), i["by"]) for i in t["labels"]["occlusions"]])
    p = t.get("predictive_visible_gt", {})
    for tau, v in p.items():
        if v.get("n"): print("  pred tau", tau, "n", v["n"], "nees %.2f cov %.2f" % (v["mean_nees"], v["coverage"]))
    s = json.load(open(D + "/scene_check.json")); print("  scene_check", s["validator_ok"], s["crossings"], s["gazebo_actor_vs_gt"])
