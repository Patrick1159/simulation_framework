#!/usr/bin/env python3
"""Acceptance table for the v_ref validation runs (step 5, spec_vref.md): one line per run dir.
  python3 vref_table.py <run_dir> [<run_dir> ...]     (run_dir = .../data/<scene>/scot_v2/run_<seed>)"""
import json
import sys


def g(d, k, f="%s"):
    v = d.get(k)
    return "-" if v is None else (f % v)


for D in sys.argv[1:]:
    p = json.load(open(D + "/planning_metrics.json"))
    t = json.load(open(D + "/tracking_metrics.json"))
    s = json.load(open(D + "/scene_check.json"))
    ev = t.get("labels", {}).get("events", [])
    mot = t.get("mot_visible_gt", {})
    print("== %s run_%s" % (p["scene_id"], D.rstrip("/").split("_")[-1]))
    print("  valid=%s coll_ped=%s coll_static=%s %s  vref=%s(%s)  validator=%s" % (p["valid"], p.get("collision_events_ped"), p.get("collision_events_static"), p.get("invalid_reasons"), p.get("reference_velocity"), p.get("reference_velocity_source"), s.get("validator")))
    print("  speed: cruise(mean|v|>0.2)=%s fit=%s p90=%s max=%s mean_overall=%s  t_lag=%s" % (
        g(p, "cruise_speed_mps", "%.2f"), g(p, "fit_speed_mps", "%.2f"), g(p, "cruise_speed_p90_mps", "%.2f"), g(p, "max_speed_mps", "%.2f"), g(p, "mean_speed_mps", "%.2f"), g(p, "t_lag_s", "%.2f")))
    print("  goal_success=%s final_goal_dist=%.2f time_to_goal=%s path=%.1f end_xy=%s" % (p.get("goal_success"), p.get("final_goal_distance_m", -1), g(p, "time_to_goal_s", "%.1f"), p.get("path_length_m", -1), [round(x, 1) for x in p.get("end_xy", [])]))
    for e in ev:
        print("  event t=%.1f robot_dist=%.2f robot_speed=%.2f min_ttr=%.2f decision_relevant=%s both_in_fov=%s occluded=%s" % (
            e["t"], e["robot_dist"], e["robot_speed"], e["min_ttr"], e["decision_relevant"], e.get("both_in_fov"), e.get("occluded_in_window")))
    print("  tracking: gt->track frames=%s visible_samples=%s idsw=%s fp=%s fn=%s in_fov=%s" % (
        t.get("gt_to_track_frame_counts"), t.get("n_visible_gt_samples"), mot.get("idsw"), mot.get("fp"), mot.get("fn"),
        [(i["ped_id"], round(i["t0"], 1), round(i["t1"], 1)) for i in t.get("labels", {}).get("in_fov", [])]))
    print("  clearance: min_ped=%s min_center=%s collisions=%s static_min=%s | tracks_nonempty=%s/%s planner_obs_nonempty=%s/%s rematch=%s" % (
        g(p, "min_clearance_ped_m", "%.2f"), g(p, "min_center_distance_ped_m", "%.2f"), p.get("collision_events"), g(p, "min_clearance_static_m", "%.2f"),
        p.get("scot_tracks_nonempty_msgs"), p.get("scot_tracks_msgs"), p.get("planner_obstacle_nonempty_msgs"), p.get("planner_obstacle_msgs"), p.get("rematch_msgs")))
    print("  mpc: solve mean=%s max=%s ms success_frac=%s safety_gate_closed=%s" % (g(p, "mpc_solve_time_mean_ms", "%.1f"), g(p, "mpc_solve_time_max_ms", "%.1f"), g(p, "mpc_success_frac", "%.3f"), p.get("safety_gate_closed_msgs")))
