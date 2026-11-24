#!/usr/bin/env python3
"""Per-run table of the static-channel validation (host python3, json only):  static_val_table.py <run dir glob> ...
Old runs (before the unified static clearance) have min_clearance_static_m = our boxes only and a separate map_traj_clearance block;
their static value here is min(boxes, map_traj.min_clearance_m - robot_radius) (marked 'legacy'). New runs carry the unified value."""
import glob, json, os, sys
def f(x, fmt="%.2f"): return "NA" if x is None else fmt % x
print("%-34s %-5s %4s %6s %6s | %6s %4s | %6s %4s | %5s %5s %5s | %4s %6s %6s %6s %5s" % (
    "run", "valid", "goal", "t_goal", "path", "ped_cl", "coll", "stat_cl", "coll", "mpc_ok", "sol_ms", "max_ms", "rows", "cm_age", "cm_cells", "dc_ms", "trunc"))
for pat in sys.argv[1:]:
    for r in sorted(glob.glob(os.path.expanduser(pat))):
        for d in sorted(glob.glob(r + "/data/*/scot_v2/run_*")):
            try: p = json.load(open(d + "/planning_metrics.json"))
            except Exception as e: print(os.path.basename(r), "ERR", e); continue
            sc = p.get("static_channel") or {}
            st, cs, legacy = p.get("min_clearance_static_m"), p.get("collision_events_static"), ""
            if p.get("static_clearance_map") is None and "static_channel" not in p:
                mt = p.get("map_traj_clearance") or {}
                if mt.get("min_clearance_m") is not None:
                    rr = mt.get("robot_radius", 0.3); m = mt["min_clearance_m"] - rr
                    st = m if st is None else min(st, m); cs = (cs or 0) + (1 if mt.get("any_collision") else 0); legacy = "L"
            print("%-34s %-5s %4s %6s %6s | %6s %4s | %6s%1s %3s | %5s %5s %5s | %4s %6s %6s %6s %5s" % (
                os.path.basename(r)[-34:], "VALID" if p.get("valid") else "INV", p.get("goal_success"), f(p.get("t_goal_reached_s"), "%.1f"),
                f(p.get("path_length_m"), "%.1f"), f(p.get("min_clearance_ped_m")), p.get("collision_events_ped"), f(st), legacy, cs,
                f(p.get("mpc_success_frac")), f(p.get("mpc_solve_time_mean_ms"), "%.0f"), f(p.get("mpc_solve_time_max_ms"), "%.0f"),
                sc.get("decomp_rows_used_max", "-"), f(sc.get("costmap_age_at_solve_s_mean"), "%.3f"), f(sc.get("costmap_lethal_cells_mean"), "%.0f"),
                f(sc.get("decomp_update_ms_mean"), "%.2f"), sc.get("decomp_truncated_updates", "-")))
