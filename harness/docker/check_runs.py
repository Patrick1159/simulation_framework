"""Validity table for every planning_metrics.json under the given dirs.
A run is VALID when the robot moved, perception reached the planner, and metrics are self-consistent."""
import json, sys, glob, os
K = ["path_length_m", "goal_success", "final_goal_distance_m", "min_clearance_m", "collision_events", "collision_events_ped", "collision_events_static", "min_clearance_static_m",
     "coarse_obstacle_nonempty_msgs", "rematch_msgs", "planner_obstacle_nonempty_msgs", "mpc_solve_time_mean_ms"]
def verdict(d, method):
    if "valid" in d:  # written by calc_planning_metrics.py (authoritative rules)
        return "VALID" if d["valid"] else ",".join(d.get("invalid_reasons") or ["invalid"])
    bad = []
    if (d.get("path_length_m") or 0) < 0.5: bad.append("static")
    if method not in ("oracle_gt", "dodt", "fapp") and not d.get("rematch_msgs"): bad.append("no-rematch")
    if not d.get("planner_obstacle_msgs"): bad.append("no-planner-obs")
    if d.get("goal_success") == 1 and (d.get("path_length_m") or 0) < 0.5: bad.append("goal-without-motion")
    return "VALID" if not bad else ",".join(bad)
print("run".ljust(44), *[k[:10].rjust(10) for k in K], "verdict")
for root in sys.argv[1:]:
    for f in sorted(glob.glob(os.path.join(root, "**/planning_metrics.json"), recursive=True)):
        d = json.load(open(f)); parts = f.split("/"); method = parts[-3]
        name = "/".join(parts[-4:-1])[-44:]
        cells = [(f"{d.get(k):.2f}" if isinstance(d.get(k), float) else str(d.get(k)))[:10].rjust(10) for k in K]
        print(name.ljust(44), *cells, verdict(d, method))
