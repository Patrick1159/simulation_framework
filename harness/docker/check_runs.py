"""Validity table for every planning_metrics.json under the given dirs.
A run is VALID when planning_metrics.json says valid=true (rules in calc_planning_metrics.py)."""
import json, sys, glob, os
K = ["path_length_m", "goal_success", "final_goal_distance_m", "min_clearance_m", "collision_events", "collision_events_ped", "collision_events_static", "min_clearance_static_m",
     "coarse_obstacle_nonempty_msgs", "rematch_msgs", "planner_obstacle_nonempty_msgs", "mpc_solve_time_mean_ms"]
def verdict(d, method):
    # `valid` is written by calc_planning_metrics.py (authoritative rules); a file without it is not judged here
    if "valid" not in d:
        return "no-valid-field"
    return "VALID" if d["valid"] else ",".join(d.get("invalid_reasons") or ["invalid"])
print("run".ljust(44), *[k[:10].rjust(10) for k in K], "verdict")
for root in sys.argv[1:]:
    for f in sorted(glob.glob(os.path.join(root, "**/planning_metrics.json"), recursive=True)):
        d = json.load(open(f)); parts = f.split("/"); method = parts[-3]
        name = "/".join(parts[-4:-1])[-44:]
        cells = [(f"{d.get(k):.2f}" if isinstance(d.get(k), float) else str(d.get(k)))[:10].rjust(10) for k in K]
        print(name.ljust(44), *cells, verdict(d, method))
