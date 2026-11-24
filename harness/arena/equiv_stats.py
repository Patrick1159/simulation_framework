#!/usr/bin/env python3
"""equiv_stats.py <run-dir-glob>...: one JSON line per run (container, /opt/arena_venv python, rosbag): timing and outcome numbers used to
compare 1-up vs N-up (and cpu vs gpu rendering) runs of the same scene.
  mpc_solve_{mean,p95}_ms   /mpc/status.solve_time_ms (all msgs)      tracker_{mean,p95}_ms   /scot/tracker_ms
  track_lat_{mean,p95}_ms   bag receive time - header.stamp of /scot/tracks (both on the sim clock, so SIM milliseconds: image stamp -> tracker output
                            as recorded; wall latency = this / rtf)
  rtf, time_to_goal_s, min_clearance_ped_m, min_clearance_static_m, path_length_m, goal_success, valid; slots.txt of the run dir.
usage (container): /opt/arena_venv/bin/python3 /scripts/equiv_stats.py '/runs/q-eq1-*' ..."""
import glob, json, os, sys
import numpy as np
import rosbag

def pct(a, q): return float(np.percentile(a, q)) if len(a) else None
def mean(a): return float(np.mean(a)) if len(a) else None

for pat in sys.argv[1:]:
    for d in sorted(glob.glob(pat)):
        for pm in glob.glob(os.path.join(d, "data", "*", "*", "*", "planning_metrics.json")):
            rd = os.path.dirname(pm); P = json.load(open(pm)); solve, trk, lat = [], [], []
            with rosbag.Bag(os.path.join(rd, "raw.bag")) as b:
                for t, m, ts in b.read_messages(topics=["/mpc/status", "/scot/tracker_ms", "/scot/tracks"]):
                    if t == "/mpc/status": solve.append(m.solve_time_ms)
                    elif t == "/scot/tracker_ms": trk.append(m.data)
                    else: lat.append((ts - m.header.stamp).to_sec() * 1000.0)
            slots = {}
            try:
                for l in open(os.path.join(d, "slots.txt")): k, _, v = l.strip().partition("="); slots[k] = v
            except Exception: pass
            print(json.dumps({"run": os.path.basename(d), "mpc_solve_mean_ms": mean(solve), "mpc_solve_p95_ms": pct(solve, 95), "n_solve": len(solve),
                "tracker_mean_ms": mean(trk), "tracker_p95_ms": pct(trk, 95), "track_lat_mean_ms": mean(lat), "track_lat_p95_ms": pct(lat, 95),
                "rtf": (P.get("rtf") or {}).get("rtf"), "time_to_goal_s": P.get("time_to_goal_s"), "min_clearance_ped_m": P.get("min_clearance_ped_m"),
                "min_clearance_static_m": P.get("min_clearance_static_m"), "path_length_m": P.get("path_length_m"), "goal_success": P.get("goal_success"),
                "valid": P.get("valid"), "slots": slots}))
