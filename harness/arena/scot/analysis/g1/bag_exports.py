#!/usr/bin/env python3
"""Planner-side exports of a run: /doa_obstacles_tmpc of raw.bag -> csv (t, obstacle index, x, y, n_modes, p_sum, p_max).
usage (container, arena venv): bag_exports.py raw.bag OUT.csv      t = message header stamp (sim time) if present else bag time.
G1 (2026-11-08): closed-loop existence evaluation needs 'false exports' (exported obstacle not within 1 m of any GT pedestrian) and
the time each pedestrian first reaches the planner; both are computed from this csv by exist_closed.py."""
import sys
import rosbag
bag = rosbag.Bag(sys.argv[1])
with open(sys.argv[2], "w") as f:
    f.write("t,i,x,y,n_modes,p_sum,p_max\n")
    for _, m, t in bag.read_messages(topics=["/doa_obstacles_tmpc"]):
        ts = m.header.stamp.to_sec() if hasattr(m, "header") and m.header.stamp.to_sec() > 0 else t.to_sec()
        if not m.obstacles:
            f.write("%.3f,-1,nan,nan,0,0,0\n" % ts)
        for i, o in enumerate(m.obstacles):
            p = list(o.probabilities)
            f.write("%.3f,%d,%.4f,%.4f,%d,%.4f,%.4f\n" % (ts, i, o.pose.position.x, o.pose.position.y, len(o.gaussians), sum(p), max(p) if p else 0))
bag.close()
