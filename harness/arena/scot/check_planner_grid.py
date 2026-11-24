#!/usr/bin/env python3
"""Check that the grid T-MPC reads keeps the known static world lethal (static_decay_gate.py), also while the robot stands still.
  check_planner_grid.py RUN_DIR      (needs raw.bag with /scot_arena/static_costmap_planner_3hz and /scot_arena/static_costmap_3hz; container python: rosbag)
For every planner-grid frame: the cells of its window that are inside the KNOWN static map (static_map/ + clutter.csv, known_static.KnownStatic) and the share of them that are lethal in the planner grid
and in the perceived grid (/scot_arena/static_costmap_3hz = costmap_2d output before decay and merge). Also: frames in which the robot is stopped (|v| < 0.05 m/s on /scot_disc/odom within 0.5 s).
Writes RUN_DIR/planner_grid_check.json: {frames, known_cells_per_frame_mean, planner_lethal_share_min/mean, perceived_lethal_share_min/mean, frames_stopped, planner_share_min_stopped, ...}. Exit 1 if any planner share < 1."""
import json
import os
import sys

import numpy as np
import rosbag

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from known_static import KnownStatic  # noqa: E402


def grid_arrays(m):
    i = m.info
    d = np.array(m.data, dtype=np.int8).reshape(i.height, i.width)
    xs = i.origin.position.x + (np.arange(i.width) + 0.5) * i.resolution
    ys = i.origin.position.y + (np.arange(i.height) + 0.5) * i.resolution
    return d, xs, ys


def main():
    run = sys.argv[1]
    ks = KnownStatic(os.path.join(run, "static_map"), os.path.join(run, "clutter.csv"))
    odom, planner, perceived = [], [], []
    for topic, m, t in rosbag.Bag(os.path.join(run, "raw.bag")).read_messages(topics=["/scot_disc/odom", "/scot_arena/static_costmap_planner_3hz", "/scot_arena/static_costmap_3hz"]):
        ts = t.to_sec()
        if topic == "/scot_disc/odom":
            odom.append((ts, m.twist.twist.linear.x))
        elif topic.endswith("planner_3hz"):
            planner.append((ts, m))
        else:
            perceived.append((ts, m))
    odom = np.array(odom)
    res = {"frames": len(planner), "perceived_frames": len(perceived)}
    pshare, qshare, stopped, kcount = [], [], [], []
    pt = np.array([t for t, _ in perceived]) if perceived else np.array([])
    for ts, m in planner:
        d, xs, ys = grid_arrays(m)
        k = ks.lookup(xs[None, :], ys[:, None])
        if k.sum() == 0:
            continue
        kcount.append(int(k.sum()))
        pshare.append(float((d[k] > 0).mean()))
        if len(pt):
            j = int(np.argmin(abs(pt - ts)))
            if abs(pt[j] - ts) < 0.5:
                dq, xq, yq = grid_arrays(perceived[j][1])
                kq = ks.lookup(xq[None, :], yq[:, None])
                qshare.append(float((dq[kq] > 0).mean()) if kq.sum() else np.nan)
        w = odom[(odom[:, 0] > ts - 0.5) & (odom[:, 0] < ts + 0.5)]
        stopped.append(bool(len(w) and np.abs(w[:, 1]).max() < 0.05))
    pshare, qshare, stopped = np.array(pshare), np.array(qshare), np.array(stopped)
    res.update(known_cells_per_frame_mean=float(np.mean(kcount)) if kcount else None, planner_lethal_share_min=float(pshare.min()) if len(pshare) else None,
               planner_lethal_share_mean=float(pshare.mean()) if len(pshare) else None, perceived_lethal_share_min=float(np.nanmin(qshare)) if len(qshare) else None,
               perceived_lethal_share_mean=float(np.nanmean(qshare)) if len(qshare) else None, frames_stopped=int(stopped.sum()),
               planner_share_min_stopped=float(pshare[stopped].min()) if stopped.any() else None,
               perceived_share_min_stopped=float(np.nanmin(qshare[:len(stopped)][stopped[:len(qshare)]])) if len(qshare) and stopped[:len(qshare)].any() else None)
    json.dump(res, open(os.path.join(run, "planner_grid_check.json"), "w"), indent=1)
    print(json.dumps(res))
    return 0 if res["planner_lethal_share_min"] == 1.0 else 1


if __name__ == "__main__":
    sys.exit(main())
