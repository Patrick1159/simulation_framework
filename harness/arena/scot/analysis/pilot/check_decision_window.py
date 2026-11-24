#!/usr/bin/env python3
"""Pilot seed filter: does the robot's decision time fall inside the pedestrian pair's ambiguity window, judged from the NOMINAL robot path?

usage: check_decision_window.py GT.csv --start x y yaw --goal x y --vref 1.2 [--t-lag 0.75] [--t-dec 4.0]
GT.csv = scene ground truth (t,id,x,y; script time 0 = GO, as the Arena scene node writes it or scot_bench trajectories exported to csv).
Nominal robot = straight line start -> goal at vref after t_lag (the reference path the trigger publishes), camera pose = robot pose.
Uses scot_bench.labeler.label_run (FOV 87 deg, 0.3..7 m axial; scene occluder polygons can be passed with --occluders json [[id, polygon]...]).
Accept a seed iff for the designed event (the pair crossing with min distance < 1.5 m):
  (a) labeler.decision_relevant: min over [t_e - 1, t_sep] of (robot distance to the crossing point)/speed <= T_DEC (default 4 s = plan_horizon);
  (b) both_in_fov at the event (occluded_in_window is printed only: the near pedestrian occluding the far one is the designed ambiguity);
  (c) decision time t_dec = first time the robot's time-to-reach of the crossing point is <= T_DEC lies in [t_e - 1, t_sep + 3]
      (the ambiguity + post-separation window of pilot_lib); the margin (t_dec - t_e) is reported, so seeds can be binned.
Prints one line: ACCEPT/REJECT + the numbers.  (b) and (c) are checks of this script, not of the labeler.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pilot_lib as L  # noqa: E402  (sets up the scot_bench / scot_bridge paths)
from scot_bench import labeler as lab  # noqa: E402
from scot_bench.io_csv import load_gt_csv  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("gt")
ap.add_argument("--start", nargs=3, type=float, required=True)
ap.add_argument("--goal", nargs=2, type=float, required=True)
ap.add_argument("--vref", type=float, default=1.2)
ap.add_argument("--t-lag", type=float, default=0.75)
ap.add_argument("--t-dec", type=float, default=4.0)
ap.add_argument("--occluders", default=None)
a = ap.parse_args()
gt = load_gt_csv(a.gt)
t0 = min(v[0][0] for v in gt.values())
t1 = max(v[0][-1] for v in gt.values())
t = np.arange(t0, t1, 0.05)
s, g = np.array(a.start[:2]), np.array(a.goal)
d = np.linalg.norm(g - s)
dirn = (g - s) / d
dist = np.clip(a.vref * (t - a.t_lag), 0.0, d)
xy = s + dist[:, None] * dirn
yaw = np.full(len(t), math.atan2(dirn[1], dirn[0]))
occ = [(o[0], np.array(o[1])) for o in json.load(open(a.occluders))] if a.occluders else []
lb = lab.label_run(gt, t, xy, yaw, occ, lab.FovParams(87.0, 0.3, 7.0), ped_radius=0.25, plan_horizon=a.t_dec)
if not lb.events:
    print("REJECT no crossing event")
    sys.exit(1)
ok_all = True
for e in lb.events:
    ts = e.t_separate if e.t_separate is not None else e.t + 2.0
    ttr = np.linalg.norm(xy - np.array(e.point), axis=1) / np.maximum(a.vref * (t >= a.t_lag), 0.05)
    td = next((tt for tt, r in zip(t, ttr) if r <= a.t_dec), None)
    in_win = td is not None and e.t - 1.0 <= td <= ts + 3.0
    ok = e.decision_relevant and e.both_in_fov and in_win  # occlusion by the other pedestrian is the designed ambiguity: informational only
    ok_all &= ok
    print("%s event ped %d-%d t_e %.2f t_sep %.2f offset %.2f angle %s | decision_relevant %s min_ttr %.1f | both_in_fov %s occluded %s | t_dec %s (t_dec - t_e = %s)" % (
        "ACCEPT" if ok else "REJECT", e.ped_a, e.ped_b, e.t, ts, e.lateral_offset, "nan" if e.angle_deg != e.angle_deg else "%.0f" % e.angle_deg,
        e.decision_relevant, e.min_ttr, e.both_in_fov, e.occluded_in_window, None if td is None else "%.2f" % td,
        None if td is None else "%+.2f s" % (td - e.t)))
sys.exit(0 if ok_all else 1)
