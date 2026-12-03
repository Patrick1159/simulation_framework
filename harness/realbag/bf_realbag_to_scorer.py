#!/usr/bin/env python3
"""bf_realbag_to_scorer.py <out_dir>  -- native DODT / FAPP logger CSVs of one real-bag replay -> the frozen real-bag scorer's
tracker format (/data/rosbag_rerun/scripts: idf1_three_scenes.per_frame, eval_2d_umeyama.py):
    time,tracker_id,pos_x,pos_y,pos_z,vel_x,vel_y,vel_z
in the mocap WORLD frame (score with tracker_frame 'world' and the world-frame GT, as the archived FAPP). time = sim time =
bag record time, the clock of image_timestamps.csv (rospy_time). pos_z / vel_z = 0 (both loggers are 2-D; the scorer is 2-D).
DODT: every row of dodt_native.csv (= the boxes getDynamicObstacles() returned). FAPP: rows with matched == 1 (= what /states
carries). Writes <out_dir>/scorer/{dodt,dodtl,fapp}.csv."""
import csv, os, sys

out = sys.argv[1].rstrip("/")
os.makedirs(out + "/scorer", exist_ok=True)
for s in ("dodt", "dodtl", "fapp"):   # dodtl = DODT-L (2026-11-30), same format as dodt
    src = "%s/%s_native.csv" % (out, s)
    if not os.path.exists(src):
        print("skip", src); continue
    n = 0
    with open(src) as f, open("%s/scorer/%s.csv" % (out, s), "w") as g:
        g.write("time,tracker_id,pos_x,pos_y,pos_z,vel_x,vel_y,vel_z\n")
        for r in csv.DictReader(f):
            if s == "fapp" and int(r["matched"]) != 1:
                continue
            g.write("%s,%s,%s,%s,0,%s,%s,0\n" % (r["t"], r["track_id"], r["x"], r["y"], r["vx"], r["vy"])); n += 1
    print(s, n, "rows ->", "%s/scorer/%s.csv" % (out, s))
