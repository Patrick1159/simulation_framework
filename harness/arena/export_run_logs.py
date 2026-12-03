#!/usr/bin/env python3
"""Small CSV logs from raw.bag that the other exporters do not write (work package H7). Runs in the arena container after the run (process_run.sh), needs rosbag + tf2.
  export_run_logs.py RUN_DIR
Writes RUN_DIR/csv/robot.csv      t,x,y,z,yaw,v_body,wz      /scot_disc/odom (Gazebo ground truth pose, frame odom = world; v_body = twist.linear.x, wz = twist.angular.z), every message (~20-50 Hz)
       RUN_DIR/csv/cmd.csv        t,src,v,w                  src = raw (/mpc/cmd_vel_raw, planner output) | gated (/scot_disc/cmd_vel, after the safety gate)
       RUN_DIR/camera_extrinsic.json   robot base_link -> RGB-D optical frame from /tf_static (+ camera_link), xyz [m] and quaternion xyzw, optical axis = +z, x right, y down
t = bag (sim) time in seconds, the same clock as gt.csv / tracker.csv."""
import csv
import json
import math
import os
import sys

import rosbag


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    run = sys.argv[1]
    bag = rosbag.Bag(os.path.join(run, "raw.bag"))
    os.makedirs(os.path.join(run, "csv"), exist_ok=True)
    fr = open(os.path.join(run, "csv", "robot.csv"), "w", newline="")
    fc = open(os.path.join(run, "csv", "cmd.csv"), "w", newline="")
    wr, wc = csv.writer(fr), csv.writer(fc)
    wr.writerow(["t", "x", "y", "z", "yaw", "v_body", "wz"])
    wc.writerow(["t", "src", "v", "w"])
    tfs = {}
    n = 0
    for topic, m, t in bag.read_messages(topics=["/scot_disc/odom", "/scot_disc/cmd_vel", "/mpc/cmd_vel_raw", "/tf_static"]):
        ts = t.to_sec()
        if topic == "/scot_disc/odom":
            p = m.pose.pose
            wr.writerow(["%.4f" % ts, "%.5f" % p.position.x, "%.5f" % p.position.y, "%.4f" % p.position.z, "%.5f" % yaw_of(p.orientation),
                         "%.5f" % m.twist.twist.linear.x, "%.5f" % m.twist.twist.angular.z])
            n += 1
        elif topic in ("/scot_disc/cmd_vel", "/mpc/cmd_vel_raw"):
            wc.writerow(["%.4f" % ts, "gated" if topic == "/scot_disc/cmd_vel" else "raw", "%.5f" % m.linear.x, "%.5f" % m.angular.z])
        else:
            for tr in m.transforms:
                tfs[(tr.header.frame_id.lstrip("/"), tr.child_frame_id.lstrip("/"))] = tr.transform
    fr.close()
    fc.close()
    out = {"note": "static transforms from /tf_static, parent -> child (child pose in parent)", "transforms": {}}
    for (par, ch), tr in sorted(tfs.items()):
        if "scot_disc" in par and ("rgbd" in ch or "camera" in ch or ch.endswith("base_link")):
            out["transforms"]["%s -> %s" % (par, ch)] = {"xyz": [tr.translation.x, tr.translation.y, tr.translation.z],
                                                         "quat_xyzw": [tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w]}
    json.dump(out, open(os.path.join(run, "camera_extrinsic.json"), "w"), indent=1)
    print("robot.csv %d rows, camera_extrinsic %d transforms" % (n, len(out["transforms"])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
