#!/usr/bin/env python3
"""I10 integration check (container, arena python: needs rosbag, tf2_ros, sensor_msgs). usage: i10_check.py raw.bag BOX_NAME [PERSON_NAME] [--range 7.0]
1. box pose in /scot_arena/model_states_20hz: straight-line fit x(t)=x0+vx*t (after it starts to move), max residual of the line (m), fitted speed, constant y/z.
2. depth-based umap points: /scot_arena/nonground_5hz (camera frame, recorded with --rec-points) transformed to map with the bag's TF; per cloud, number of
   points within R_POINT (0.35 m, horizontal) of the box centre and above z>0.05 m, only for clouds where the box centre is in the camera FOV (43.5 deg) and
   0.3..range m axial depth (so that 'no points' can mean 'missed'). Same for the person as a reference.
Prints a JSON summary. Nothing is tuned: the result is the measurement."""
import sys, json, math
import numpy as np
import rospy, rosbag, tf2_ros
from sensor_msgs import point_cloud2 as pc2

bag_path, box = sys.argv[1], sys.argv[2]
person = sys.argv[3] if len(sys.argv) > 3 and not sys.argv[3].startswith("--") else None
RANGE = 7.0
R_POINT = 0.35
bag = rosbag.Bag(bag_path)
ms = {}
for _, m, t in bag.read_messages("/scot_arena/model_states_20hz"):
    ts = m.header.stamp.to_sec() if hasattr(m, "header") else t.to_sec()
    for i, n in enumerate(m.name):
        p = m.pose[i].position
        ms.setdefault(n, []).append((t.to_sec(), p.x, p.y, p.z))
out = {"models": sorted(ms)}
def arr(n): return np.array(ms[n])
if box not in ms:
    out["error"] = "box %s not in model_states" % box; print(json.dumps(out)); sys.exit(0)
b = arr(box)
mv = np.where(np.hypot(b[:, 1] - b[0, 1], b[:, 2] - b[0, 2]) > 0.02)[0]
i0 = mv[0] if len(mv) else 0
seg = b[i0:]
A = np.vstack([seg[:, 0], np.ones(len(seg))]).T
cx = np.linalg.lstsq(A, seg[:, 1], rcond=None)[0]; cy = np.linalg.lstsq(A, seg[:, 2], rcond=None)[0]
res = np.hypot(seg[:, 1] - A @ cx, seg[:, 2] - A @ cy)
out["box_fit"] = {"n_samples": int(len(seg)), "speed_fit_mps": float(math.hypot(cx[0], cy[0])), "max_line_residual_m": float(res.max()),
                  "z_min": float(b[:, 3].min()), "z_max": float(b[:, 3].max()), "x_start": float(b[0, 1]), "y_start": float(b[0, 2]), "t_move_start": float(seg[0, 0])}
buf = tf2_ros.Buffer(rospy.Duration(1e6))
for topic, m, t in bag.read_messages(["/tf_static", "/tf"]):
    for tr in m.transforms:
        (buf.set_transform_static if topic == "/tf_static" else buf.set_transform)(tr, "bag")
def interp(n, t):
    a = arr(n); return np.array([np.interp(t, a[:, 0], a[:, 1]), np.interp(t, a[:, 0], a[:, 2])])
def stats(name):
    nclouds = nin = nhit = 0; hits = []; frame = None
    for _, m, t in bag.read_messages("/scot_arena/nonground_5hz"):
        frame = m.header.frame_id
        try:
            T = buf.lookup_transform("map", frame, m.header.stamp).transform
        except Exception:
            continue
        q = T.rotation; x, y, z, w = q.x, q.y, q.z, q.w
        R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
        tt = np.array([T.translation.x, T.translation.y, T.translation.z])
        P = np.array(list(pc2.read_points(m, field_names=("x", "y", "z"), skip_nans=True)))
        nclouds += 1
        c = interp(name, m.header.stamp.to_sec())
        # box centre in the camera frame (optical: z forward, x right)
        Pm = (R @ P.T).T + tt if len(P) else np.zeros((0, 3))
        cam = tt[:2]; fw = R @ np.array([0, 0, 1.0]); fw = fw[:2] / (np.linalg.norm(fw[:2]) + 1e-9)
        d = c - cam; axial = float(d @ fw); lat = float(abs(d[0] * fw[1] - d[1] * fw[0]))
        if not (0.3 <= axial <= RANGE and lat <= axial * math.tan(math.radians(43.5))): continue
        nin += 1
        if len(Pm):
            sel = (np.hypot(Pm[:, 0] - c[0], Pm[:, 1] - c[1]) < R_POINT) & (Pm[:, 2] > 0.05)
            k = int(sel.sum()); hits.append(k); nhit += k > 0
        else: hits.append(0)
    return {"frame": frame, "clouds": nclouds, "clouds_with_target_in_fov_range": nin, "clouds_with_points_near_target": int(nhit),
            "points_near_target_median": float(np.median(hits)) if hits else None, "points_near_target_max": int(max(hits)) if hits else None}
out["points_box"] = stats(box)
if person and person in ms: out["points_person"] = stats(person)
print(json.dumps(out, indent=1))
