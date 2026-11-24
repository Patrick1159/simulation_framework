#!/usr/bin/env python3
"""Probe of Arena's static model library as the RGB-D camera sees it (runs in the scot-arena container).
Arena (task generator, tm_obstacles:=scenario) has spawned the models of a probe scenario JSON, all at yaw 0. For each model this node
teleports the robot (gazebo set_model_state, probe only) to 4 viewpoints around it (+-x, +-y at --dist), grabs a depth image, lifts the
points to world 3D with the Gazebo pose of the robot and the tf of the camera, and keeps the points near the model above the floor.
Writes <out>/probe.json: per model measured xy extents, convex hull, height, z-slab bboxes, plus model_states poses at start/end
(Arena must not move static models) and one RGB png per model.
Usage: probe_static_models.py <out_dir> <models.json: {name: [x, y]}> [--dist 2.5]"""
import json
import math
import os
import sys

import cv2
import numpy as np
import rospy
import tf2_ros
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetModelState
from sensor_msgs.msg import CameraInfo, Image
from scipy.spatial import ConvexHull


def img_np(m):
    a = np.frombuffer(m.data, dtype=np.float32 if m.encoding == "32FC1" else np.uint8)
    if m.encoding == "32FC1":
        return a.reshape(m.height, m.width)
    ch = 3 if m.encoding in ("rgb8", "bgr8") else a.size // (m.height * m.width)
    return a.reshape(m.height, m.width, ch)


def qmat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    out, models = sys.argv[1], json.load(open(sys.argv[2]))
    dist = float(sys.argv[sys.argv.index("--dist") + 1]) if "--dist" in sys.argv else 2.5
    os.makedirs(out, exist_ok=True)
    rospy.init_node("probe_static_models")
    buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf)
    keep = [rospy.Subscriber("/scot_disc/rgbd/depth/image_raw", Image, lambda m: None, queue_size=1),   # the camera plugin publishes only with image subscribers
            rospy.Subscriber("/scot_disc/rgbd/rgb/image_raw", Image, lambda m: None, queue_size=1)]
    ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, 30)
    ci = rospy.wait_for_message("/scot_disc/rgbd/depth/camera_info", CameraInfo, 30)
    fx, fy, cx, cy = ci.K[0], ci.K[4], ci.K[2], ci.K[5]
    setst = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)

    def poses():
        m = rospy.wait_for_message("/gazebo/model_states", ModelStates, 10)
        return {n: [p.position.x, p.position.y, p.position.z, 2 * math.atan2(p.orientation.z, p.orientation.w)] for n, p in zip(m.name, m.pose)}
    p0 = poses()
    res = {"model_states_start": p0, "models": {}, "dist": dist}
    for name, (mx, my) in models.items():
        pts = []
        for k, ang in enumerate([0, math.pi / 2, math.pi, -math.pi / 2]):
            rx, ry = mx + dist * math.cos(ang), my + dist * math.sin(ang)
            yaw = ang + math.pi
            from gazebo_msgs.msg import ModelState
            st = ModelState(); st.model_name = "scot_disc"; st.reference_frame = "world"
            st.pose.position.x, st.pose.position.y, st.pose.position.z = rx, ry, 0.1
            st.pose.orientation.z, st.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            setst(st)
            t_set = rospy.Time.now()
            rospy.sleep(1.5)
            d = None
            for _ in range(20):
                m = rospy.wait_for_message("/scot_disc/rgbd/depth/image_raw", Image, 10)
                if m.header.stamp > t_set + rospy.Duration(1.0):
                    d = m; break
            if d is None:
                continue
            P = poses()["scot_disc"]
            Rb = qmat([0, 0, math.sin(P[3] / 2), math.cos(P[3] / 2)])
            T = None
            for base in ("scot_disc/base_link", "base_link", "scot_disc/base_footprint"):
                try:
                    T = buf.lookup_transform(base, d.header.frame_id, rospy.Time(0), rospy.Duration(3)); break
                except Exception as e:
                    err = e
            if T is None:
                rospy.logerr("tf %s (frames: %s)", err, buf.all_frames_as_string()[:400]); continue
            tr = T.transform
            Rc = qmat([tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w]); tc = np.array([tr.translation.x, tr.translation.y, tr.translation.z])
            z = img_np(d); h, w = z.shape
            sub = z[::2, ::2]; uu, vv = np.meshgrid(np.arange(0, w, 2), np.arange(0, h, 2))
            ok = np.isfinite(sub) & (sub > 0.3) & (sub < 7.0)
            zc = sub[ok]; X = (uu[ok] - cx) * zc / fx; Y = (vv[ok] - cy) * zc / fy
            pc = np.stack([X, Y, zc], 1)
            pb = pc @ Rc.T + tc
            pw = pb @ Rb.T + np.array([P[0], P[1], P[2]])
            near = (np.abs(pw[:, 0] - mx) < 2.0) & (np.abs(pw[:, 1] - my) < 2.0) & (pw[:, 2] > 0.08)
            pts.append(pw[near])
            if k == 0:
                try:
                    r = rospy.wait_for_message("/scot_disc/rgbd/rgb/image_raw", Image, 10)
                    a = img_np(r); a = a[:, :, ::-1] if r.encoding == "rgb8" else a
                    cv2.imwrite(os.path.join(out, "rgb_%s.png" % name), a)
                except Exception as e:
                    rospy.logwarn("rgb %s", e)
        if not pts or sum(len(p) for p in pts) < 10:
            res["models"][name] = {"points": 0}; continue
        A = np.concatenate(pts)
        hull = ConvexHull(A[:, :2])
        slabs = {}
        for lo, hi in [(0.08, 0.3), (0.3, 0.6), (0.6, 0.9), (0.9, 1.2), (1.2, 1.5), (1.5, 2.0), (2.0, 3.0)]:
            s = A[(A[:, 2] >= lo) & (A[:, 2] < hi)]
            if len(s) > 5:
                slabs["%.1f-%.1f" % (lo, hi)] = [float(s[:, 0].min() - mx), float(s[:, 0].max() - mx), float(s[:, 1].min() - my), float(s[:, 1].max() - my), int(len(s))]
        res["models"][name] = {"points": int(len(A)), "xmin": float(A[:, 0].min() - mx), "xmax": float(A[:, 0].max() - mx),
                               "ymin": float(A[:, 1].min() - my), "ymax": float(A[:, 1].max() - my),
                               "zmax": float(np.percentile(A[:, 2], 99.5)), "zmax_abs": float(A[:, 2].max()),
                               "hull": [[float(A[i, 0] - mx), float(A[i, 1] - my)] for i in hull.vertices], "slabs": slabs}
        rospy.loginfo("probe %s: %s", name, {k: v for k, v in res["models"][name].items() if k not in ("hull", "slabs")})
    p1 = poses()
    res["model_states_end"] = p1
    res["moved"] = {n: [p0[n][i] - p1[n][i] for i in range(4)] for n in p0 if n in p1 and n != "scot_disc" and max(abs(p0[n][i] - p1[n][i]) for i in range(3)) > 1e-3}
    json.dump(res, open(os.path.join(out, "probe.json"), "w"), indent=1)
    rospy.loginfo("probe done, static models moved: %s", res["moved"])


main()
