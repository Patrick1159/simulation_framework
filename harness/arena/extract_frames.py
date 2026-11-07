#!/usr/bin/env python3
"""Save 3 RGB + 3 depth frames as PNG where pedestrians are inside the camera FOV (ground truth from /gazebo/model_states + pedsim ids).
Output in <out>: rgb_N.png, depth_N_preview.png (jet, 0-10 m), depth_N_mm.png (16-bit mm), visibility.txt, robot_force.txt.
Usage: extract_frames.py <bag> <out_dir> [n_frames]"""
import sys, math, rosbag, numpy as np, cv2
from cv_bridge import CvBridge
bag, out = sys.argv[1], sys.argv[2]; NF = int(sys.argv[3]) if len(sys.argv) > 3 else 3
CAM = (0.18, 0.0, 0.40); HFOV = 1.2043; RMIN, RMAX = 0.8, 8.0
bg = rosbag.Bag(bag); t0 = bg.get_start_time()
ids = set(); robot_force = {}; ffac = {}
for _, m, t in bg.read_messages(topics=["/pedsim_simulator/simulated_agents"]):
    for a in m.agent_states:
        ids.add(a.id); f = a.forces.robot_force
        robot_force[a.id] = max(robot_force.get(a.id, 0.0), math.sqrt(f.x**2 + f.y**2 + f.z**2))
        ffac[a.id] = (a.forces.robot_ffactor, a.forces.social_ffactor, a.forces.desired_ffactor, a.forces.obstacle_ffactor, a.forces.vmax)
open(out + "/robot_force.txt", "w").write("agent: max|robot_force| over bag; (robot_ffactor, social_ffactor, desired_ffactor, obstacle_ffactor, vmax) from pedsim AgentState.forces\n" + "\n".join("%s %.4f %s" % (k, robot_force[k], tuple(round(x, 2) for x in ffac[k])) for k in sorted(robot_force)) + "\n")
print("pedestrian ids:", sorted(ids))
vis = []  # (t, n_visible, mean range)
last = -9
for _, m, t in bg.read_messages(topics=["/gazebo/model_states"]):
    ts = t.to_sec()
    if ts - last < 0.5: continue
    last = ts
    names = list(m.name)
    if "jackal" not in names: continue
    jp = m.pose[names.index("jackal")]
    q = jp.orientation; yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    cx = jp.position.x + CAM[0] * math.cos(yaw); cy = jp.position.y + CAM[0] * math.sin(yaw)
    rs = []
    for n, p in zip(names, m.pose):
        if n not in ids: continue
        dx, dy = p.position.x - cx, p.position.y - cy
        r = dx * math.cos(yaw) + dy * math.sin(yaw)  # axial depth z (optical axis), not Euclidean range
        b = math.atan2(-dx * math.sin(yaw) + dy * math.cos(yaw), r)
        if RMIN <= r <= RMAX and abs(b) < HFOV / 2 * 0.9: rs.append(r)
    vis.append((ts, len(rs), float(np.mean(rs)) if rs else 0.0))
open(out + "/visibility.txt", "w").write("t_rel n_pedestrians_in_fov mean_range\n" + "\n".join("%.1f %d %.2f" % (v[0] - t0, v[1], v[2]) for v in vis) + "\n")
chosen = []
for v in (sorted(vis, key=lambda v: (-v[1], v[2])) if NF > 0 else []):
    if (v[1] > 0) and all(abs(v[0] - c[0]) >= 3.0 for c in chosen): chosen.append(v)
    if len(chosen) == NF: break
chosen.sort()
print("chosen (t_rel, n_visible, mean_range):", [(round(c[0] - t0, 1), c[1], round(c[2], 1)) for c in chosen])
b = CvBridge()
for kind, topic in (("rgb", "/jackal/rgbd/rgb/image_raw"), ("depth", "/jackal/rgbd/depth/image_raw")):
    msgs = [(t.to_sec(), m) for _, m, t in bg.read_messages(topics=[topic])]
    for n, c in enumerate(chosen):
        ts, m = min(msgs, key=lambda x: abs(x[0] - c[0]))
        if kind == "rgb":
            cv2.imwrite("%s/rgb_%d.png" % (out, n), b.imgmsg_to_cv2(m, "bgr8"))
        else:
            d = b.imgmsg_to_cv2(m, "passthrough").astype(np.float32)
            d[~np.isfinite(d)] = 0
            cv2.imwrite("%s/depth_%d_mm.png" % (out, n), np.clip(d * 1000, 0, 65535).astype(np.uint16))
            pv = cv2.applyColorMap(np.clip(d / 10.0 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_JET); pv[d == 0] = 0
            cv2.imwrite("%s/depth_%d_preview.png" % (out, n), pv)
        print(kind, n, "t_rel=%.2f" % (ts - t0), m.encoding if kind == "depth" else "")
