#!/usr/bin/env python3
"""World/lighting probe (runs in the scot-arena container against a running Arena; started by arena_world_probe.sh).
Measures, for one (map, world, lighting) combination:
  * RTF (sim s / wall s) in four phases of --phase-secs wall seconds: idle (no camera subscriber: Gazebo does not render), depth image subscribed,
    RGB image subscribed, both -> the render cost of the RGB-D camera, and the image rates (per wall s and per sim s);
  * RGB frame and depth preview of the robot's view along the route, mean brightness of the whole image and of the crops of two test pedestrians
    (Arena actor1, spawned static 2.5 m / 4.5 m ahead, GT box from the camera TF; foreground = depth within +-0.6 m of the pedestrian's depth);
  * map <-> world alignment: depth along the optical axis plane (image centre row) against a ray cast in the occupancy map from the camera pose
    (median abs error and fraction within 0.3 m over the columns where both are < 6.5 m).
Writes probe.json, rgb.png, rgb_peds.png (boxes), depth.png in --out.
  arena_world_probe.py --out DIR --map MAP --sx X --sy Y [--phase-secs 10]"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rospy
import tf2_ros
from PIL import Image as PImage, ImageDraw
from sensor_msgs.msg import Image
from rosgraph_msgs.msg import Clock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import map_check as mc  # noqa: E402

FX, CX, CY = 337.2, 320.5, 240.5
OPT = "scot_disc/rgbd_camera_optical_frame"


def img_to_np(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
    return a[:, :, ::-1] if m.encoding.startswith("bgr") else a[:, :, :3]


def depth_to_np(m):
    d = np.frombuffer(m.data, np.float32 if m.encoding == "32FC1" else np.uint16).reshape(m.height, m.width).astype(np.float32)
    if m.encoding != "32FC1":
        d = d / 1000.0
    d[~np.isfinite(d)] = 0
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--map", required=True)
    ap.add_argument("--sx", type=float, required=True)
    ap.add_argument("--sy", type=float, required=True)
    ap.add_argument("--phase-secs", type=float, default=10.0)
    ap.add_argument("--save-raw", action="store_true", help="also write rgb.npy (uint8 HxWx3) and depth.npy (float32 m) of the captured frame (render backend comparison)")
    a, _ = ap.parse_known_args([x for x in sys.argv[1:] if not x.startswith("__")])
    rospy.init_node("arena_world_probe")
    res = {"map": a.map}
    while rospy.Time.now().to_sec() == 0.0 and not rospy.is_shutdown():
        time.sleep(0.1)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf)

    # ---- RTF phases
    cnt = {"depth": 0, "rgb": 0}
    last = {}

    def on_d(m):
        cnt["depth"] += 1
        last["depth"] = m

    def on_r(m):
        cnt["rgb"] += 1
        last["rgb"] = m
    phases = {}

    def phase(name, secs):
        c0 = dict(cnt)
        w0, s0 = time.time(), rospy.Time.now().to_sec()
        time.sleep(secs)
        w1, s1 = time.time(), rospy.Time.now().to_sec()
        phases[name] = {"wall_t0": w0, "wall_t1": w1, "wall_s": w1 - w0, "sim_s": s1 - s0, "rtf": (s1 - s0) / (w1 - w0),
                        "depth_hz_wall": (cnt["depth"] - c0["depth"]) / (w1 - w0), "depth_hz_sim": (cnt["depth"] - c0["depth"]) / max(1e-6, s1 - s0),
                        "rgb_hz_wall": (cnt["rgb"] - c0["rgb"]) / (w1 - w0), "rgb_hz_sim": (cnt["rgb"] - c0["rgb"]) / max(1e-6, s1 - s0)}
    phase("idle", a.phase_secs)
    sd = rospy.Subscriber("/scot_disc/rgbd/depth/image_raw", Image, on_d, queue_size=1, buff_size=2 ** 24)
    time.sleep(2.0)
    phase("depth", a.phase_secs)
    sr = rospy.Subscriber("/scot_disc/rgbd/rgb/image_raw", Image, on_r, queue_size=1, buff_size=2 ** 24)
    time.sleep(2.0)
    phase("depth+rgb", a.phase_secs)
    sd.unregister()
    time.sleep(1.0)
    phase("rgb", a.phase_secs)
    sd = rospy.Subscriber("/scot_disc/rgbd/depth/image_raw", Image, on_d, queue_size=1, buff_size=2 ** 24)
    res["phases"] = phases
    rospy.loginfo("phases %s", json.dumps({k: round(v["rtf"], 3) for k, v in phases.items()}))

    # ---- pose of the camera (map frame)
    t = buf.lookup_transform("map", OPT, rospy.Time(0), rospy.Duration(5.0))
    p = t.transform.translation
    q = t.transform.rotation
    # optical z = forward; heading = yaw of the optical axis projected on the ground
    fz = np.array([2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x), 1 - 2 * (q.x ** 2 + q.y ** 2)])
    yaw = math.atan2(fz[1], fz[0])
    res["camera_pose_map"] = {"x": p.x, "y": p.y, "z": p.z, "yaw": yaw}
    h = np.array([math.cos(yaw), math.sin(yaw)])

    # ---- two test pedestrians ahead of the camera, if the map has the space
    m = mc.load(a.map)
    from arena_scene_node import actor_sdf
    from gazebo_msgs.srv import SpawnModel
    from geometry_msgs.msg import Pose
    rospy.wait_for_service("/gazebo/spawn_sdf_model")
    spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
    left = np.array([-h[1], h[0]])
    peds = []
    for i, (fw, lat) in enumerate([(2.5, 0.0), (4.5, 0.8)]):
        pos = np.array([p.x, p.y]) + h * fw + left * lat
        if m.clearance(*pos) < 0.5:
            res.setdefault("ped_skipped", []).append([float(pos[0]), float(pos[1])])
            continue
        pose = Pose()
        pose.position.x, pose.position.y = float(pos[0]), float(pos[1])
        pose.orientation.z, pose.orientation.w = math.sin((yaw + math.pi) / 2), math.cos((yaw + math.pi) / 2)
        r = spawn("probe_ped%d" % i, actor_sdf("probe_ped%d" % i), "", pose, "world")
        peds.append((pos, r.success))
    res["test_peds"] = [{"pos": [float(x[0][0]), float(x[0][1])], "spawned": bool(x[1])} for x in peds]
    # PedsimGazeboActorPlugin only keeps an actor where an AgentState with its id says: publish the static test poses
    from pedsim_msgs.msg import AgentState, AgentStates
    apub = rospy.Publisher("/pedsim_simulator/simulated_agents", AgentStates, queue_size=1)

    def pub_agents(_e):
        msg = AgentStates()
        msg.header.stamp, msg.header.frame_id = rospy.Time.now(), "odom"
        for i, (pos, ok) in enumerate(peds):
            st = AgentState()
            st.header = msg.header
            st.id, st.type, st.social_state = "probe_ped%d" % i, "adult", "standing"
            st.pose.position.x, st.pose.position.y = float(pos[0]), float(pos[1])
            st.pose.orientation.z, st.pose.orientation.w = math.sin((yaw + math.pi) / 2), math.cos((yaw + math.pi) / 2)
            msg.agent_states.append(st)
        apub.publish(msg)
    rospy.Timer(rospy.Duration(0.05), pub_agents)
    time.sleep(4.0)
    last.clear()
    sr = rospy.Subscriber("/scot_disc/rgbd/rgb/image_raw", Image, on_r, queue_size=1, buff_size=2 ** 24)
    t0 = time.time()
    while ("rgb" not in last or "depth" not in last) and time.time() - t0 < 20:
        time.sleep(0.1)
    rgb, dep = img_to_np(last["rgb"]), depth_to_np(last["depth"])
    t = buf.lookup_transform(OPT, "map", rospy.Time(0), rospy.Duration(5.0))
    R = np.array([[1 - 2 * (t.transform.rotation.y ** 2 + t.transform.rotation.z ** 2), 2 * (t.transform.rotation.x * t.transform.rotation.y - t.transform.rotation.w * t.transform.rotation.z), 2 * (t.transform.rotation.x * t.transform.rotation.z + t.transform.rotation.w * t.transform.rotation.y)],
                  [2 * (t.transform.rotation.x * t.transform.rotation.y + t.transform.rotation.w * t.transform.rotation.z), 1 - 2 * (t.transform.rotation.x ** 2 + t.transform.rotation.z ** 2), 2 * (t.transform.rotation.y * t.transform.rotation.z - t.transform.rotation.w * t.transform.rotation.x)],
                  [2 * (t.transform.rotation.x * t.transform.rotation.z - t.transform.rotation.w * t.transform.rotation.y), 2 * (t.transform.rotation.y * t.transform.rotation.z + t.transform.rotation.w * t.transform.rotation.x), 1 - 2 * (t.transform.rotation.x ** 2 + t.transform.rotation.y ** 2)]])
    T = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
    lum = (0.299 * rgb[..., 0] + 0.587 * rgb[..., 1] + 0.114 * rgb[..., 2]).astype(np.float32)
    res["rgb"] = {"encoding": last["rgb"].encoding, "size": [int(rgb.shape[1]), int(rgb.shape[0])], "mean_luma": float(lum.mean()),
                  "frac_luma_lt_20": float((lum < 20).mean()), "frac_luma_gt_235": float((lum > 235).mean()),
                  "depth_valid_frac": float((dep > 0).mean()), "depth_median_m": float(np.median(dep[dep > 0])) if (dep > 0).any() else None}
    PImage.fromarray(rgb).save(os.path.join(a.out, "rgb.png"))
    if a.save_raw:
        np.save(os.path.join(a.out, "rgb.npy"), np.ascontiguousarray(rgb))
        np.save(os.path.join(a.out, "depth.npy"), dep)
    dv = np.clip(dep / 7.0 * 255, 0, 255).astype(np.uint8)
    PImage.fromarray(dv).save(os.path.join(a.out, "depth.png"))
    boxed = PImage.fromarray(rgb.copy())
    dr = ImageDraw.Draw(boxed)
    crops = []
    for pos, ok in peds:
        pts = []
        for dx in (-0.25, 0.25):
            for dy in (-0.25, 0.25):
                for z in (0.0, 1.75):
                    pc = R @ np.array([pos[0] + dx, pos[1] + dy, z]) + T
                    if pc[2] > 0.1:
                        pts.append((FX * pc[0] / pc[2] + CX, FX * pc[1] / pc[2] + CY, pc[2]))
        if len(pts) < 8:
            crops.append({"pos": [float(pos[0]), float(pos[1])], "in_view": False})
            continue
        us, vs, zs = [x[0] for x in pts], [x[1] for x in pts], [x[2] for x in pts]
        u0, u1, v0, v1 = max(0, int(min(us))), min(rgb.shape[1], int(max(us))), max(0, int(min(vs))), min(rgb.shape[0], int(max(vs)))
        zc = float(np.mean(zs))
        if u1 - u0 < 4 or v1 - v0 < 4:
            crops.append({"pos": [float(pos[0]), float(pos[1])], "in_view": False})
            continue
        dr.rectangle([u0, v0, u1, v1], outline=(255, 0, 0))
        c_l, c_d = lum[v0:v1, u0:u1], dep[v0:v1, u0:u1]
        fg = (np.abs(c_d - zc) < 0.6) & (c_d > 0)
        crops.append({"pos": [float(pos[0]), float(pos[1])], "in_view": True, "depth_z": zc, "box_px": [u0, v0, u1, v1],
                      "crop_mean_luma_box": float(c_l.mean()), "fg_pixels": int(fg.sum()),
                      "crop_mean_luma_fg": float(c_l[fg].mean()) if fg.sum() > 20 else None,
                      "crop_frac_luma_lt_20_fg": float((c_l[fg] < 20).mean()) if fg.sum() > 20 else None})
    boxed.save(os.path.join(a.out, "rgb_peds.png"))
    res["ped_crops"] = crops

    # ---- map <-> world alignment: rotate in place (8 views of 45 deg) and compare the depth of the image centre rows with a ray cast in the
    #      occupancy map from the camera pose (open maps: most views see no wall within 6.5 m, then they do not count)
    from geometry_msgs.msg import Twist
    cpub = rospy.Publisher("/scot_disc/cmd_vel", Twist, queue_size=1)

    def cam_yaw():
        tt = buf.lookup_transform("map", OPT, rospy.Time(0), rospy.Duration(2.0))
        qq = tt.transform.rotation
        fz = np.array([2 * (qq.x * qq.z + qq.w * qq.y), 2 * (qq.y * qq.z - qq.w * qq.x)])
        return math.atan2(fz[1], fz[0]), tt.transform.translation

    errs, views = [], []
    for k in range(8):
        if k:
            y0, _ = cam_yaw()
            tw = Twist(); tw.angular.z = 0.8
            t0 = time.time()
            while abs(((cam_yaw()[0] - y0 + math.pi) % (2 * math.pi)) - math.pi) < math.radians(43) and time.time() - t0 < 6:
                cpub.publish(tw); time.sleep(0.05)
            cpub.publish(Twist()); time.sleep(0.6)
        last.pop("depth", None)
        t0 = time.time()
        while "depth" not in last and time.time() - t0 < 5:
            time.sleep(0.05)
        if "depth" not in last:
            continue
        dep = depth_to_np(last["depth"])
        yaw_k, pk = cam_yaw()
        row = dep[int(CY) - 2:int(CY) + 3].copy()
        row[row == 0] = np.nan
        zr = np.nanmedian(row, axis=0) if np.isfinite(row).any() else np.full(640, np.nan)
        n = 0
        for u in range(8, 640, 16):
            bear = math.atan2(u - CX, FX)           # +u = right
            ang = yaw_k - bear
            rr, hit = 0.0, None
            while rr < 9.0:
                x, y = pk.x + math.cos(ang) * rr, pk.y + math.sin(ang) * rr
                if not m.inside(x, y) or m.clearance(x, y) <= 0.0:
                    hit = rr
                    break
                rr += 0.05
            if hit is None or not np.isfinite(zr[u]):
                continue
            pred = hit * math.cos(bear)
            if pred < 6.5 and zr[u] < 6.5:
                errs.append(pred - zr[u]); n += 1
        views.append({"yaw_deg": math.degrees(yaw_k), "cols_compared": n})
    e = np.array(errs)
    res["alignment"] = {"n_cols_compared": len(errs), "views": views,
                        "median_err_m": float(np.median(e)) if len(e) else None, "median_abs_err_m": float(np.median(np.abs(e))) if len(e) else None,
                        "frac_within_0.3m": float(np.mean(np.abs(e) < 0.3)) if len(e) else None,
                        "note": "err = map ray-cast axial depth - sensed depth; map non-free (occupied or unknown) cells count as hit; furniture drawn as unknown in the map still hits"}
    json.dump(res, open(os.path.join(a.out, "probe.json"), "w"), indent=1)
    rospy.loginfo("probe done: %s", json.dumps({"mean_luma": res["rgb"]["mean_luma"], "align": res["alignment"]["median_abs_err_m"], "n": res["alignment"]["n_cols_compared"],
                                               "crops": [c.get("crop_mean_luma_fg") for c in crops]}))


if __name__ == "__main__":
    main()
