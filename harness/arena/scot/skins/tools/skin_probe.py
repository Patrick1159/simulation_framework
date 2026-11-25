#!/usr/bin/env python3
"""skin_probe.py: omen checks of the pedestrian skin set (plan 2026-11-20 scene_build_plan.md section 5). Runs inside the scot-arena container against a running
Arena (map_empty + scot_disc RGB-D; started by skin_probe.sh). For every skin of skin_table.yaml:
  spawn      does the actor spawn and does PedsimGazeboActorPlugin move it (model state follows the commanded pose)
  pose error |xy of /gazebo/model_states - commanded xy| while it walks 1.2 m/s across the view (RMSE, max), actor z against the plugin's model_height/2
  geometry   from the depth image: lowest and highest world z of the pedestrian silhouette (foot height above ground, body height), body width
  luma       mean luma of the silhouette and of torso / legs regions (central columns) of the rendered RGB (compare actor1: 38-40 under `lit`)
  pairs      rendered CIEDE2000 between the members of every similar pair at the same pose, from the torso and legs ROI mean colours
Output (--out): probe_skins.json, static_<batch>.png / walk_<batch>.png (RGB), montage_static.png, montage_walk.png, crops/<skin>_{static,walk}.png, pairs.json
  skin_probe.py --out DIR --table skin_table.yaml [--skins id1,id2] [--dist 3.5] [--lateral 1.1] [--batch 5]
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rospy
import tf2_ros
import yaml
from PIL import Image as PImage, ImageDraw
from sensor_msgs.msg import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, "/scripts")
FX, CX, CY = 337.2, 320.5, 240.5
OPT = "scot_disc/rgbd_camera_optical_frame"


def img_to_np(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
    return (a[:, :, ::-1] if m.encoding.startswith("bgr") else a[:, :, :3]).copy()


def depth_to_np(m):
    d = np.frombuffer(m.data, np.float32 if m.encoding == "32FC1" else np.uint16).reshape(m.height, m.width).astype(np.float32)
    if m.encoding != "32FC1":
        d = d / 1000.0
    d[~np.isfinite(d)] = 0
    return d


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def actor_sdf(name, skin_sdf):
    """same as arena_scene_node.actor_sdf (not imported: that module needs the whole scot_bench of the tree)"""
    import re
    s = open(skin_sdf).read()
    s = re.sub(r'<actor name="[^"]*"', '<actor name="%s"' % name, s, count=1)
    s = re.sub(r'(<plugin name=")pedsim_name(")', r'\g<1>%s\g<2>' % name, s)
    return re.sub(r'<plugin name="actor_collisions_plugin".*?</plugin>', '', s, flags=re.S)


def luma(rgb):
    return 0.299 * rgb[..., 0] + 0.587 * rgb[..., 1] + 0.114 * rgb[..., 2]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--table", required=True)
    ap.add_argument("--skins", default="")
    ap.add_argument("--dist", type=float, default=3.5)
    ap.add_argument("--lateral", type=float, default=1.1)
    ap.add_argument("--batch", type=int, default=5)
    ap.add_argument("--speed", type=float, default=1.2)
    ap.add_argument("--last", default="hunav_elegant_woman", help="comma list of skin ids spawned last")
    ap.add_argument("--spawn-gap", type=float, default=1.5, help="sim seconds to wait after each spawn (Gazebo loads the mesh)")
    a, _ = ap.parse_known_args([x for x in sys.argv[1:] if not x.startswith("__")])
    os.makedirs(os.path.join(a.out, "crops"), exist_ok=True)
    tbl = yaml.safe_load(open(a.table))
    rows = {r["id"]: r for r in tbl["skins"]}
    want = [s for s in a.skins.split(",") if s] or [r["id"] for r in tbl["skins"]]
    want = [s for s in want if s not in a.last.split(",")] + [s for s in want if s in a.last.split(",")]   # risky skins last: a gzserver crash must not hide the others
    from gazebo_msgs.msg import ModelStates
    from gazebo_msgs.srv import SpawnModel
    from geometry_msgs.msg import Pose
    from pedsim_msgs.msg import AgentState, AgentStates
    from scot_bench import skin_variants as sv
    rospy.init_node("skin_probe")
    while rospy.Time.now().to_sec() == 0.0 and not rospy.is_shutdown():
        time.sleep(0.1)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf)
    t = buf.lookup_transform("map", OPT, rospy.Time(0), rospy.Duration(10.0))
    C = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
    R = quat_to_R([t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w])
    fwd = R @ np.array([0, 0, 1.0]); fwd[2] = 0; fwd /= np.linalg.norm(fwd)
    left = np.array([-fwd[1], fwd[0], 0.0])
    cam_yaw = math.atan2(fwd[1], fwd[0])
    res = {"camera_world": C.tolist(), "cam_yaw": cam_yaw, "skins": {}, "args": vars(a)}
    skin_dir = "/ws/src/arena/simulation-setup/entities/obstacles/dynamic"

    # ---- spawn every skin at a parking spot behind the camera
    rospy.wait_for_service("/gazebo/spawn_sdf_model")
    spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
    names = {}
    for i, sid in enumerate(want):
        r = rows[sid]
        nm = "sk_" + sid
        names[sid] = nm
        sdf_path = os.path.join(skin_dir, r["entity"], "sdf", r["entity"] + ".sdf")
        ok, msg = False, ""
        if not os.path.isfile(sdf_path):
            msg = "no entity sdf %s" % sdf_path
        else:
            p = Pose()
            park = C[:2] - fwd[:2] * 6.0 + left[:2] * (0.9 * (i - len(want) / 2))
            p.position.x, p.position.y = float(park[0]), float(park[1])
            p.orientation.w = 1.0
            try:
                q = spawn(nm, actor_sdf(nm, sdf_path), "", p, "world")
                ok, msg = bool(q.success), q.status_message
            except Exception as e:  # noqa: BLE001
                msg = repr(e)
        res["skins"][sid] = {"spawned": ok, "spawn_msg": msg, "animation_factor": r["animation_factor"], "model_height": r["model_height"], "entity": r["entity"]}
        rospy.loginfo("spawn %s -> %s %s", sid, ok, msg)
        rospy.sleep(a.spawn_gap)
    live = [s for s in want if res["skins"][s]["spawned"]]
    # ---- agent publisher thread: poses of every live skin (id -> x, y, yaw, vx, vy)
    state = {nm: (float(C[0] - fwd[0] * 6 + left[0] * 0.9 * (i - len(want) / 2)), float(C[1] - fwd[1] * 6 + left[1] * 0.9 * (i - len(want) / 2)), 0.0, 0.0, 0.0) for i, nm in enumerate(names.values())}
    pub = rospy.Publisher("/pedsim_simulator/simulated_agents", AgentStates, queue_size=1)
    lock = threading.Lock()
    stop = threading.Event()
    cmd_log = []   # (sim_t, {name: (x, y)}) of every published AgentStates; cleared at the start of each walk

    def publisher():
        while not stop.is_set() and not rospy.is_shutdown():
            msg = AgentStates()
            msg.header.stamp, msg.header.frame_id = rospy.Time.now(), "odom"
            with lock:
                items = dict(state)
            for nm, (x, y, yaw, vx, vy) in items.items():
                s = AgentState()
                s.header = msg.header
                s.id, s.type, s.social_state = nm, "adult", "walking" if (vx or vy) else "standing"
                s.pose.position.x, s.pose.position.y = x, y
                s.pose.orientation.z, s.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                s.twist.linear.x, s.twist.linear.y = vx, vy
                msg.agent_states.append(s)
            cmd_log.append((msg.header.stamp.to_sec(), {k: (v[0], v[1]) for k, v in items.items()}))
            pub.publish(msg)
            time.sleep(0.02)
    threading.Thread(target=publisher, daemon=True).start()
    ms_log = []

    def on_ms(m):
        ms_log.append((rospy.Time.now().to_sec(), {n: (p.position.x, p.position.y, p.position.z) for n, p in zip(m.name, m.pose) if n.startswith("sk_")}))
    rospy.Subscriber("/gazebo/model_states", ModelStates, on_ms, queue_size=1)
    last = {}

    def on_r(m):
        last["rgb"] = m

    def on_d(m):
        last["depth"] = m
    rospy.Subscriber("/scot_disc/rgbd/rgb/image_raw", Image, on_r, queue_size=1, buff_size=2 ** 24)
    rospy.Subscriber("/scot_disc/rgbd/depth/image_raw", Image, on_d, queue_size=1, buff_size=2 ** 24)
    uu, vv = np.meshgrid(np.arange(640), np.arange(480))
    dirs = np.stack([(uu - CX) / FX, (vv - CY) / FX, np.ones_like(uu, float)], -1)          # camera optical rays (z = 1)
    wd = dirs @ R.T                                                                         # world directions per unit optical depth
    with np.errstate(divide="ignore", invalid="ignore"):
        zg = np.where(wd[..., 2] < -1e-6, -C[2] / wd[..., 2], np.inf)                         # optical depth of the ground hit per pixel

    def snap():
        last.clear()
        t0 = time.time()
        while ("rgb" not in last or "depth" not in last) and time.time() - t0 < 20:
            time.sleep(0.05)
        return img_to_np(last["rgb"]), depth_to_np(last["depth"])

    def measure(rgb, dep, pos_xy, half_w=0.5):
        """silhouette of the pedestrian standing/walking at pos_xy: depth within 0.8 m of its depth, not the ground; world z extent; torso / legs ROI colours."""
        pw = np.array([pos_xy[0], pos_xy[1], 0.0]) - C
        pc = R.T @ pw
        zc = pc[2]
        if zc < 0.5:
            return None
        u0 = CX + FX * pc[0] / zc
        du = FX * half_w / zc
        cols = (np.abs(uu - u0) < du)
        fg = cols & (dep > 0.2) & (np.abs(dep - zc) < 0.8) & (np.abs(dep - zg) > 0.08)
        if fg.sum() < 50:
            return {"fg_px": int(fg.sum())}
        P = C + (dirs * dep[..., None])[fg] @ R.T
        zmin, zmax = float(P[:, 2].min()), float(P[:, 2].max())
        lat = (P[:, :2] - np.array(pos_xy)) @ left[:2]
        o = {"fg_px": int(fg.sum()), "z_min_m": zmin, "z_max_m": zmax, "width_m": float(np.ptp(lat)), "depth_z": float(zc)}
        L = luma(rgb.astype(float))
        o["luma_fg"] = float(L[fg].mean())
        Hh = max(zmax, 0.3)
        cen = np.abs(((dirs * dep[..., None]) @ R.T)[..., :2].reshape(-1, 2) @ left[:2] - ((np.array(pos_xy) - C[:2]) @ left[:2])) < 0.12
        cen = cen.reshape(fg.shape)
        Pz = (C[2] + (dirs * dep[..., None]) @ R.T[:, 2])
        for nm, (lo, hi) in {"torso": (0.55, 0.74), "legs": (0.18, 0.45)}.items():
            roi = fg & cen & (Pz > lo * Hh) & (Pz < hi * Hh)
            o[nm + "_px"] = int(roi.sum())
            if roi.sum() >= 20:
                m = rgb[roi].astype(float).mean(0) / 255.0
                o[nm + "_rgb"] = m.round(4).tolist()
                o[nm + "_luma"] = float(luma(m * 255))
        # bounding box in pixels for the crop
        ys, xs = np.nonzero(fg)
        o["box_px"] = [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())]
        return o

    def crop(rgb, box, path):
        if box is None:
            return
        x0, y0, x1, y1 = box
        pad = 6
        PImage.fromarray(rgb[max(0, y0 - pad):y1 + pad, max(0, x0 - pad):x1 + pad]).save(path)

    def walkpos(k, now):
        # row k walks across the view at distance dist + 0.35 k; start offsets staggered by 0.95 m so the silhouettes do not overlap in the image
        return C[:2] + fwd[:2] * (a.dist + 0.35 * k) + left[:2] * (1.0 + 0.95 * (a.batch / 2 - k) - a.speed * now)

    batches = [live[i:i + a.batch] for i in range(0, len(live), a.batch)]
    slots = [(a.dist, a.lateral * (k - (a.batch - 1) / 2)) for k in range(a.batch)]
    montage = {"static": [], "walk": []}
    for bi, bt in enumerate(batches):
        # ---- standing, facing the camera
        with lock:
            for k, sid in enumerate(bt):
                p = C[:2] + fwd[:2] * slots[k][0] + left[:2] * slots[k][1]
                state[names[sid]] = (float(p[0]), float(p[1]), cam_yaw + math.pi, 0.0, 0.0)
        rospy.sleep(3.0)
        rgb, dep = snap()
        PImage.fromarray(rgb).save(os.path.join(a.out, "static_b%d.png" % bi))
        for k, sid in enumerate(bt):
            p = C[:2] + fwd[:2] * slots[k][0] + left[:2] * slots[k][1]
            m = measure(rgb, dep, p)
            res["skins"][sid]["static"] = m
            if m and "box_px" in m:
                crop(rgb, m["box_px"], os.path.join(a.out, "crops", sid + "_static.png"))
        # ---- walking laterally (left to right in the image = -left) at --speed, sample mid-walk
        t_start = rospy.Time.now().to_sec()
        t_walk = 4.0
        del ms_log[:]
        del cmd_log[:]
        ms_len0 = 0
        t_snap, got = t_start + 2.0, False
        while not rospy.is_shutdown():
            now = rospy.Time.now().to_sec() - t_start
            if now > t_walk:
                break
            with lock:
                for k, sid in enumerate(bt):
                    p = walkpos(k, now)
                    state[names[sid]] = (float(p[0]), float(p[1]), cam_yaw - math.pi / 2, float(-left[0] * a.speed), float(-left[1] * a.speed))
            if not got and now >= 2.0:
                got = True
                rgbw, depw = snap()
                tw = rospy.Time.now().to_sec() - t_start
                for k, sid in enumerate(bt):
                    p = walkpos(k, tw)
                    m = measure(rgbw, depw, p, half_w=0.5)
                    res["skins"][sid]["walk"] = m
                    if m and "box_px" in m:
                        crop(rgbw, m["box_px"], os.path.join(a.out, "crops", sid + "_walk.png"))
                PImage.fromarray(rgbw).save(os.path.join(a.out, "walk_b%d.png" % bi))
            time.sleep(0.02)
        # pose error: model_states sample vs commanded (the commanded xy at the latest published message before the sample)
        errs = {sid: [] for sid in bt}
        zs = {sid: [] for sid in bt}
        cts = np.array([c[0] for c in cmd_log])
        for ts, d in ms_log:
            if ts < t_start + 0.6 or ts > t_start + t_walk or len(cts) == 0:
                continue
            j = int(np.searchsorted(cts, ts, side="right")) - 1       # last published command not after this model-state sample
            if j < 0:
                continue
            cmd = cmd_log[j][1]
            for k, sid in enumerate(bt):
                nm = names[sid]
                if nm not in d or nm not in cmd:
                    continue
                errs[sid].append(float(np.hypot(d[nm][0] - cmd[nm][0], d[nm][1] - cmd[nm][1])))
                zs[sid].append(float(d[nm][2]))
        for sid in bt:
            e = np.array(errs[sid]) if errs[sid] else np.array([np.nan])
            res["skins"][sid]["pose_err_m"] = {"n": int(len(errs[sid])), "rmse": float(np.sqrt(np.nanmean(e ** 2))), "max": float(np.nanmax(e)), "median": float(np.nanmedian(e))}
            res["skins"][sid]["actor_z_m"] = float(np.median(zs[sid])) if zs[sid] else None
        with lock:
            for sid in bt:
                i = want.index(sid)
                pk = C[:2] - fwd[:2] * 6.0 + left[:2] * (0.9 * (i - len(want) / 2))
                state[names[sid]] = (float(pk[0]), float(pk[1]), 0.0, 0.0, 0.0)
        rospy.sleep(1.0)
    # ---- similar pairs: same slot, standing, facing the camera, one member at a time
    pairs = []
    sid_by_id = {r["id"]: r for r in tbl["skins"]}
    for r in tbl["skins"]:
        if r.get("recolour_of") and r["id"] in live and r["recolour_of"] in live:
            pairs.append((r["recolour_of"], r["id"], r.get("target_dE2000", 5.0)))
    pres = []
    for ida, idb, tgt in pairs:
        meas = {}
        for sid in (ida, idb):
            with lock:
                p = C[:2] + fwd[:2] * a.dist
                state[names[sid]] = (float(p[0]), float(p[1]), cam_yaw + math.pi, 0.0, 0.0)
            rospy.sleep(2.5)
            rgb, dep = snap()
            meas[sid] = measure(rgb, dep, C[:2] + fwd[:2] * a.dist)
            PImage.fromarray(rgb).save(os.path.join(a.out, "pair_%s.png" % sid))
            with lock:
                i = want.index(sid)
                pk = C[:2] - fwd[:2] * 6.0 + left[:2] * (0.9 * (i - len(want) / 2))
                state[names[sid]] = (float(pk[0]), float(pk[1]), 0.0, 0.0, 0.0)
            rospy.sleep(0.5)
        o = {"a": ida, "b": idb, "target_dE2000_rendered_goal": tgt, "calibration": bool(sid_by_id[idb].get("calibration"))}
        for reg in ("torso", "legs"):
            if meas[ida] and meas[idb] and (reg + "_rgb") in meas[ida] and (reg + "_rgb") in meas[idb]:
                la, lb = sv.srgb_to_lab(meas[ida][reg + "_rgb"]), sv.srgb_to_lab(meas[idb][reg + "_rgb"])
                o[reg + "_dE2000_rendered"] = sv.delta_e2000(la, lb)
                o[reg + "_rgb_a"], o[reg + "_rgb_b"] = meas[ida][reg + "_rgb"], meas[idb][reg + "_rgb"]
        pres.append(o)
    res["pairs"] = pres
    stop.set()
    json.dump(res, open(os.path.join(a.out, "probe_skins.json"), "w"), indent=1)
    # montages (crops side by side, labelled)
    for kind in ("static", "walk"):
        ims = []
        for sid in live:
            p = os.path.join(a.out, "crops", "%s_%s.png" % (sid, kind))
            if os.path.isfile(p):
                im = PImage.open(p)
                s = 300.0 / max(im.height, 1)
                im = im.resize((max(1, int(im.width * s)), 300))
                canvas = PImage.new("RGB", (max(im.width, 140), 318), (60, 60, 60))
                canvas.paste(im, (0, 18))
                ImageDraw.Draw(canvas).text((2, 2), sid, fill=(255, 255, 0))
                ims.append(canvas)
        if ims:
            W = sum(i.width for i in ims[:8]); rows_ = [ims[i:i + 8] for i in range(0, len(ims), 8)]
            W = max(sum(i.width for i in r_) for r_ in rows_)
            M = PImage.new("RGB", (W, 318 * len(rows_)), (60, 60, 60))
            for ri, r_ in enumerate(rows_):
                x = 0
                for i in r_:
                    M.paste(i, (x, 318 * ri)); x += i.width
            M.save(os.path.join(a.out, "montage_%s.png" % kind))
    rospy.loginfo("skin probe done")


if __name__ == "__main__":
    main()
