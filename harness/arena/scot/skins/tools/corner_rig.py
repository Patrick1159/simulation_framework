#!/usr/bin/env python3
"""corner_rig.py: render rig of the high-contrast skin test (spec .planning/2026-11-25-hc-skins/spec.md, test 1 and the renders for test 2). Runs inside the scot-arena container
against a running Arena (map_empty + scot_disc RGB-D, started by corner_rig.sh), same camera as every SCOT Arena run (640x480, fx 337.2).

Every pool skin of --table is spawned (plus --extra duplicates so that 15 actors are loaded, the study's pedestrian count). Skins walk in pairs at bearings -22 / +22 deg from the optical axis
along their line of sight at 1.2 m/s: `approach` from optical depth 7.2 m to 1.0 m (front view), `recede` from 1.0 m to 7.2 m (back view). Every 0.1 s of sim time the RGB frame is saved and,
from the depth image, the silhouette box of every walking skin (depth within 0.8 m of the pedestrian's depth, not ground) is written to frames.csv (frame, skin, mode, sim_t, z_c, box, fg px, z extent).
Then all actors walk laterally at 8 m depth for 8 sim seconds and the real-time factor is measured with 15 actors moving.
Output (--out): frames/<walk>_<k>.png, frames.csv, rig.json (per-skin pose error / height / spawn status, RTF), meta.json.
  corner_rig.py --out DIR --table skin_table.yaml [--skins id,id] [--extra 3]
"""
import argparse
import csv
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
from PIL import Image as PImage
from sensor_msgs.msg import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
FX, CX, CY = 337.2, 320.5, 240.5
OPT = "scot_disc/rgbd_camera_optical_frame"
SDF_DIRS = ["/scripts/skins", "/ws/src/arena/simulation-setup/entities/obstacles/dynamic"]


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
    import re
    s = open(skin_sdf).read()
    s = re.sub(r'<actor name="[^"]*"', '<actor name="%s"' % name, s, count=1)
    s = re.sub(r'(<plugin name=")pedsim_name(")', r'\g<1>%s\g<2>' % name, s)
    return re.sub(r'<plugin name="actor_collisions_plugin".*?</plugin>', '', s, flags=re.S)


def find_sdf(entity):
    for d in SDF_DIRS:
        p = os.path.join(d, entity, "sdf", entity + ".sdf")
        if os.path.isfile(p):
            return p
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--table", required=True)
    ap.add_argument("--skins", default="")
    ap.add_argument("--extra", type=int, default=3)
    ap.add_argument("--speed", type=float, default=1.2)
    ap.add_argument("--bearing", type=float, default=22.0)
    ap.add_argument("--z-far", type=float, default=7.2)
    ap.add_argument("--z-near", type=float, default=1.0)
    ap.add_argument("--dt", type=float, default=0.1)
    ap.add_argument("--spawn-gap", type=float, default=1.5)
    a, _ = ap.parse_known_args([x for x in sys.argv[1:] if not x.startswith("__")])
    os.makedirs(os.path.join(a.out, "frames"), exist_ok=True)
    tbl = yaml.safe_load(open(a.table))
    rows = {r["id"]: r for r in tbl["skins"]}
    pool = [r["id"] for r in tbl["skins"] if r.get("pool")]
    want = [s for s in a.skins.split(",") if s] or pool
    from gazebo_msgs.msg import ModelStates
    from gazebo_msgs.srv import SpawnModel
    from geometry_msgs.msg import Pose
    from pedsim_msgs.msg import AgentState, AgentStates
    rospy.init_node("corner_rig")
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
    meta = {"camera_world": C.tolist(), "cam_yaw": cam_yaw, "args": vars(a), "table": a.table, "skins": want}
    json.dump(meta, open(os.path.join(a.out, "meta.json"), "w"), indent=1)

    # spawn: pool skins, then duplicates of the first ones (names sk_<id> / sk_<id>_dup<k>); parked behind the camera
    rospy.wait_for_service("/gazebo/spawn_sdf_model")
    spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
    actors = [(s, "sk_" + s) for s in want] + [(want[k % len(want)], "sk_%s_dup%d" % (want[k % len(want)], k)) for k in range(a.extra)]
    res = {"skins": {s: {} for s in want}, "actors": [n for _, n in actors]}
    park = {}
    for i, (sid, nm) in enumerate(actors):
        r = rows[sid]
        p_ = C[:2] - fwd[:2] * 6.0 + left[:2] * (0.8 * (i - len(actors) / 2))
        park[nm] = (float(p_[0]), float(p_[1]))
        sp = find_sdf(r["entity"])
        ok, msg = False, "no sdf for %s" % r["entity"]
        if sp:
            p = Pose(); p.position.x, p.position.y = park[nm]; p.orientation.w = 1.0
            try:
                q = spawn(nm, actor_sdf(nm, sp), "", p, "world")
                ok, msg = bool(q.success), q.status_message
            except Exception as e:  # noqa: BLE001
                msg = repr(e)
        if nm == "sk_" + sid:
            res["skins"][sid].update({"spawned": ok, "spawn_msg": msg, "entity": r["entity"], "sdf": sp, "animation_factor": r["animation_factor"], "model_height": r["model_height"]})
        rospy.loginfo("spawn %s -> %s %s", nm, ok, msg)
        rospy.sleep(a.spawn_gap)
    live = [s for s in want if res["skins"][s].get("spawned")]
    state = {nm: (park[nm][0], park[nm][1], 0.0, 0.0, 0.0) for _, nm in actors}
    pub = rospy.Publisher("/pedsim_simulator/simulated_agents", AgentStates, queue_size=1)
    lock = threading.Lock()
    stop = threading.Event()
    cmd_log = []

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
    rospy.Subscriber("/gazebo/model_states", ModelStates, lambda m: ms_log.append((rospy.Time.now().to_sec(), {n: (p.position.x, p.position.y, p.position.z) for n, p in zip(m.name, m.pose) if n.startswith("sk_")})), queue_size=1)
    last = {}
    rospy.Subscriber("/scot_disc/rgbd/rgb/image_raw", Image, lambda m: last.__setitem__("rgb", m), queue_size=1, buff_size=2 ** 24)
    rospy.Subscriber("/scot_disc/rgbd/depth/image_raw", Image, lambda m: last.__setitem__("depth", m), queue_size=1, buff_size=2 ** 24)
    uu, vv = np.meshgrid(np.arange(640), np.arange(480))
    dirs = np.stack([(uu - CX) / FX, (vv - CY) / FX, np.ones_like(uu, float)], -1)
    wd = dirs @ R.T
    with np.errstate(divide="ignore", invalid="ignore"):
        zg = np.where(wd[..., 2] < -1e-6, -C[2] / wd[..., 2], np.inf)

    def silhouette(dep, pos_xy, half_w=0.55):
        pc = R.T @ (np.array([pos_xy[0], pos_xy[1], 0.0]) - C)
        zc = pc[2]
        if zc < 0.4:
            return None
        u0 = CX + FX * pc[0] / zc
        fg = (np.abs(uu - u0) < FX * half_w / zc) & (dep > 0.2) & (np.abs(dep - zc) < 0.8) & (np.abs(dep - zg) > 0.08)
        if fg.sum() < 80:
            return {"z_c": float(zc), "fg_px": int(fg.sum())}
        P = C + (dirs * dep[..., None])[fg] @ R.T
        ys, xs = np.nonzero(fg)
        return {"z_c": float(zc), "fg_px": int(fg.sum()), "z_min_m": float(P[:, 2].min()), "z_max_m": float(P[:, 2].max()),
                "x0": int(xs.min()), "y0": int(ys.min()), "x1": int(xs.max()), "y1": int(ys.max())}

    csvf = open(os.path.join(a.out, "frames.csv"), "w", newline="")
    wr = csv.writer(csvf)
    wr.writerow(["frame", "walk", "mode", "skin", "sim_t", "z_c", "fg_px", "x0", "y0", "x1", "y1", "z_min_m", "z_max_m", "px", "py"])
    zspan = a.z_far - a.z_near
    ray_speed = a.speed
    walks = []
    for mode in ("approach", "recede"):
        for bi in range(0, len(live), 2):
            walks.append((mode, live[bi:bi + 2]))
    errs = {s: [] for s in live}
    zmax = {s: [] for s in live}
    nfr = 0
    for wi, (mode, bt) in enumerate(walks):
        bearings = [-math.radians(a.bearing), math.radians(a.bearing)][:len(bt)] if len(bt) == 2 else [0.0]
        rays = []
        for b in bearings:
            d = fwd + left * math.tan(b)
            rays.append(d[:2] / np.linalg.norm(d[:2]))

        def pos_at(k, z):          # world xy of walker k at optical depth z along its line of sight
            return C[:2] + fwd[:2] * z + left[:2] * z * math.tan(bearings[k])
        sgn = -1.0 if mode == "approach" else 1.0
        z_start = a.z_far if mode == "approach" else a.z_near
        # stand 2.5 s at the start pose (mesh load, settle), facing the walking direction
        with lock:
            for k, sid in enumerate(bt):
                p = pos_at(k, z_start)
                dvec = sgn * rays[k]
                state["sk_" + sid] = (float(p[0]), float(p[1]), math.atan2(dvec[1], dvec[0]), 0.0, 0.0)
        rospy.sleep(2.5)
        t0 = rospy.Time.now().to_sec()
        dz_dt = ray_speed * float(np.mean([np.cos(b) for b in bearings]))
        T = zspan / dz_dt
        del cmd_log[:]
        del ms_log[:]
        last_save = -1.0
        while not rospy.is_shutdown():
            now = rospy.Time.now().to_sec() - t0
            if now > T:
                break
            z_now = z_start + sgn * dz_dt * now
            with lock:
                for k, sid in enumerate(bt):
                    p = pos_at(k, z_now)
                    dvec = sgn * rays[k]
                    state["sk_" + sid] = (float(p[0]), float(p[1]), math.atan2(dvec[1], dvec[0]), float(dvec[0] * ray_speed), float(dvec[1] * ray_speed))
            rm, dm = last.get("rgb"), last.get("depth")
            if rm is not None and dm is not None and now - last_save >= a.dt and abs(rm.header.stamp.to_sec() - dm.header.stamp.to_sec()) < 0.05:
                last_save = now
                rgb, dep = img_to_np(rm), depth_to_np(dm)
                tw = rm.header.stamp.to_sec() - t0
                zt = z_start + sgn * dz_dt * tw
                fn = "w%02d_%03d.png" % (wi, int((tw if tw > 0 else 0) * 100))
                PImage.fromarray(rgb).save(os.path.join(a.out, "frames", fn), compress_level=1)
                nfr += 1
                for k, sid in enumerate(bt):
                    p = pos_at(k, zt)
                    m = silhouette(dep, p)
                    if m and "x0" in m:
                        wr.writerow([fn, wi, mode, sid, "%.3f" % rm.header.stamp.to_sec(), "%.3f" % m["z_c"], m["fg_px"], m["x0"], m["y0"], m["x1"], m["y1"], "%.3f" % m["z_min_m"], "%.3f" % m["z_max_m"], "%.3f" % p[0], "%.3f" % p[1]])
                        zmax[sid].append(m["z_max_m"])
                csvf.flush()
            time.sleep(0.01)
        cts = np.array([c[0] for c in cmd_log])
        for ts, d in ms_log:
            if ts < t0 + 0.8 or len(cts) == 0:
                continue
            j = int(np.searchsorted(cts, ts, side="right")) - 1
            if j < 0:
                continue
            for sid in bt:
                nm = "sk_" + sid
                if nm in d and nm in cmd_log[j][1]:
                    errs[sid].append(float(np.hypot(d[nm][0] - cmd_log[j][1][nm][0], d[nm][1] - cmd_log[j][1][nm][1])))
        with lock:
            for sid in bt:
                state["sk_" + sid] = (park["sk_" + sid][0], park["sk_" + sid][1], 0.0, 0.0, 0.0)
        rospy.sleep(0.8)
        rospy.loginfo("walk %d/%d %s %s frames so far %d", wi + 1, len(walks), mode, bt, nfr)
    csvf.close()
    # RTF with all actors walking (laterally at 8 m depth, 1.2 m/s, spread over the field of view)
    sim0, wall0 = rospy.Time.now().to_sec(), time.time()
    n_act = len(actors)
    while rospy.Time.now().to_sec() - sim0 < 8.0 and not rospy.is_shutdown():
        now = rospy.Time.now().to_sec() - sim0
        with lock:
            for i, (sid, nm) in enumerate(actors):
                z = 5.0 + 3.0 * (i % 3) / 2.0
                lat = -4.0 + 8.0 * ((i * 7) % n_act) / max(n_act - 1, 1) - 1.2 * now
                p = C[:2] + fwd[:2] * z + left[:2] * lat
                state[nm] = (float(p[0]), float(p[1]), cam_yaw - math.pi / 2, float(-left[0] * a.speed), float(-left[1] * a.speed))
        time.sleep(0.02)
    rtf = (rospy.Time.now().to_sec() - sim0) / max(time.time() - wall0, 1e-6)
    stop.set()
    for s in live:
        e = np.array(errs[s]) if errs[s] else np.array([np.nan])
        res["skins"][s]["pose_err_m"] = {"n": len(errs[s]), "rmse": float(np.sqrt(np.nanmean(e ** 2))), "max": float(np.nanmax(e))}
        z = np.array(zmax[s]) if zmax[s] else np.array([np.nan])
        res["skins"][s]["height_m_walk"] = {"n": len(zmax[s]), "median_zmax": float(np.nanmedian(z)), "p90_zmax": float(np.nanpercentile(z, 90))}
    res["rtf_15_actors_walking"] = rtf
    res["n_actors"] = n_act
    res["frames"] = nfr
    json.dump(res, open(os.path.join(a.out, "rig.json"), "w"), indent=1)
    rospy.loginfo("corner rig done: %d frames, rtf %.3f with %d actors", nfr, rtf, n_act)


if __name__ == "__main__":
    main()
