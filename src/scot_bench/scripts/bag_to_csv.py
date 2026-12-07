#!/usr/bin/env python3
"""bag -> gt.csv, tracker.csv, camera.csv (needs ROS: rosbag, tf2_ros, umap msgs).

  bag_to_csv.py run.bag --out-dir out/ [--tracks-topic /scot/tracks]
      [--gt-topic /pedsim_simulator/simulated_agents] [--world-frame odom] [--camera-frame base_link]

gt.csv      t,id,x,y,vx,vy        from AgentStates (Arena scene node: vx,vy = actual velocity of the scripted pose since 2026-11-08, planned velocity before; a
            gt_velocity_check (>0.2 m/s vs position differences) is stored in meta.json and warned on stderr)
tracker.csv t,track_id,mode_idx,weight,x0..x3,P0..P15,existence   t = sensor stamp; empty frames
            get one sentinel row (track_id=-1)
camera.csv  t,x,y,yaw             pose of --camera-frame in --world-frame at every tracks stamp;
            yaw must be the viewing direction, so use a frame whose x axis points forward
            (not an optical frame). GT is assumed to be in --world-frame (TO VERIFY: Arena frame).
Detections (D2 calibration; skipped if the topic is absent from the bag):
detections.csv     t,det_id,cx,cy,cz,x,y,z,width,height,thickness,u_min,u_max,v_min,v_max,img_w,img_h,box_from_2d
            from --boxes3d-topic
            (default /umap/3D_bounding_boxes). cx,cy,cz = centroid in the camera optical frame as
            published (the noise model is defined in these axes); x,y,z = same point in
            --world-frame via TF at the MESSAGE stamp (/tf + /tf_static of the bag). Empty frames
            get one sentinel row (det_id=-1). Frames whose TF lookup fails are skipped and counted.
            The image box columns come from --boxes2d-topic (default /umap/2D_bounding_boxes, index-aligned
            with the 3D list, box_from_2d=1); stamps without 2D boxes get a box reconstructed from the 3D box
            and the intrinsics of --camera-info-topic (box_from_2d=0), NaN if there are no intrinsics either.
            A 2D list that is not index-aligned with the 3D list is reported on stderr, counted in meta.json
            (n_det_frames_box_misaligned) and replaced by the reconstruction.
camera_optical.csv t,x,y,yaw,z,pitch   pose of the detections' optical frame at every detection stamp
            (yaw = heading of the optical z axis, i.e. the true viewing direction)
meta.json   fx,fy,cx,cy,width,height from --camera-info-topic (if given and present), image size
            from the boxes message, frame ids, counts. calibrate.py reads fx from here.
appearance.csv  t,det_id,valid,e0..  from --appearance-topic (default: off), AppearanceResult
Free-space evidence logs (plan 2026-11-21-freespace-evidence; each file only if its topic is in the bag, none is required):
tracks_debug.csv     from --tracks-debug-topic (default /scot/tracks_debug, Float64MultiArray): one row per track and frame, the column names come
            from layout.dim[1].label (comma list), data row-major; frames without tracks write nothing
freespace_stats.csv  t,mode,depth_ok,n_rays,n_vox_touched,n_ever_free_total,n_dets_classified,ms_classify,ms_integrate,ms_total
            from --freespace-stats-topic (default /scot/freespace_stats, Float64MultiArray), one row per frame
slots.csv            t,slot,id,x,y,radius,n_modes,prob0 per planner slot from --slots-topic (default /doa_obstacles_tmpc)
static_lethal.csv    t,x,y of the cells with value > 0 of --static-costmap-topic (default /scot_arena/static_costmap_3hz, OccupancyGrid, odom coordinates)
Refuses to write into an existing non-empty output dir.
"""
import argparse
import csv
import json
import os
import sys

import rosbag
import rospy
import tf2_ros

from scot_bench.io_csv import CAMERA_OPTICAL_HEADER, DET_HEADER, TRACKER_HEADER, gt_velocity_check
from scot_bench.ros_mapping import (FREESPACE_STATS_HEADER, SLOTS_HEADER, STATIC_LETHAL_HEADER, BoxMisalignment, agent_states_to_gt_rows,
                                    appearance_result_to_rows, boxes3d_to_det_rows, camera_optical_row, float64_matrix, freespace_stats_rows,
                                    obstacle_slots_to_rows, occupancy_lethal_rows, scot_tracks_to_rows, transform_to_rt, yaw_from_quaternion)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--tracks-topic", default="/scot/tracks")
    ap.add_argument("--gt-topic", default="/pedsim_simulator/simulated_agents")
    ap.add_argument("--world-frame", default="odom")
    ap.add_argument("--camera-frame", default="base_link")
    ap.add_argument("--boxes3d-topic", default="/umap/3D_bounding_boxes")
    ap.add_argument("--boxes2d-topic", default="/umap/2D_bounding_boxes",
                    help="BoundingBoxes2D topic for the image-box columns; empty = reconstruct from 3D boxes only")
    ap.add_argument("--camera-info-topic", default="", help="e.g. /d435/color/camera_info (for fx in meta.json)")
    ap.add_argument("--appearance-topic", default="", help="AppearanceResult topic; empty = skip")
    ap.add_argument("--tracks-debug-topic", default="/scot/tracks_debug", help="Float64MultiArray table; empty = skip")
    ap.add_argument("--freespace-stats-topic", default="/scot/freespace_stats", help="Float64MultiArray table; empty = skip")
    ap.add_argument("--slots-topic", default="/doa_obstacles_tmpc", help="planner obstacle slots (ObstacleArray); empty = skip")
    ap.add_argument("--static-costmap-topic", default="/scot_arena/static_costmap_3hz", help="static channel costmap (OccupancyGrid); empty = skip")
    a = ap.parse_args(argv)
    if os.path.isdir(a.out_dir) and os.listdir(a.out_dir):
        sys.exit("output dir %s exists and is not empty" % a.out_dir)
    os.makedirs(a.out_dir, exist_ok=True)

    buf = tf2_ros.Buffer(cache_time=rospy.Duration(1e6), debug=False)   # debug=True (the default) advertises a service: it would need a ROS master
    with rosbag.Bag(a.bag) as bag:
        for topic, msg, _ in bag.read_messages(topics=["/tf", "/tf_static"]):
            for tr in msg.transforms:
                (buf.set_transform_static if topic == "/tf_static" else buf.set_transform)(tr, "bag")
    gt_rows, trk_rows, cam_rows = [], [], []
    det_rows, opt_rows, app_rows = [], [], []
    meta = {"bag": os.path.basename(a.bag), "world_frame": a.world_frame, "boxes3d_topic": a.boxes3d_topic,
            "n_det_frames": 0, "n_det_frames_tf_failed": 0, "n_det_frames_bad_sizes": 0,
            "n_det_frames_box_from_2d": 0, "n_det_frames_box_from_3d": 0, "n_det_frames_box_misaligned": 0}
    # pre-pass: 2D boxes by stamp and the first camera_info (the 3D list may precede its 2D list in the bag)
    boxes2d_by_stamp, intrinsics = {}, None
    pre = [x for x in (a.boxes2d_topic, a.camera_info_topic) if x]
    if pre:
        with rosbag.Bag(a.bag) as bag:
            for topic, msg, _ in bag.read_messages(topics=pre):
                if topic == a.boxes2d_topic:
                    boxes2d_by_stamp[msg.header.stamp.to_sec()] = msg
                elif intrinsics is None:
                    k = msg.K
                    intrinsics = (k[0], k[4], k[2], k[5])
    topics = [a.tracks_topic, a.gt_topic, a.boxes3d_topic]
    topics += [x for x in (a.camera_info_topic, a.appearance_topic) if x]
    # free-space evidence logs: optional topics (read_messages yields nothing for a topic that is not in the bag); name -> (topic, rows, seen)
    fs_topics = {"tracks_debug": a.tracks_debug_topic, "freespace_stats": a.freespace_stats_topic, "slots": a.slots_topic,
                 "static_lethal": a.static_costmap_topic}
    fs_topics = {k: v for k, v in fs_topics.items() if v}
    fs_rows = {k: [] for k in fs_topics}
    fs_seen = {k: False for k in fs_topics}
    fs_names = {}                     # tracks_debug column names (layout label of the first frame that has tracks)
    fs_bad = {k: 0 for k in fs_topics}
    topics += list(fs_topics.values())
    fs_by_topic = {v: k for k, v in fs_topics.items()}
    with rosbag.Bag(a.bag) as bag:
        for topic, msg, _ in bag.read_messages(topics=topics):
            if topic in fs_by_topic and topic not in (a.boxes3d_topic, a.tracks_topic, a.gt_topic):
                kind = fs_by_topic[topic]
                fs_seen[kind] = True
                try:
                    if kind == "tracks_debug":
                        names, rows = float64_matrix(msg)
                        if names and "tracks_debug" not in fs_names:
                            fs_names["tracks_debug"] = names           # also from an empty frame: the file then has a header and no rows
                        elif names and names != fs_names["tracks_debug"]:
                            raise ValueError("column layout changed within the bag")
                        fs_rows[kind] += rows
                    elif kind == "freespace_stats":
                        fs_rows[kind] += freespace_stats_rows(msg)
                    elif kind == "slots":
                        fs_rows[kind] += obstacle_slots_to_rows(msg)
                    else:
                        fs_rows[kind] += occupancy_lethal_rows(msg)
                except Exception as e:       # a malformed frame of an optional log must not kill the conversion of the required files
                    fs_bad[kind] += 1
                    rospy.logwarn_once("%s: frame skipped (%s)" % (topic, e))
                continue
            if topic == a.boxes3d_topic:
                src = msg.header.frame_id or a.world_frame
                try:
                    tf = buf.lookup_transform(a.world_frame, src, msg.header.stamp)
                except Exception as e:  # tf2 exceptions: extrapolation / lookup
                    meta["n_det_frames_tf_failed"] += 1
                    rospy.logwarn_once("3D boxes TF lookup failed (%s); frame skipped" % e)
                    continue
                R, tr = transform_to_rt(tf)
                b2 = boxes2d_by_stamp.get(msg.header.stamp.to_sec())
                try:
                    rows = boxes3d_to_det_rows(msg, R, tr, b2, intrinsics)
                except BoxMisalignment as e:
                    meta["n_det_frames_box_misaligned"] += 1
                    print("WARNING: %s; box columns reconstructed from the 3D box" % e, file=sys.stderr)
                    rows = boxes3d_to_det_rows(msg, R, tr, None, intrinsics)
                    b2 = None
                meta["n_det_frames_box_from_2d" if b2 is not None else "n_det_frames_box_from_3d"] += 1
                if rows is None:
                    meta["n_det_frames_bad_sizes"] += 1
                    continue
                det_rows += rows
                opt_rows.append(camera_optical_row(msg.header.stamp.to_sec(), R, tr))
                meta["n_det_frames"] += 1
                meta["optical_frame"] = src
                meta["image_width"], meta["image_height"] = int(msg.image_width), int(msg.image_height)
                continue
            if a.camera_info_topic and topic == a.camera_info_topic:
                if "fx" not in meta:
                    k = msg.K
                    meta.update({"fx": k[0], "fy": k[4], "cx": k[2], "cy": k[5],
                                 "width": int(msg.width), "height": int(msg.height)})
                continue
            if a.appearance_topic and topic == a.appearance_topic:
                app_rows += appearance_result_to_rows(msg)
                continue
            if topic == a.gt_topic:
                gt_rows += agent_states_to_gt_rows(msg)
            else:
                trk_rows += scot_tracks_to_rows(msg)
                try:
                    tf = buf.lookup_transform(a.world_frame, a.camera_frame, msg.header.stamp)
                    p, q = tf.transform.translation, tf.transform.rotation
                    cam_rows.append((msg.header.stamp.to_sec(), p.x, p.y, yaw_from_quaternion(q)))
                except Exception as e:  # tf2 exceptions: extrapolation / lookup
                    rospy.logwarn_once("camera pose lookup failed (%s); frame skipped" % e)
    with open(os.path.join(a.out_dir, "gt.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "id", "x", "y", "vx", "vy"])
        w.writerows(sorted(gt_rows))
    chk = gt_velocity_check(gt_rows)      # do the vx,vy columns of gt.csv agree with the positions? (|dv| > 0.2 m/s)
    meta["gt_velocity_check"] = chk
    if chk["n_flagged"]:
        print("WARNING: gt.csv vx,vy disagree with the position differences (> %.1f m/s) at %d of %d samples (%.2f s, max %.2f m/s, per id %s): "
              "use position differences for GT speed" % (chk["tol"], chk["n_flagged"], chk["n_samples"], chk["flagged_s"], chk["max_err"], chk["per_id"]),
              file=sys.stderr)
    with open(os.path.join(a.out_dir, "tracker.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(TRACKER_HEADER)
        w.writerows(trk_rows)
    with open(os.path.join(a.out_dir, "camera.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "yaw"])
        w.writerows(cam_rows)
    if det_rows:
        with open(os.path.join(a.out_dir, "detections.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(DET_HEADER)
            w.writerows(det_rows)
        with open(os.path.join(a.out_dir, "camera_optical.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(CAMERA_OPTICAL_HEADER)
            w.writerows(opt_rows)
    else:
        print("no 3D boxes exported (topic %s absent or every TF lookup failed)" % a.boxes3d_topic)
    for kind, header in (("tracks_debug", fs_names.get("tracks_debug")), ("freespace_stats", FREESPACE_STATS_HEADER),
                         ("slots", SLOTS_HEADER), ("static_lethal", STATIC_LETHAL_HEADER)):
        if kind not in fs_seen or not fs_seen[kind]:
            continue
        if header is None:                   # topic present but no frame with a layout label (all malformed): no file, counted in meta
            meta[kind + "_frames_bad"] = fs_bad[kind]
            continue
        with open(os.path.join(a.out_dir, kind + ".csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(fs_rows[kind])
        meta[kind + "_rows"] = len(fs_rows[kind])
        if fs_bad[kind]:
            meta[kind + "_frames_bad"] = fs_bad[kind]
    with open(os.path.join(a.out_dir, "meta.json"), "w") as f:
        json.dump(meta, f, indent=1)
    if app_rows:
        dim = max(len(r) for r in app_rows) - 3
        with open(os.path.join(a.out_dir, "appearance.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "det_id", "valid"] + ["e%d" % i for i in range(dim)])
            w.writerows([r + [""] * (dim + 3 - len(r)) for r in app_rows])
    print("detection rows %d (frames %d, TF failed %d)" % (len(det_rows), meta["n_det_frames"],
                                                          meta["n_det_frames_tf_failed"]))
    print("gt rows %d, tracker rows %d, camera rows %d" % (len(gt_rows), len(trk_rows), len(cam_rows)))


if __name__ == "__main__":
    main()
