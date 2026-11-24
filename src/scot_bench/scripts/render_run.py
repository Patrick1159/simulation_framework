#!/usr/bin/env python3
"""Render one closed-loop run into a synchronised debug video (needs ROS: rosbag; Python 3.8).

  python3 render_run.py --run-dir <run_dir>                  # reads <run_dir>/raw.bag -> <run_dir>/debug.mp4
  python3 render_run.py --bag x.bag --out x.mp4 --t0 20 --t1 35 --fps 10 --panels bev,ts

Panels (--panels, comma list of rgb,depth,bev,ts; default all):
  rgb    camera image + umap 2-D boxes + projected /scot/tracks (id, existence, mover, episode) + appearance requests
  depth  depth colour map + the same boxes
  bev    odom-frame bird's-eye view: robot, executed path, planner trajectory (+ T-MPC candidates), GT, tracks
         (velocity arrows, 1-sigma solid / 1-eps dashed position ellipses, modes with weights, episodes),
         the predicted modes handed to the planner (/doa_obstacles_tmpc) with per-step ellipses
  ts     time series: cmd v/w raw vs gated, perception_ok / safety_stop / MPC success, min clearance to GT,
         ambiguity mass + #modes, tracker_ms + MPC solve time, per-track position error and NEES vs GT
Topic names: each stream is looked up under v1 names (/odom, /d435/...), the /dbg/* names of --record-debug and the
Arena-Rosnav names (/scot_disc/odom, /scot_disc/rgbd/..., /scot_arena/goal; /jackal/... for old bags); the first one in the bag wins (--topic KEY=TOPIC
overrides). Odometry / camera frames come from the bag (header.frame_id, TF). With --run-dir, scene.yaml supplies the
occluder polygons (+ arena.offset: world = local + offset) and the goal if the bag has none.
Works on bags recorded WITHOUT run_avoidance_exp.sh --record-debug: missing streams are skipped, listed at the bottom
of every frame and printed to the console as ERROR (essential: rgb/depth/odom) or WARNING lines; --strict exits 2. Frames sit on the camera stamps (thinned to --fps); without images they sit on
a regular grid. --t0/--t1 are seconds since the first /odom message.

Encoder: ffmpeg (libx264 > libopenh264 > mpeg4) if on PATH, else cv2 mp4v, else a PNG sequence.
Dependencies besides rosbag: numpy, matplotlib, pillow (and optionally ffmpeg or cv2).
"""
import argparse
import json
import os
import struct
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, "..", "src"))   # works without sourcing devel/

from scot_bench.debug_panels import RenderOpts  # noqa: E402
from scot_bench.debug_render import render_run  # noqa: E402

OCCLUSION_DEFAULT = (0.0, 1.5, 0.6, 0.2)   # dync_obs.launch scene 5 defaults: occ_x, occ_y, occ_length, occ_thickness


class RosbagSource:
    def __init__(self, path):
        import rosbag
        self.rosbag = rosbag
        try:
            self.bag = rosbag.Bag(path)
        except rosbag.bag.ROSBagUnindexedException:
            sys.exit("%s is not indexed; run: rosbag reindex %s" % (path, path))

    def topics(self):
        return set(self.bag.get_type_and_topic_info()[1].keys())

    def topic_types(self):
        return {t: v.msg_type for t, v in self.bag.get_type_and_topic_info()[1].items()}

    def iter_messages(self, topics):
        for topic, msg, t in self.bag.read_messages(topics=list(topics)):
            yield topic, msg, t.to_sec()

    @staticmethod
    def _stamp(data, t):
        secs, nsecs = struct.unpack_from("<II", data, 4)      # Header: seq, stamp.secs, stamp.nsecs
        s = float(secs) + float(nsecs) / 1e9
        return s if s > 0 else t.to_sec()

    def iter_image_stamps(self, topic):
        for _, (_, data, _, _, _), t in self.bag.read_messages(topics=[topic], raw=True):
            yield self._stamp(data, t)

    def iter_images(self, topic, stamps):
        for _, (_, data, _, _, pytype), t in self.bag.read_messages(topics=[topic], raw=True):
            if int(round(self._stamp(data, t) * 1e6)) in stamps:
                msg = pytype()
                msg.deserialize(data)
                yield msg, t.to_sec()


def load_scene(run_dir):
    """<run_dir>/scene.yaml (scene generator output) -> (occluder polygons [(N,2)] in the world frame,
    goal (x, y) in the world frame or None, offset). world = local + arena.offset for Arena-Rosnav runs
    (the odom frame is identity to map there, checked from /tf by the renderer); no offset key -> 0."""
    path = os.path.join(run_dir or "", "scene.yaml")
    if not run_dir or not os.path.exists(path):
        return [], None, (0.0, 0.0)
    try:
        import yaml
    except ImportError:
        print("WARNING: PyYAML missing, scene.yaml (occluders / goal) ignored", file=sys.stderr)
        return [], None, (0.0, 0.0)
    sc = yaml.safe_load(open(path)) or {}
    off = tuple(float(v) for v in ((sc.get("arena") or {}).get("offset") or (0.0, 0.0)))
    polys = [[(float(x) + off[0], float(y) + off[1]) for x, y in o["polygon"]] for o in sc.get("occluders") or []
             if o.get("polygon")]
    goal = (sc.get("robot") or {}).get("goal")
    goal = (float(goal[0]) + off[0], float(goal[1]) + off[1]) if goal else None
    return polys, goal, off


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run-dir", help="run directory containing raw.bag; output goes to <run-dir>/debug.mp4")
    ap.add_argument("--bag", help="bag file (instead of --run-dir)")
    ap.add_argument("--out", help="output mp4 (default <run-dir>/debug.mp4 or <bag>.debug.mp4)")
    ap.add_argument("--t0", type=float, default=0.0, help="start [s since first /odom]")
    ap.add_argument("--t1", type=float, default=None, help="end [s since first /odom] (default: end of run)")
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--panels", default="rgb,depth,bev,ts")
    ap.add_argument("--size", default="1920x1080", help="WxH of the video (even numbers)")
    ap.add_argument("--encoder", default="auto", choices=["auto", "ffmpeg", "cv2", "png"])
    ap.add_argument("--still", type=float, default=None, help="render a single PNG at this time [s] instead of a video")
    ap.add_argument("--max-frames", type=int, default=0)
    ap.add_argument("--eps", type=float, default=0.05, help="risk budget: outer ellipse = (1-eps) region")
    ap.add_argument("--robot-radius", type=float, default=0.25)
    ap.add_argument("--bev", choices=["fixed", "robot"], default="fixed")
    ap.add_argument("--bev-range", type=float, default=6.0, help="half extent [m] of the robot-centred view")
    ap.add_argument("--pred-every", type=int, default=3, help="draw every n-th predicted-step ellipse")
    ap.add_argument("--depth-vmax", type=float, default=8.0)
    ap.add_argument("--occluder", action="append", default=[], metavar="CX,CY,SX,SY",
                    help="static occluder rectangle (repeatable); default: scene 5 box if the path contains 'occlusion'")
    ap.add_argument("--gt-topic", help="override the GT topic (default: pedsim simulated_agents, else /obstacles)")
    ap.add_argument("--strict", action="store_true",
                    help="exit with status 2 if a requested panel has no essential stream (rgb / depth / odometry); "
                         "default: render the rest and list every unresolved role as ERROR / WARNING")
    ap.add_argument("--topic", action="append", default=[], metavar="KEY=TOPIC",
                    help="override a stream, e.g. rgb=/d435/image_raw/compressed (keys: see debug_data.TOPIC_CANDIDATES)")
    a = ap.parse_args(argv)

    if bool(a.run_dir) == bool(a.bag):
        ap.error("give exactly one of --run-dir / --bag")
    bag = a.bag
    if a.run_dir:
        for cand in ("raw.bag", "raw.bag.active"):
            if os.path.exists(os.path.join(a.run_dir, cand)):
                bag = os.path.join(a.run_dir, cand)
                break
        else:
            sys.exit("no raw.bag in %s" % a.run_dir)
    out = a.out or (os.path.join(a.run_dir, "debug.mp4") if a.run_dir else os.path.splitext(bag)[0] + ".debug.mp4")
    ref = os.path.abspath(a.run_dir or bag)

    occ = [tuple(float(v) for v in s.split(",")) for s in a.occluder]
    if not occ and a.run_dir and os.path.exists(os.path.join(a.run_dir, "occluders.json")):
        occ = [tuple(r) for r in json.load(open(os.path.join(a.run_dir, "occluders.json")))]
    for o in occ:
        if len(o) != 4:
            ap.error("--occluder needs 4 numbers")
    scene_polys, scene_goal, scene_off = load_scene(a.run_dir)
    if scene_polys and not occ:           # scene.yaml polygons win over the v1 scene-5 default
        print("scene.yaml: %d occluder polygons, offset %s" % (len(scene_polys), scene_off), file=sys.stderr)
    elif not occ and "occlusion" in ref.split(os.sep):
        occ = [OCCLUSION_DEFAULT]

    w, h = (int(v) for v in a.size.lower().split("x"))
    panels = [p.strip() for p in a.panels.split(",") if p.strip()]
    bad = [p for p in panels if p not in ("rgb", "depth", "bev", "ts")]
    if bad:
        ap.error("unknown panel(s) %s" % bad)
    over = dict(kv.split("=", 1) for kv in a.topic)
    if a.gt_topic:
        over["gt"] = a.gt_topic
    opts = RenderOpts(eps=a.eps, robot_radius=a.robot_radius, bev_mode=a.bev, bev_range=a.bev_range,
                      pred_every=a.pred_every, depth_vmax=a.depth_vmax, occluders=occ,
                      occluder_polys=[np.array(p, float) for p in scene_polys] if not occ else [],
                      goal_fallback=scene_goal,
                      title=os.path.relpath(ref) if len(ref) < 90 else "..." + ref[-85:])
    enc, t0, max_frames = a.encoder, a.t0, a.max_frames
    if a.still is not None:
        enc, t0, max_frames = "png", a.still, 1
        out = os.path.splitext(out)[0] + ".png"
    src = RosbagSource(bag)
    res = render_run(src, out, panels=panels, fps=a.fps, t0=t0, t1=a.t1, opts=opts, size=(w - w % 2, h - h % 2),
                     encoder=enc, overrides=over, max_frames=max_frames)
    print(res["out"])
    print("frames: world=%s camera=%s" % (res["world_frame"], res["cam_frame"]))
    for l in res["missing_roles"]:
        print(("ERROR " if l in res["missing_essential"] else "WARNING ") + l)
    if res["missing_layers"]:
        print("skipped (not in bag): " + "; ".join(res["missing_layers"]))
    if res["missing_essential"]:
        print("ERROR: %d essential stream(s) missing, the panel(s) above are empty" % len(res["missing_essential"]))
        if a.strict:
            sys.exit(2)


if __name__ == "__main__":
    main()
