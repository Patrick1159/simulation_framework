"""Orchestration of the run debugger, independent of rosbag: a `source` object supplies the messages.

source interface (scripts/render_run.py implements it on top of rosbag, tests/test_debug_render.py on
top of an in-memory list):
    topics()                              -> set of topic names present
    iter_messages(topics)                 -> yields (topic, msg, t_bag) for non-image topics, deserialised
    iter_image_stamps(topic)              -> yields header stamps [s] of every message on an image topic
    iter_images(topic, stamps)            -> yields (msg, t_bag) of the messages whose stamp (rounded to
                                             1e-6 s) is in `stamps`
    topic_types()                         -> optional, {topic: msg type}; only used to hint at unresolved roles
"""
import sys
import time
from typing import Dict, List, Optional, Sequence

import numpy as np

from .debug_data import ImageRec, RunData, describe_missing, image_from_msg, resolve_topics
from .debug_geom import nearest_index, select_frame_times
from .debug_panels import DebugRenderer, RenderOpts, VideoSink

_NON_IMAGE = ("odom", "goal", "cmd_raw", "cmd", "status", "perception_ok", "safety_stop", "tracker_ms", "tracks",
              "tmpc", "app_req", "app_res", "boxes2d", "boxes3d", "camera_info", "gt", "planned", "cand", "guid", "free", "costmap",
              "tf", "tf_static")


# roles each panel is built from; an unresolved ESSENTIAL role leaves the panel (nearly) empty
PANEL_ROLES = {
    "rgb": ["rgb", "camera_info", "boxes2d", "tracks", "tf", "tf_static", "app_req"],
    "depth": ["depth", "camera_info", "boxes2d", "tracks", "tf", "tf_static"],
    "bev": ["odom", "gt", "tracks", "tmpc", "planned", "cand", "free", "costmap", "goal", "boxes3d", "tf", "tf_static"],
    "ts": ["odom", "status", "cmd", "cmd_raw", "tracks", "gt", "tracker_ms", "perception_ok", "safety_stop"],
}
PANEL_ESSENTIAL = {"rgb": ["rgb"], "depth": ["depth"], "bev": ["odom"], "ts": ["odom"]}


def check_roles(tmap, available, panels, types=None):
    """(lines, essential): one line per unresolved role of the requested panels (what was tried, what it
    feeds, same-type topics in the bag), and the subset of lines whose role is essential for its panel."""
    want = []
    for p in panels:
        want += [r for r in PANEL_ROLES.get(p, []) if r not in want]
    lines = describe_missing(tmap, available, types, only=want)
    ess = {r for p in panels for r in PANEL_ESSENTIAL.get(p, [])}
    return lines, [l for l in lines if l.split("'")[1] in ess]


def stamp_key(t: float) -> int:
    return int(round(t * 1e6))


def load_run(source, overrides: Optional[Dict[str, str]] = None, panels: Sequence[str] = ("rgb", "depth", "bev", "ts")):
    tmap = resolve_topics(source.topics(), overrides)
    run = RunData()
    run.topics = tmap
    keys = {tmap[k]: k for k in _NON_IMAGE if tmap[k]}
    for topic, msg, t_bag in source.iter_messages(sorted(keys)):
        run.feed(keys[topic], msg, t_bag)
    for kind in ("rgb", "depth"):
        if tmap[kind]:
            run.image_stamps[kind] = sorted(source.iter_image_stamps(tmap[kind]))
    run.finalize()
    return run, tmap


def render_run(source, out_path: str, panels: Sequence[str] = ("rgb", "depth", "bev", "ts"), fps: float = 10.0,
               t0: float = 0.0, t1: Optional[float] = None, opts: Optional[RenderOpts] = None,
               size=(1920, 1080), encoder: str = "auto", overrides: Optional[Dict[str, str]] = None,
               max_frames: int = 0, log=None) -> dict:
    """t0 / t1 are seconds since the first /odom message (run start). Returns a summary dict."""
    log = log or (lambda s: print("[render_run] " + s, file=sys.stderr))
    opts = opts or RenderOpts()
    run, tmap = load_run(source, overrides, panels)
    if run.t_end <= run.t_start:
        raise RuntimeError("bag has no usable messages (t_start=%.3f t_end=%.3f)" % (run.t_start, run.t_end))
    a0 = run.t_start + t0
    a1 = run.t_start + t1 if t1 is not None else run.t_end
    cam = run.image_stamps["rgb"] or run.image_stamps["depth"]
    times = select_frame_times(cam, a0, a1, fps)
    if max_frames and len(times) > max_frames:
        times = times[:max_frames]
    if len(times) == 0:
        raise RuntimeError("no frames in [%.2f, %.2f] s" % (t0, a1 - run.t_start))
    log("topics: " + ", ".join("%s=%s" % (k, v) for k, v in tmap.items() if v))
    log("missing: " + ", ".join(k for k, v in tmap.items() if not v))
    types = source.topic_types() if hasattr(source, "topic_types") else None
    role_lines, essential = check_roles(tmap, source.topics(), panels, types)
    for l in role_lines:
        log(("ERROR " if l in essential else "WARNING ") + l)
    log("%d frames, run %.1f s, rendering %.1f..%.1f s" % (len(times), run.t_end - run.t_start, t0, a1 - run.t_start))

    # which camera messages do the frames use?
    need: Dict[str, List[Optional[float]]] = {}
    for kind in ("rgb", "depth"):
        st = run.image_stamps[kind]
        need[kind] = []
        for t in times:
            j = nearest_index(st, t, 0.1) if st else None
            need[kind].append(None if j is None else st[j])
    images: Dict[tuple, ImageRec] = {}
    for kind in ("rgb", "depth"):
        if kind not in panels or not tmap[kind]:
            continue
        keys = {stamp_key(s) for s in need[kind] if s is not None}
        for msg, t_bag in source.iter_images(tmap[kind], keys):
            rec = image_from_msg(kind, msg, t_bag)
            images[(kind, stamp_key(rec.t))] = rec

    ren = DebugRenderer(run, panels, opts, a0, a1, size=size, n_frames=len(times))
    sink = VideoSink(out_path, fps, size, encoder)
    t_start = time.time()
    try:
        for i, t in enumerate(times):
            rr = need["rgb"][i]
            dd = need["depth"][i]
            frame = ren.render(float(t),
                               images.get(("rgb", stamp_key(rr))) if rr is not None else None,
                               images.get(("depth", stamp_key(dd))) if dd is not None else None, index=i)
            sink.write(frame)
            if i % 50 == 49:
                log("frame %d/%d  (%.1f s/frame)" % (i + 1, len(times), (time.time() - t_start) / (i + 1)))
    finally:
        desc = sink.close()
    log("wrote " + desc)
    return {"frames": len(times), "out": desc, "missing_topics": [k for k, v in tmap.items() if not v],
            "missing_layers": ren.missing,
            "missing_roles": role_lines, "missing_essential": essential, "notes": run.notes,
            "world_frame": run.world_frame, "cam_frame": run.cam_frame, "topics": tmap, "encoder": sink.kind, "t_start": run.t_start}
