"""Message -> plain-data adapters, image decoding and derived series for the run debugger.

ROS-free: every function takes duck-typed message objects (attribute access only), so the same code
runs on real rosbag messages and on the synthetic ones in tests/test_debug_render.py.
Python 3.8 compatible.
"""
import io
import math
import struct
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

from .debug_geom import (Intrinsics, TfTree, greedy_assign, latest_index, mixture_moments, nees_2d,
                         nearest_index, yaw_of_quat)

# candidate topics per logical stream; the first one present in the bag wins. Order inside a role:
# v1 sim names, /dbg/* names written by run_avoidance_exp.sh --record-debug, then Arena-Rosnav (namespace /jackal or /scot_disc since 2026-11-07).
TOPIC_CANDIDATES = {
    "odom": ["/odom", "/jackal/odom", "/scot_disc/odom"],
    "goal": ["/move_base_simple/goal", "/scot_arena/goal"],
    "cmd_raw": ["/mpc/cmd_vel_raw"],
    "cmd": ["/cmd_vel", "/jackal/cmd_vel", "/scot_disc/cmd_vel"],
    "status": ["/mpc/status"],
    "perception_ok": ["/scot/perception_ok"],
    "safety_stop": ["/scot/safety_stop"],
    "tracker_ms": ["/scot/tracker_ms"],
    "tracks": ["/scot/tracks"],
    "tmpc": ["/doa_obstacles_tmpc"],
    "app_req": ["/scot/appearance_request"],
    "app_res": ["/scot/appearance_result"],
    "boxes2d": ["/umap/2D_bounding_boxes"],
    "boxes3d": ["/dbg/boxes3d", "/umap/3D_bounding_boxes"],
    "rgb": ["/dbg/rgb/compressed", "/d435/image_raw/compressed", "/dbg/rgb_raw", "/d435/image_raw",
            "/jackal/rgbd/rgb/image_raw/compressed", "/jackal/rgbd/rgb/image_raw",
            "/scot_disc/rgbd/rgb/image_raw/compressed", "/scot_disc/rgbd/rgb/image_raw"],
    "depth": ["/dbg/depth/compressedDepth", "/d435/depth/image_raw/compressedDepth", "/dbg/depth_raw",
              "/d435/depth/image_raw", "/jackal/rgbd/depth/cdepth/compressedDepth", "/jackal/rgbd/depth/image_raw",
              "/scot_disc/rgbd/depth/cdepth/compressedDepth", "/scot_disc/rgbd/depth/image_raw"],
    "camera_info": ["/d435/camera_info", "/d435/depth/camera_info", "/jackal/rgbd/rgb/camera_info",
                    "/jackal/rgbd/depth/camera_info", "/scot_disc/rgbd/rgb/camera_info", "/scot_disc/rgbd/depth/camera_info"],
    "gt": ["/pedsim_simulator/simulated_agents", "/obstacles"],
    "planned": ["/dbg/mpc_planner/planned_trajectory", "/mpc_planner/planned_trajectory"],
    "cand": ["/dbg/mpc_planner/optimized_trajectories", "/mpc_planner/guidance_constraints/optimized_trajectories"],
    "guid": ["/dbg/mpc_planner/guidance_trajectories", "/mpc_planner/guidance_planner/trajectories"],
    "free": ["/mpc_planner/free_space"],                    # DecompUtil free-space polygons per stage (static channel)
    "costmap": ["/scot_arena/static_costmap_3hz", "/static_costmap/costmap_node/costmap/costmap"],   # static channel grid
    "tf": ["/tf"],
    "tf_static": ["/tf_static"],
}


def resolve_topics(available: Iterable[str], overrides: Optional[Dict[str, str]] = None) -> Dict[str, Optional[str]]:
    """logical name -> topic present in the bag (None if the stream is missing)."""
    avail = set(available)
    out: Dict[str, Optional[str]] = {}
    for k, cands in TOPIC_CANDIDATES.items():
        if overrides and k in overrides:
            cands = [overrides[k]]
        out[k] = next((c for c in cands if c in avail), None)
    return out


# message types per role: used only to hint at unresolved roles ("these topics of the right type exist")
TOPIC_TYPES = {
    "odom": ("nav_msgs/Odometry",),
    "goal": ("geometry_msgs/PoseStamped",),
    "rgb": ("sensor_msgs/CompressedImage", "sensor_msgs/Image"),
    "depth": ("sensor_msgs/CompressedImage", "sensor_msgs/Image"),
    "camera_info": ("sensor_msgs/CameraInfo",),
    "gt": ("pedsim_msgs/AgentStates", "mpc_nav/ObstacleArray"),
    "tracks": ("umap/ScotTrackArray",),
    "boxes2d": ("umap/BoundingBoxes2D",),
    "tmpc": ("mpc_planner_msgs/ObstacleArray",),
}

# what a role feeds (printed when it is unresolved)
ROLE_NEEDED_BY = {
    "odom": "robot pose, run clock, BEV and time series",
    "rgb": "RGB panel and the frame clock",
    "depth": "depth panel",
    "camera_info": "projection of tracks into the images",
    "boxes2d": "detection boxes in the images",
    "boxes3d": "3-D detections in the BEV",
    "tracks": "tracks in images / BEV and the tracking time series",
    "gt": "ground-truth pedestrians, clearance, NEES",
    "tmpc": "predicted modes handed to the planner",
    "planned": "planner trajectory in the BEV",
    "cand": "T-MPC candidate trajectories",
    "guid": "guidance trajectories",
    "free": "decomp free-space polygons in the BEV",
    "costmap": "static-channel costmap cells in the BEV",
    "status": "MPC success / solve time",
    "cmd": "gated command in the velocity plot",
    "cmd_raw": "raw command in the velocity plot",
    "goal": "goal marker in the BEV",
    "tf": "camera pose (image overlays, 3-D detections)",
    "tf_static": "static camera mount",
}


def describe_missing(tmap: Dict[str, Optional[str]], available: Iterable[str], types: Optional[Dict[str, str]] = None,
                     only: Optional[Iterable[str]] = None) -> List[str]:
    """One line per unresolved role: what feeds on it, what was tried, same-type topics found in the bag."""
    avail = set(available)
    out = []
    for k, v in tmap.items():
        if v or (only is not None and k not in only):
            continue
        line = "role '%s' (%s): none of %s in the bag" % (k, ROLE_NEEDED_BY.get(k, "a layer"), TOPIC_CANDIDATES[k])
        if types and k in TOPIC_TYPES:
            alt = sorted(t for t in avail if types.get(t) in TOPIC_TYPES[k])
            if alt:
                line += "; same-type topics in the bag: %s (use --topic %s=<topic>)" % (alt[:6], k)
        out.append(line)
    return out


def stamp_sec(msg, t_bag: float) -> float:
    """header.stamp in seconds; the bag receive time if the message has no (or a zero) stamp."""
    try:
        s = msg.header.stamp.to_sec()
        if s > 0:
            return float(s)
    except AttributeError:
        pass
    return float(t_bag)


# ------------------------------------------------------------------ records
class TrackRec:
    __slots__ = ("id", "status", "mover", "existence", "radius", "z", "height", "episode_id", "ambiguity_mass",
                 "n_candidates", "appearance_margin", "weights", "xs", "Ps", "last_update")

    def mean(self) -> Tuple[np.ndarray, np.ndarray]:
        return mixture_moments(self.weights, self.xs, self.Ps)


class TracksFrame:
    def __init__(self, t: float, tracks: List[TrackRec]):
        self.t, self.tracks = t, tracks


def parse_tracks(msg, t_bag: float) -> TracksFrame:
    out = []
    for tr in msg.tracks:
        r = TrackRec()
        r.id, r.status, r.mover = int(tr.id), int(tr.status), bool(tr.mover)
        r.existence, r.radius, r.z, r.height = float(tr.existence), float(tr.radius), float(tr.z), float(tr.height)
        r.last_update = float(getattr(tr, "last_update", 0.0))
        r.episode_id = int(tr.episode_id)
        r.ambiguity_mass = float(tr.ambiguity_mass)
        r.n_candidates = int(tr.n_candidates)
        r.appearance_margin = float(tr.appearance_margin)
        modes = list(tr.modes)
        r.weights = np.array([m.weight for m in modes], float).reshape(-1)
        r.xs = np.array([list(m.x) for m in modes], float).reshape(-1, 4)
        r.Ps = np.array([list(m.P) for m in modes], float).reshape(-1, 4, 4)
        out.append(r)
    return TracksFrame(stamp_sec(msg, t_bag), out)


class TmpcMode:
    __slots__ = ("prob", "xy", "yaw", "major", "minor")


class TmpcObs:
    def __init__(self, id_, xy, modes):
        self.id, self.xy, self.modes = id_, xy, modes


class TmpcFrame:
    def __init__(self, t: float, obstacles: List[TmpcObs]):
        self.t, self.obstacles = t, obstacles


def parse_tmpc(msg, t_bag: float) -> TmpcFrame:
    obs = []
    for o in msg.obstacles:
        modes = []
        for g, p in zip(o.gaussians, o.probabilities):
            m = TmpcMode()
            m.prob = float(p)
            poses = [ps.pose for ps in g.mean.poses]
            m.xy = np.array([[q.position.x, q.position.y] for q in poses], float).reshape(-1, 2)
            m.yaw = np.array([yaw_of_quat(q.orientation.x, q.orientation.y, q.orientation.z, q.orientation.w)
                              for q in poses], float)
            m.major = np.array(list(g.major_semiaxis), float)
            m.minor = np.array(list(g.minor_semiaxis), float)
            modes.append(m)
        obs.append(TmpcObs(int(o.id), np.array([o.pose.position.x, o.pose.position.y], float), modes))
    return TmpcFrame(stamp_sec(msg, t_bag), obs)


class GtFrame:
    def __init__(self, t, ids, pos, vel, radius):
        self.t = t
        self.ids = np.asarray(ids, int)
        self.pos = np.asarray(pos, float).reshape(-1, 2)
        self.vel = np.asarray(vel, float).reshape(-1, 2)
        self.radius = np.asarray(radius, float)


def parse_gt(msg, t_bag: float, default_radius: float = 0.3) -> GtFrame:
    """pedsim_msgs/AgentStates (agent_states[].id, pose.position, twist.linear) or
    mpc_nav/ObstacleArray (obstacles[].id, position, velocity, radius)."""
    t = stamp_sec(msg, t_bag)
    if hasattr(msg, "agent_states"):
        ag = list(msg.agent_states)
        from .ros_mapping import agent_id_to_int   # Arena: AgentState.id is a string (actor name)
        return GtFrame(t, [agent_id_to_int(a.id) for a in ag], [[a.pose.position.x, a.pose.position.y] for a in ag],
                       [[a.twist.linear.x, a.twist.linear.y] for a in ag], [default_radius] * len(ag))
    ob = list(msg.obstacles)
    return GtFrame(t, [o.id for o in ob], [[o.position.x, o.position.y] for o in ob],
                   [[o.velocity.x, o.velocity.y] for o in ob],
                   [float(o.radius) if getattr(o, "radius", 0) else default_radius for o in ob])


class GtSet:
    """GT trajectories per id; at(t) linearly interpolates between bracketing samples (max_gap)."""

    def __init__(self, frames: Sequence[GtFrame], max_gap: float = 0.5):
        self.max_gap = max_gap
        per: Dict[int, list] = {}
        for f in frames:
            for k, i in enumerate(f.ids):
                per.setdefault(int(i), []).append((f.t, f.pos[k, 0], f.pos[k, 1], f.vel[k, 0], f.vel[k, 1], f.radius[k]))
        self.tr = {i: np.array(sorted(v, key=lambda r: r[0])) for i, v in per.items()}

    @property
    def ids(self):
        return sorted(self.tr)

    def at(self, t: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        ids, pos, vel, rad = [], [], [], []
        for i, a in self.tr.items():
            if t < a[0, 0] - self.max_gap or t > a[-1, 0] + self.max_gap:
                continue
            j = np.searchsorted(a[:, 0], t)
            if 0 < j < len(a):
                if a[j, 0] - a[j - 1, 0] > self.max_gap:
                    continue
                w = (t - a[j - 1, 0]) / max(a[j, 0] - a[j - 1, 0], 1e-9)
                row = (1 - w) * a[j - 1] + w * a[j]
            else:
                row = a[0] if j == 0 else a[-1]
            ids.append(i)
            pos.append(row[1:3])
            vel.append(row[3:5])
            rad.append(row[5])
        return (np.array(ids, int), np.array(pos, float).reshape(-1, 2), np.array(vel, float).reshape(-1, 2),
                np.array(rad, float))


class MarkerFrame:
    def __init__(self, t: float, lines: List[Tuple[np.ndarray, Tuple[float, float, float, float]]]):
        self.t, self.lines = t, lines


def parse_markers(msg, t_bag: float, join_tol: float = 1e-6) -> MarkerFrame:
    """MarkerArray -> polylines. LINE_STRIP -> one polyline; LINE_LIST segments are chained while
    segment k ends where k+1 starts and the colour is equal (ros_tools writes one 2-point LINE_LIST
    marker per segment, so a trajectory is a run of contiguous segments)."""
    lines: List[Tuple[np.ndarray, Tuple[float, float, float, float]]] = []
    cur: List[List[float]] = []
    cur_col = None

    def flush():
        nonlocal cur, cur_col
        if len(cur) >= 2:
            lines.append((np.array(cur, float), cur_col))
        cur, cur_col = [], None

    t = stamp_sec(msg, t_bag)
    for mk in msg.markers:
        if getattr(mk, "action", 0) != 0:
            continue
        col = (float(mk.color.r), float(mk.color.g), float(mk.color.b), float(mk.color.a))
        pts = [[p.x, p.y] for p in mk.points]
        if mk.type == 4:                       # LINE_STRIP
            flush()
            cur, cur_col = pts, col
            flush()
        elif mk.type == 5:                     # LINE_LIST
            for k in range(0, len(pts) - 1, 2):
                a, b = pts[k], pts[k + 1]
                if cur and cur_col == col and abs(cur[-1][0] - a[0]) < join_tol and abs(cur[-1][1] - a[1]) < join_tol:
                    cur.append(b)
                else:
                    flush()
                    cur, cur_col = [a, b], col
    flush()
    return MarkerFrame(t, lines)


# ------------------------------------------------------------------ images
def _pil():
    from PIL import Image  # matplotlib depends on pillow, so it is there whenever the renderer runs
    return Image


def decode_rgb(fmt: str, data: bytes) -> np.ndarray:
    """sensor_msgs/CompressedImage data (jpeg / png) -> uint8 HxWx3 RGB."""
    return np.asarray(_pil().open(io.BytesIO(bytes(data))).convert("RGB"))


def decode_depth_compressed(fmt: str, data: bytes) -> np.ndarray:
    """CompressedImage of compressed_depth_image_transport -> float32 metres (NaN = no return).
    format is '32FC1; compressedDepth png' / '16UC1; compressedDepth png'; the payload is a
    12-byte ConfigHeader (int32 format, float32 depthQuantA, float32 depthQuantB) + PNG."""
    data = bytes(data)
    png = _pil().open(io.BytesIO(data[12:]))
    arr = np.asarray(png).astype(np.float32)
    if fmt.strip().startswith("16UC1"):
        out = arr * 1e-3
        out[arr == 0] = np.nan
        return out
    _, qa, qb = struct.unpack("<iff", data[:12])
    with np.errstate(divide="ignore", invalid="ignore"):
        out = qa / (arr - qb)
    out[arr == 0] = np.nan
    return out


def decode_raw_image(msg) -> np.ndarray:
    """sensor_msgs/Image -> uint8 RGB (rgb8/bgr8/mono8) or float32 metres (32FC1 / 16UC1 in mm)."""
    h, w, enc = int(msg.height), int(msg.width), msg.encoding
    buf = bytes(msg.data)
    if enc == "32FC1":
        a = np.frombuffer(buf, dtype=">f4" if msg.is_bigendian else "<f4").reshape(h, -1)[:, :w].astype(np.float32)
        return a
    if enc == "16UC1":
        a = np.frombuffer(buf, dtype=">u2" if msg.is_bigendian else "<u2").reshape(h, -1)[:, :w].astype(np.float32)
        a[a == 0] = np.nan
        return a * 1e-3
    if enc in ("rgb8", "bgr8"):
        a = np.frombuffer(buf, np.uint8).reshape(h, -1)[:, :w * 3].reshape(h, w, 3)
        return a[:, :, ::-1].copy() if enc == "bgr8" else a.copy()
    if enc in ("mono8", "8UC1"):
        a = np.frombuffer(buf, np.uint8).reshape(h, -1)[:, :w]
        return np.repeat(a[:, :, None], 3, axis=2)
    raise ValueError("unsupported image encoding %r" % enc)


def pack_jpeg(rgb: np.ndarray, quality: int = 88) -> bytes:
    b = io.BytesIO()
    _pil().fromarray(rgb).save(b, format="JPEG", quality=quality)
    return b.getvalue()


def pack_depth_mm_png(depth_m: np.ndarray) -> bytes:
    mm = np.nan_to_num(depth_m, nan=0.0, posinf=0.0, neginf=0.0) * 1000.0
    b = io.BytesIO()
    _pil().fromarray(np.clip(mm, 0, 65535).astype(np.uint16)).save(b, format="PNG")
    return b.getvalue()


def unpack_depth_mm_png(data: bytes) -> np.ndarray:
    a = np.asarray(_pil().open(io.BytesIO(data))).astype(np.float32)
    out = a * 1e-3
    out[a == 0] = np.nan
    return out


class ImageRec:
    """One stored camera frame: kind 'rgb'|'depth', payload as compact bytes (jpeg or mm-png)."""

    def __init__(self, t: float, kind: str, payload: bytes, fmt: str):
        self.t, self.kind, self.payload, self.fmt = t, kind, payload, fmt

    def decode(self) -> np.ndarray:
        if self.kind == "rgb":
            return decode_rgb(self.fmt, self.payload)
        if self.fmt == "mmpng":
            return unpack_depth_mm_png(self.payload)
        return decode_depth_compressed(self.fmt, self.payload)


def image_from_msg(kind: str, msg, t_bag: float) -> ImageRec:
    """Compressed messages are kept as-is (small); raw messages are re-packed to JPEG / mm-PNG so that
    a few hundred frames fit in memory."""
    t = stamp_sec(msg, t_bag)
    if hasattr(msg, "format"):
        return ImageRec(t, kind, bytes(msg.data), msg.format)
    a = decode_raw_image(msg)
    if kind == "rgb":
        return ImageRec(t, kind, pack_jpeg(a), "jpeg")
    return ImageRec(t, kind, pack_depth_mm_png(a), "mmpng")


def depth_to_rgb(depth_m: np.ndarray, vmax: float = 8.0) -> np.ndarray:
    """float metres -> uint8 RGB via a turbo-like colormap (matplotlib); NaN / 0 -> black."""
    import matplotlib
    cmap = matplotlib.colormaps["turbo"] if hasattr(matplotlib, "colormaps") else matplotlib.cm.get_cmap("turbo")
    d = np.asarray(depth_m, np.float32)
    with np.errstate(invalid="ignore"):
        bad = ~np.isfinite(d) | (d <= 0)
    rgb = (cmap(np.clip(np.nan_to_num(d, nan=0.0) / vmax, 0, 1))[:, :, :3] * 255).astype(np.uint8)
    rgb[bad] = 0
    return rgb


# ------------------------------------------------------------------ run container
class Series:
    """Append-only (t, values...) series."""

    def __init__(self):
        self.t: List[float] = []
        self.v: List = []

    def add(self, t, v):
        self.t.append(float(t))
        self.v.append(v)

    def arr(self):
        c = getattr(self, "_c", None)
        if c is not None and c[0] == len(self.t):
            return c[1], c[2]
        o = np.argsort(self.t, kind="stable") if self.t else []
        t = np.asarray(self.t, float)[o] if len(self.t) else np.zeros(0)
        v = np.asarray(self.v, float)[o] if len(self.v) else np.zeros(0)
        self._c = (len(self.t), t, v)
        return t, v


class RunData:
    """Everything the renderer needs, loaded from one pass over the non-image topics."""

    def __init__(self):
        self.topics: Dict[str, Optional[str]] = {}
        self.odom = Series()                # v = (x, y, yaw, v, w)
        self.goal: Optional[Tuple[float, float, float]] = None
        self.cmd_raw, self.cmd = Series(), Series()      # v = (v, w)
        self.status = Series()              # v = (solve_ms, success, cost)
        self.perception_ok, self.safety_stop = Series(), Series()
        self.tracker_ms = Series()
        self.tracks: List[TracksFrame] = []
        self.tmpc: List[TmpcFrame] = []
        self.gt_frames: List[GtFrame] = []
        self.gt: Optional[GtSet] = None
        self.boxes2d: List[tuple] = []      # (t, ids, x, y, w, h, image_w, image_h)
        self.boxes3d: List[tuple] = []      # (t, frame_id, xyz (N,3), ids)
        self.app_req: List[tuple] = []      # (t, det_ids, x, y, w, h, reason)
        self.app_res: List[tuple] = []      # (t, det_ids, valid)
        self.planned: List[MarkerFrame] = []
        self.cand: List[MarkerFrame] = []
        self.guid: List[MarkerFrame] = []
        self.free: List[MarkerFrame] = []
        self.costmap: List[tuple] = []      # (t, lethal cell centres (n,2) in the grid frame)
        self.tf = TfTree()
        self.K: Optional[Intrinsics] = None
        self.cam_frame: str = "d435_color_optical_frame"
        self._cam_frame_rank = 99           # source of cam_frame: 0 boxes3d, 1 boxes2d, 2 camera_info, 99 default
        self.world_frame: str = "odom"      # frame of the odom poses (= BEV frame): /odom header.frame_id
        self.image_stamps: Dict[str, List[float]] = {"rgb": [], "depth": []}
        self.t_start: float = 0.0
        self.t_end: float = 0.0
        self.notes: List[str] = []

    # --------------------------------------------------------------- feeding
    def feed(self, key: str, msg, t_bag: float):
        """Consume one non-image message of logical stream `key`."""
        if key == "odom":
            fid = str(getattr(getattr(msg, "header", None), "frame_id", "") or "").lstrip("/")
            if fid:
                self.world_frame = fid
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            self.odom.add(stamp_sec(msg, t_bag), (p.x, p.y, yaw_of_quat(q.x, q.y, q.z, q.w),
                                                  msg.twist.twist.linear.x, msg.twist.twist.angular.z))
        elif key == "goal":
            if self.goal is None:
                p, q = msg.pose.position, msg.pose.orientation
                self.goal = (p.x, p.y, yaw_of_quat(q.x, q.y, q.z, q.w))
        elif key in ("cmd_raw", "cmd"):
            getattr(self, key).add(t_bag, (msg.linear.x, msg.angular.z))
        elif key == "status":
            self.status.add(stamp_sec(msg, t_bag), (msg.solve_time_ms, float(msg.success), msg.cost))
        elif key in ("perception_ok", "safety_stop"):
            getattr(self, key).add(t_bag, float(bool(msg.data)))
        elif key == "tracker_ms":
            self.tracker_ms.add(t_bag, float(msg.data))
        elif key == "tracks":
            self.tracks.append(parse_tracks(msg, t_bag))
        elif key == "tmpc":
            self.tmpc.append(parse_tmpc(msg, t_bag))
        elif key == "gt":
            self.gt_frames.append(parse_gt(msg, t_bag))
        elif key == "boxes2d":
            self._set_cam_frame(msg, 1)
            self.boxes2d.append((stamp_sec(msg, t_bag), list(msg.box_ids), np.array(msg.x, float), np.array(msg.y, float),
                                 np.array(msg.width, float), np.array(msg.height, float),
                                 int(msg.image_width), int(msg.image_height)))
        elif key == "boxes3d":
            n = len(msg.box_ids)
            xyz = np.stack([np.array(msg.x[:n], float), np.array(msg.y[:n], float), np.array(msg.z[:n], float)], axis=1) \
                if n else np.zeros((0, 3))
            self.boxes3d.append((stamp_sec(msg, t_bag), msg.header.frame_id, xyz, list(msg.box_ids)))
            self._set_cam_frame(msg, 0)
        elif key == "app_req":
            self.app_req.append((stamp_sec(msg, t_bag), list(msg.det_ids), np.array(msg.box_x, float), np.array(msg.box_y, float),
                                 np.array(msg.box_w, float), np.array(msg.box_h, float), list(msg.reason)))
        elif key == "app_res":
            self.app_res.append((stamp_sec(msg, t_bag), list(msg.det_ids), [bool(v) for v in msg.valid]))
        elif key in ("planned", "cand", "guid", "free"):
            getattr(self, key).append(parse_markers(msg, t_bag))
        elif key == "costmap":
            i = msg.info
            d = np.asarray(msg.data, dtype=np.int16).reshape(i.height, i.width)
            jj, ii = np.nonzero(d >= 50)
            xy = np.stack([i.origin.position.x + (ii + 0.5) * i.resolution, i.origin.position.y + (jj + 0.5) * i.resolution], axis=1)
            self.costmap.append((t_bag, xy))
        elif key in ("tf", "tf_static"):
            for tr in msg.transforms:
                tl, ro = tr.transform.translation, tr.transform.rotation
                self.tf.add(tr.header.frame_id, tr.child_frame_id, stamp_sec(tr, t_bag), (tl.x, tl.y, tl.z),
                            (ro.x, ro.y, ro.z, ro.w), static=(key == "tf_static"))
        elif key == "camera_info":
            self._set_cam_frame(msg, 2)
            if self.K is None:
                self.K = Intrinsics.from_camera_info(msg)

    def _set_cam_frame(self, msg, rank: int):
        """optical frame of the camera: the frame the detections are expressed in beats camera_info's."""
        fid = str(getattr(getattr(msg, "header", None), "frame_id", "") or "").lstrip("/")
        if fid and rank < self._cam_frame_rank:
            self.cam_frame, self._cam_frame_rank = fid, rank

    def finalize(self):
        self.tf.finalize()
        for name in ("tracks", "tmpc"):
            getattr(self, name).sort(key=lambda f: f.t)
        for name in ("planned", "cand", "guid", "free"):
            getattr(self, name).sort(key=lambda f: f.t)
        self.costmap.sort(key=lambda r: r[0])
        self.boxes2d.sort(key=lambda r: r[0])
        self.boxes3d.sort(key=lambda r: r[0])
        self.app_req.sort(key=lambda r: r[0])
        self.app_res.sort(key=lambda r: r[0])
        if self.gt_frames:
            self.gt = GtSet(sorted(self.gt_frames, key=lambda f: f.t))
        ts = []
        for s in (self.odom, self.cmd, self.cmd_raw):
            if s.t:
                ts += [min(s.t), max(s.t)]
        ts += [f.t for f in self.tracks[:1] + self.tracks[-1:]]
        ts += [f.t for f in self.tmpc[:1] + self.tmpc[-1:]]
        if self.odom.t:                     # run start = first odometry sample
            self.t_start = min(self.odom.t)
            self.t_end = max(ts) if ts else self.t_start
        elif ts:
            self.t_start, self.t_end = min(ts), max(ts)
        # planner / GT / track messages are drawn as published: say so if their frame is not the odom frame
        for f in ("map", "world"):
            if f == self.world_frame or f not in self.tf.frames():
                continue
            T = self.tf.lookup(self.world_frame, f, self.t_start)
            if T is not None and (np.abs(T[:3, 3]).max() > 0.01 or abs(T[0, 0] - 1.0) > 1e-3):
                self.notes.append("WARNING: %s -> %s is not identity (offset %.2f, %.2f m): layers published in %s "
                                  "are drawn untransformed" % (self.world_frame, f, T[0, 3], T[1, 3], f))
        if self.K is None and self.boxes2d:
            self.notes.append("no camera_info in bag: using fx=554.38 (sim default) for projection")
            b = self.boxes2d[0]
            self.K = Intrinsics(554.3827, 554.3827, b[6] / 2.0 - 0.5, b[7] / 2.0 - 0.5, b[6], b[7])

    # --------------------------------------------------------------- queries
    def robot_at(self, t: float) -> Optional[Tuple[float, float, float, float, float]]:
        ts, v = self.odom.arr()
        if len(ts) == 0:
            return None
        return tuple(float(np.interp(t, ts, v[:, k])) if k != 2 else _interp_angle(ts, v[:, 2], t) for k in range(5))

    def tf_cam(self, t: float, world: Optional[str] = None) -> Optional[np.ndarray]:
        """T_world_cam (p_world = T p_cam) of the optical frame at time t (world = the odom frame)."""
        return self.tf.lookup(world or self.world_frame, self.cam_frame, t)

    def tracks_at(self, t: float, max_age: float = 0.5) -> Optional[TracksFrame]:
        i = latest_index([f.t for f in self.tracks], t, max_age)
        return None if i is None else self.tracks[i]

    def ts_index(self, name: str):
        """cached sorted time arrays of the record lists (used for repeated lookups)."""
        cache = self.__dict__.setdefault("_ts_cache", {})
        if name not in cache:
            seq = getattr(self, name)
            cache[name] = [r.t if hasattr(r, "t") else r[0] for r in seq]
        return cache[name]

    def latest(self, name: str, t: float, max_age: Optional[float] = None):
        i = latest_index(self.ts_index(name), t, max_age)
        return None if i is None else getattr(self, name)[i]


def _interp_angle(ts, ang, t):
    return float(np.angle(np.interp(t, ts, np.cos(ang)) + 1j * np.interp(t, ts, np.sin(ang))))


# ------------------------------------------------------------------ derived series
def min_clearance_series(run: RunData, robot_radius: float, step: float = 0.1) -> Tuple[np.ndarray, np.ndarray]:
    """min over GT agents of (centre distance - agent radius - robot radius), sampled every `step` s."""
    ts, v = run.odom.arr()
    if run.gt is None or len(ts) == 0:
        return np.zeros(0), np.zeros(0)
    tt = np.arange(ts[0], ts[-1], step)
    out = []
    for t in tt:
        r = run.robot_at(t)
        ids, pos, _, rad = run.gt.at(t)
        if r is None or len(ids) == 0:
            out.append(np.nan)
            continue
        out.append(float(np.min(np.hypot(pos[:, 0] - r[0], pos[:, 1] - r[1]) - rad - robot_radius)))
    return tt, np.array(out)


def associate_tracks_to_gt(run: RunData, gate: float = 1.0, sticky_factor: float = 1.5):
    """Per tracks frame: match each track (moment-matched position) to a GT agent. Previous track->GT
    pairs are kept while the distance stays below gate*sticky_factor; the rest are matched greedily
    (nearest first, within `gate` metres). Returns {track_id: (t[], err[], nees[], gt_id[])}."""
    out: Dict[int, Tuple[list, list, list, list]] = {}
    if run.gt is None:
        return {}
    sticky: Dict[int, int] = {}
    for fr in run.tracks:
        ids, gpos, _, _ = run.gt.at(fr.t)
        if len(ids) == 0 or not fr.tracks:
            continue
        mus, Ps = [], []
        for tr in fr.tracks:
            m, P = tr.mean()
            mus.append(m[:2])
            Ps.append(P[:2, :2])
        mus = np.array(mus)
        pairs: Dict[int, int] = {}
        used = set()
        for k, tr in enumerate(fr.tracks):                      # sticky pairs first
            g = sticky.get(tr.id)
            if g is not None and g in ids and g not in used:
                j = int(np.where(ids == g)[0][0])
                if np.linalg.norm(mus[k] - gpos[j]) <= gate * sticky_factor:
                    pairs[k] = j
                    used.add(g)
        rows = [k for k in range(len(fr.tracks)) if k not in pairs]
        cols = [j for j in range(len(ids)) if int(ids[j]) not in used]
        if rows and cols:
            D = np.linalg.norm(mus[rows][:, None, :] - gpos[cols][None, :, :], axis=2)
            for a, b in greedy_assign(D, gate):
                pairs[rows[a]] = cols[b]
        for k, j in pairs.items():
            tr = fr.tracks[k]
            sticky[tr.id] = int(ids[j])
            e = mus[k] - gpos[j]
            rec = out.setdefault(tr.id, ([], [], [], []))
            rec[0].append(fr.t)
            rec[1].append(float(np.linalg.norm(e)))
            rec[2].append(nees_2d(e, Ps[k]))
            rec[3].append(int(ids[j]))
    return {k: tuple(np.asarray(x) for x in v) for k, v in out.items()}


def track_series(run: RunData):
    """Per-track ambiguity mass, existence, and per-frame #tracks / #modes."""
    amb: Dict[int, Tuple[list, list]] = {}
    exi: Dict[int, Tuple[list, list]] = {}
    nt, nm, tt = [], [], []
    for fr in run.tracks:
        tt.append(fr.t)
        nt.append(len(fr.tracks))
        nm.append(sum(len(t.weights) for t in fr.tracks))
        for tr in fr.tracks:
            a = amb.setdefault(tr.id, ([], []))
            a[0].append(fr.t)
            a[1].append(tr.ambiguity_mass)
            e = exi.setdefault(tr.id, ([], []))
            e[0].append(fr.t)
            e[1].append(tr.existence)
    return ({k: (np.asarray(a), np.asarray(b)) for k, (a, b) in amb.items()},
            {k: (np.asarray(a), np.asarray(b)) for k, (a, b) in exi.items()},
            np.asarray(tt), np.asarray(nt), np.asarray(nm))
