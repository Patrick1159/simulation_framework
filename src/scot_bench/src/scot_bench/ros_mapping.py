"""ROS message <-> plain-Python mappings. Importable without ROS: message modules are imported
inside the functions. Every field name below that touches pedsim_msgs is TO VERIFY ON ARENA
(the Arena fork of pedsim_ros may differ from the upstream definition used here)."""
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .io_csv import empty_frame_row, tracker_row


def agent_id_to_int(name) -> int:
    """Arena's AgentState.id is a STRING (actor model name). Scripted pedestrians are named
    ``ped<id>`` (or just ``<id>``) and map back to their scenario id; any other name (pedsim
    background agents such as ``Doctor_1``) maps to a stable id >= 1000000."""
    import re
    import zlib
    s = str(name)
    m = re.fullmatch(r"(?:ped_?)?(\d+)", s)
    if m:
        return int(m.group(1))
    return 1000000 + zlib.crc32(s.encode()) % 1000000


def make_agent_states_msg(stamp, frame_id: str, agents: Sequence[dict]):
    """THE one place that maps scripted agents onto pedsim_msgs/AgentStates.

    agents: dicts with id, x, y, vx, vy, yaw (+ optional type, social_state).
    TO VERIFY ON ARENA (against pedsim_msgs/msg/AgentState.msg of the running image):
      AgentStates: header, agent_states[]
      AgentState : header, id (uint64), type (string), social_state (string),
                   pose (geometry_msgs/Pose), twist (geometry_msgs/Twist), forces (AgentForce)
      - whether PedsimGazeboActorPlugin matches `id` to the actor model name/index,
      - the expected header.frame_id,
      - whether `type`/`social_state` strings are consulted (e.g. to pick the animation).
    """
    from pedsim_msgs.msg import AgentState, AgentStates  # type: ignore

    msg = AgentStates()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    for a in agents:
        s = AgentState()
        s.header.stamp = stamp
        s.header.frame_id = frame_id
        s.id = str(a.get("name", a["id"]))  # Arena: id is a string = actor model name (VERIFIED on Arena)
        if hasattr(s, "type"):
            s.type = a.get("type", "adult")
        if hasattr(s, "social_state"):
            s.social_state = a.get("social_state", "walking")
        s.pose.position.x = float(a["x"])
        s.pose.position.y = float(a["y"])
        s.pose.orientation.z = math.sin(a["yaw"] / 2.0)
        s.pose.orientation.w = math.cos(a["yaw"] / 2.0)
        s.twist.linear.x = float(a["vx"])
        s.twist.linear.y = float(a["vy"])
        msg.agent_states.append(s)
    return msg


def agent_states_to_gt_rows(msg) -> List[tuple]:
    """pedsim_msgs/AgentStates -> [(t, id, x, y, vx, vy)] (same field names as above; TO VERIFY)."""
    t = msg.header.stamp.to_sec()
    return [(t, agent_id_to_int(s.id), s.pose.position.x, s.pose.position.y, s.twist.linear.x, s.twist.linear.y)
            for s in msg.agent_states]


def scot_tracks_to_rows(msg) -> List[list]:
    """frontend_msgs/ScotTrackArray -> tracker.csv rows (one per mode; sentinel row if no tracks).
    t is the sensor stamp (header.stamp), never the bag receive time."""
    t = msg.header.stamp.to_sec()
    rows = []
    for tr in msg.tracks:
        for k, m in enumerate(tr.modes):
            rows.append(tracker_row(t, tr.id, k, m.weight, list(m.x), list(m.P), tr.existence))
    return rows or [empty_frame_row(t)]


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# ---------------------------------------------------------------- detections (D2 calibration)
def quat_to_matrix(q) -> np.ndarray:
    """geometry_msgs/Quaternion (x, y, z, w) -> 3x3 rotation matrix (normalised)."""
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def transform_to_rt(tf) -> Tuple[np.ndarray, np.ndarray]:
    """geometry_msgs/TransformStamped (lookup_transform(world, cam)) -> (R_world_cam, t_world_cam)."""
    tr = tf.transform.translation
    return quat_to_matrix(tf.transform.rotation), np.array([tr.x, tr.y, tr.z], float)


class BoxMisalignment(ValueError):
    """The 2D and 3D box lists of one stamp are not index-aligned."""


def box_px_from_3d(cx, cy, cz, width, height, thickness, fx, fy, px, py):
    """Image box (u_min, u_max, v_min, v_max) [px] of a published 3D box, inverting
    umap::boxGeometryFromUVBox: the published centroid is the front-face centre pushed half a
    view-ray thickness back, so  u_c = px + fx cx/cz,  k = |(cx, cy, cz)|/cz,
    d_front = cz - thickness/(2k),  u_width = width fx / d_front,  v_height = height fy / d_front
    (exact unless the 0.1 m minimum width / height clamp of the detector was active)."""
    if not (cz > 0 and math.isfinite(cx + cy + cz + width + height + thickness)):
        return (float("nan"),) * 4
    k = math.sqrt(1.0 + (cx / cz) ** 2 + (cy / cz) ** 2)
    d_front = cz - thickness / (2.0 * k)
    if not d_front > 1e-6:
        return (float("nan"),) * 4
    uc, vc = px + fx * cx / cz, py + fy * cy / cz
    uw, vh = width * fx / d_front, height * fy / d_front
    return (uc - uw / 2.0, uc + uw / 2.0, vc - vh / 2.0, vc + vh / 2.0)


def boxes3d_to_det_rows(msg, R_world_cam, t_world_cam, boxes2d=None, intrinsics=None) -> Optional[List[list]]:
    """umap/BoundingBoxes3D -> detections.csv rows (io_csv.DET_HEADER); [t, -1, NaN...] if empty.

    The centroid (x, y, z) is in the camera optical frame (msg.header.frame_id); it is kept as
    cx,cy,cz and transformed with p_world = R p_cam + t (TF at the message stamp, looked up by the
    caller).  Returns None for a frame with inconsistent array sizes (the tracker drops those too).

    Image box columns: from `boxes2d` (umap/BoundingBoxes2D of the same stamp) when given, which must
    be index-aligned with the 3D list (same length, same box_ids) or BoxMisalignment is raised;
    else reconstructed from the 3D box with `intrinsics` = (fx, fy, cx, cy); else NaN.
    """
    t = msg.header.stamp.to_sec()
    n = len(msg.box_ids)
    if any(len(a) < n for a in (msg.x, msg.y, msg.z, msg.width, msg.height, msg.thickness)):
        return None
    if boxes2d is not None:
        ok = (len(boxes2d.box_ids) == n and all(len(a) >= n for a in (boxes2d.x, boxes2d.y, boxes2d.width, boxes2d.height))
              and all(int(boxes2d.box_ids[i]) == int(msg.box_ids[i]) for i in range(n)))
        if not ok:
            raise BoxMisalignment("2D/3D box lists differ at stamp %.3f (%d 2D vs %d 3D boxes)" % (t, len(boxes2d.box_ids), n))
    nan = float("nan")
    iw, ih = int(msg.image_width), int(msg.image_height)
    R = np.asarray(R_world_cam, float)
    tt = np.asarray(t_world_cam, float)
    rows = []
    for i in range(n):
        pc = np.array([msg.x[i], msg.y[i], msg.z[i]], float)
        pw = R @ pc + tt
        if boxes2d is not None:
            x0, y0 = float(boxes2d.x[i]), float(boxes2d.y[i])
            box = [x0, x0 + float(boxes2d.width[i]), y0, y0 + float(boxes2d.height[i]),
                   int(boxes2d.image_width) or iw, int(boxes2d.image_height) or ih, 1]
        elif intrinsics is not None:
            fx, fy, px, py = intrinsics
            box = list(box_px_from_3d(pc[0], pc[1], pc[2], msg.width[i], msg.height[i], msg.thickness[i], fx, fy, px, py)) + [iw, ih, 0]
        else:
            box = [nan, nan, nan, nan, iw, ih, nan]
        rows.append([t, int(msg.box_ids[i])] + [float(v) for v in pc] + [float(v) for v in pw]
                    + [float(msg.width[i]), float(msg.height[i]), float(msg.thickness[i])] + box)
    return rows or [[t, -1] + [nan] * 9 + [nan] * 4 + [iw, ih, nan]]


def camera_optical_row(t: float, R_world_cam, t_world_cam) -> list:
    """Row of camera_optical.csv: position, yaw and pitch of the optical z axis (column 2 of R)."""
    R = np.asarray(R_world_cam, float)
    ax = R[:, 2]
    return [float(t), float(t_world_cam[0]), float(t_world_cam[1]), math.atan2(ax[1], ax[0]),
            float(t_world_cam[2]), math.asin(max(-1.0, min(1.0, ax[2])))]


APPEARANCE_PREFIX = ["t", "det_id", "valid"]


def appearance_result_to_rows(msg) -> List[list]:
    """umap/AppearanceResult -> rows [t, det_id, valid, e0, e1, ...] (one per detection)."""
    t = msg.header.stamp.to_sec()
    rows = []
    for i, d in enumerate(msg.det_ids):
        valid = bool(msg.valid[i]) if i < len(msg.valid) else False
        emb = list(msg.embeddings[i].data) if i < len(msg.embeddings) else []
        rows.append([t, int(d), int(valid)] + [float(v) for v in emb])
    return rows


# ---- free-space evidence logs (plan 2026-11-21-freespace-evidence 3.3 / 3.5); additive, plain-Python decoders of std_msgs / nav_msgs / mpc_planner_msgs

FREESPACE_STATS_HEADER = ["t", "mode", "depth_ok", "n_rays", "n_vox_touched", "n_ever_free_total", "n_dets_classified",
                          "ms_classify", "ms_integrate", "ms_total"]
SLOTS_HEADER = ["t", "slot", "id", "x", "y", "radius", "n_modes", "prob0"]
STATIC_LETHAL_HEADER = ["t", "x", "y"]


def float64_matrix(msg) -> Tuple[List[str], List[List[float]]]:
    """(column names, rows) of a std_msgs/Float64MultiArray published as a table: layout.dim[0].size = rows, layout.dim[1].size = columns,
    layout.dim[1].label = comma list of the column names (empty label -> c0, c1, ...), data row-major (row r, column c = data[r * cols + c]).
    An empty frame (no dim, or dim[0].size == 0) gives (names, []). A data length that is not rows * cols raises ValueError."""
    dims = list(msg.layout.dim)
    data = list(msg.data)
    if len(dims) < 2:
        if not data:
            return [], []
        raise ValueError("Float64MultiArray with data but %d layout dims (need 2: rows, cols)" % len(dims))
    n, cols = int(dims[0].size), int(dims[1].size)
    label = str(dims[1].label)
    names = [s.strip() for s in label.split(",")] if "," in label else []
    if names and len(names) != cols:
        raise ValueError("column label has %d names, dim[1].size = %d" % (len(names), cols))
    if not names:
        names = ["c%d" % i for i in range(cols)]
    if n == 0:
        return names, []
    if len(data) != n * cols:
        raise ValueError("data length %d != %d rows x %d cols" % (len(data), n, cols))
    return names, [[float(v) for v in data[r * cols:(r + 1) * cols]] for r in range(n)]


def obstacle_slots_to_rows(msg) -> List[list]:
    """mpc_planner_msgs/ObstacleArray (/doa_obstacles_tmpc) -> t,slot,id,x,y,radius,n_modes,prob0 per slot (slot = index in the message,
    the planner's slot order; t = header stamp; radius 0 = planner config radius / bag older than 2026-11-21; prob0 NaN without a mode)."""
    t = msg.header.stamp.to_sec()
    rows = []
    for k, o in enumerate(msg.obstacles):
        probs = list(getattr(o, "probabilities", []))
        rows.append([t, k, int(o.id), float(o.pose.position.x), float(o.pose.position.y), float(getattr(o, "radius", 0.0)),
                     len(getattr(o, "gaussians", [])), float(probs[0]) if probs else float("nan")])
    return rows


def occupancy_lethal_rows(msg) -> List[list]:
    """nav_msgs/OccupancyGrid -> [t, x, y] of every cell with value > 0 (the static costmap has FREE 0 / LETHAL 100), x,y = cell centre in the
    grid's frame (odom for /scot_arena/static_costmap_3hz), same decoding as arena_metrics.lethal_xy."""
    t = msg.header.stamp.to_sec()
    w, res = int(msg.info.width), float(msg.info.resolution)
    ox, oy = float(msg.info.origin.position.x), float(msg.info.origin.position.y)
    idx = np.nonzero(np.asarray(msg.data) > 0)[0]
    r, c = np.divmod(idx, w)
    return [[t, ox + (cc + 0.5) * res, oy + (rr + 0.5) * res] for rr, cc in zip(r.tolist(), c.tolist())]


def freespace_stats_rows(msg) -> List[list]:
    """/scot/freespace_stats (Float64MultiArray, 10 values per frame, FREESPACE_STATS_HEADER) -> rows. Accepts the table layout of tracks_debug
    (dim[0] rows x dim[1] = 10 cols) and a flat 1-D array of 10 (or k * 10) values."""
    n = len(FREESPACE_STATS_HEADER)
    data = [float(v) for v in msg.data]
    if len(msg.layout.dim) >= 2:
        _, rows = float64_matrix(msg)
        if rows and len(rows[0]) != n:
            raise ValueError("freespace_stats has %d columns, expected %d" % (len(rows[0]), n))
        return rows
    if len(data) % n:
        raise ValueError("freespace_stats data length %d is not a multiple of %d" % (len(data), n))
    return [data[i:i + n] for i in range(0, len(data), n)]
