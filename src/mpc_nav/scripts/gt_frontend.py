#!/usr/bin/env python3
"""Oracle (camera-limited) front end (closed-loop harness condition `--frontend gt`).

Name in logs and reports: "oracle (camera-limited)" (node param ~frontend_name). It publishes the simulator's pedestrian states as
frontend_msgs/ScotTrackArray on /frontend/tracks, with the SAME interface as the live DODT / FAPP front ends (see harness/arena/scot_arena.launch),
so that scot_to_tmpc.py (deterministic export) turns it into the planner's obstacle message exactly as for every other front end. Exact identity and
state where the camera can see the pedestrian; nothing the camera cannot see, except a short constant-velocity coast.

* Input: /pedsim_simulator/simulated_agents (pedsim_msgs/AgentStates, published by arena_scene_node.py at 50 Hz of sim
  time: pose AND the actual velocity of the scripted trajectory in twist.linear). Agent ids `ped<N>` -> track id N.
* Timing: one output per depth frame (subscribed to the depth camera_info, same stamp as the image). header.stamp = the
  frame stamp, states = the pedestrian states AT that stamp: position AND velocity linearly interpolated between the two bracketing agent
  messages (the old version took the velocity of the preceding sample, a lag of up to one sample interval); constant-velocity extrapolation from
  the newest message when the frame is newer than every message.
* Visibility (oracle_visibility, ROS-free, unit tested): a pedestrian is a disc of its scene radius r (agent_radii) on the floor plane. It is
  visible iff (1) some part of the disc lies inside the depth camera's horizontal FOV (|bearing| <= atan(W / (2 fx)) = 43.5 deg here) and (2)
  at least one of N_RAYS = 7 sample rays is unobstructed and returns inside the depth range [min_depth, max_depth] = [0.3, 7.0] m (axial depth z
  of the hit point). The rays leave the camera at 7 bearings evenly spaced over the part of the disc's angular extent
  [bearing of the centre +- asin(r / d)] that lies inside the FOV, both ends included, and end at the first point where the ray hits the
  disc (the visible arc). A ray is blocked by (a) the known static world, sampled every 0.025 m along the ray up to 0.05 m before the hit
  (walls and racks of the map plus the clutter that occludes, see below; known_static.py raster, the same source as the A* reference path), (b)
  any other pedestrian's disc (segment - disc intersection). Reasons logged: fov (no part of the disc inside the FOV), depth (inside the FOV, but
  every ray hit is outside [min_depth, max_depth], or the camera is inside the disc), occluded (some rays in range, all blocked), visible.
  Occluding clutter: rows of clutter.csv with occludes = 1 (tall, pole, scene occluders) plus the map. Low / mid clutter (h < 1 m, below the
  1.7 m body) does not hide a standing pedestrian from a camera at 0.55 m (the study's `occludes` flag; ~clutter_occludes: flag | all, `all` =
  known_static.KnownStatic exactly).
* While visible: status CONFIRMED, exact id, position and velocity at the frame stamp. When it stops being visible the pedestrian is kept for
  UNMATCHED_PUBLISH_TIMEOUT = 0.5 s (SCOT v1.1 arena_v11.yaml tracker_node and rematch_node, rosbag_v11_real.yaml rematch_node; the coarse node
  of the real-robot yaml has 0.7) with status COASTING (2) and the constant-velocity extrapolation of its last visible state, then it is
  dropped. A pedestrian that was never visible is never exported. A pedestrian that re-enters view is CONFIRMED again at once.
* Output per track: id, status, mover true, existence 1.0 (also while coasting), radius = the agent's disc radius from the scene yaml
  (~scene; see agent_radii: person = PedSpec.radius, default 0.25 m; non-person agent = 0.5 * hypot(size x, size y), the enclosing
  circle of its footprint; ids missing from the scene get ~radius, default 0.25), last_update = stamp of the last visible frame, episode_id -1, ONE
  mode with weight 1, state (x, y, vx, vy) in odom and an all-zero covariance. An empty array is published when nobody is exported
  ("observed, nothing tracked").
* Static map: ~static_map_dir (or the static decay gate's) set but not loadable = the node logs fatal and exits (the run then fails perception-ready); empty = warning,
  pedestrians-only occlusion.
* Log: <run dir>/oracle_visibility.csv, one row per pedestrian per frame (t, id, GT x y vx vy, camera distance, bearing, visible,
  reason, geom_reason, exported, status, n_rays, n_clear, t_since_visible); <run dir>/oracle_params.json (name, definition, parameters).

The geometry (visibility, occlusion, coasting, interpolation, id parsing) is ROS-free and unit tested (test/test_gt_frontend.py,
test/test_oracle_frontend.py); rospy and the message packages are imported inside run().
"""
import math
import re
from collections import deque

import numpy as np

AGENT_ID_RE = re.compile(r"^ped(\d+)$")


def agent_track_id(name):
    """`ped12` -> 12; any other agent name (Arena's own pedsim agents) -> None (not a scripted pedestrian)."""
    m = AGENT_ID_RE.match(str(name))
    return int(m.group(1)) if m else None


def agent_radii(scene):
    """{track id: disc radius [m]} from a scene dict (the scene yaml, scot_bench PedSpec fields). Person (kind absent or 'person'):
    its `radius` (default 0.25). Non-person agent (kind robot / cart / box / ...): the enclosing circle of its horizontal footprint,
    0.5 * hypot(size x, size y), from `size`; the yaml `radius` is NOT used for it. A non-person without a size gets its `radius`
    (else 0.25)."""
    out = {}
    for p in (scene or {}).get("pedestrians", []) or []:
        i = int(p["id"])
        kind = str(p.get("kind", "person") or "person")
        size = p.get("size")
        if kind != "person" and size is not None and len(size) >= 2:
            out[i] = 0.5 * math.hypot(float(size[0]), float(size[1]))
        else:
            out[i] = float(p.get("radius", 0.25))
    return out


def half_fov(fx, width):
    """Horizontal half field of view [rad] of a pinhole camera: atan(W / (2 fx))."""
    return math.atan2(0.5 * float(width), float(fx))


def quat_to_R(qx, qy, qz, qw):
    """Rotation matrix of a unit quaternion (normalised here)."""
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n == 0.0:
        return np.eye(3)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def to_camera(p_world, R_cw, t_cw):
    """Point(s) from the world/odom frame into the camera optical frame: p_cam = R_cw p_world + t_cw
    (R_cw, t_cw = transform returned by tf lookup_transform(camera_frame, odom_frame, stamp))."""
    return np.asarray(R_cw, float) @ np.asarray(p_world, float) + np.asarray(t_cw, float)


def in_view(p_cam, fx, width, min_depth=0.3, max_depth=7.0):
    """True iff the point (camera OPTICAL frame: x right, y down, z forward) has axial depth z in [min_depth, max_depth]
    and lies inside the horizontal field of view, |atan2(x, z)| <= atan(W / (2 fx)). Height (y) is not gated: the
    pedestrian is tall and the camera is level, only the horizontal FOV and the depth are specified."""
    x, z = float(p_cam[0]), float(p_cam[2])
    if not (min_depth <= z <= max_depth):
        return False
    return abs(math.atan2(x, z)) <= half_fov(fx, width) + 1e-12


def state_at(samples, t, max_extrapolation=0.25):
    """States of all agents at time t from time-ordered samples [(stamp, {id: (x, y, vx, vy)}), ...].

    Between two samples: linear interpolation of the position AND of the velocity (the velocity at the frame stamp; the old rule took
    the earlier sample's velocity, which lags by up to one sample interval, 0.02 s of the 50 Hz agent topic, and by more when the scene node
    publishes slower). t after the newest sample: constant-velocity
    extrapolation from it, at most max_extrapolation s (else None: stale input). t before the oldest sample: None.
    Agents missing from either bracketing sample are dropped. Returns {id: (x, y, vx, vy)} or None."""
    if not samples or t < samples[0][0] - 1e-9:
        return None
    if t >= samples[-1][0]:
        ts, d = samples[-1]
        dt = t - ts
        if dt > max_extrapolation:
            return None
        return {i: (x + vx * dt, y + vy * dt, vx, vy) for i, (x, y, vx, vy) in d.items()}
    lo = 0
    for k in range(len(samples) - 1):
        if samples[k][0] <= t <= samples[k + 1][0]:
            lo = k
            break
    (t0, a), (t1, b) = samples[lo], samples[lo + 1]
    s = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
    out = {}
    for i, (x0, y0, vx0, vy0) in a.items():
        if i in b:
            x1, y1, vx1, vy1 = b[i]
            out[i] = (x0 + s * (x1 - x0), y0 + s * (y1 - y0), vx0 + s * (vx1 - vx0), vy0 + s * (vy1 - vy0))
    return out


def visible_tracks(states, R_cw, t_cw, fx, width, min_depth=0.3, max_depth=7.0):
    """[(id, x, y, vx, vy)] sorted by id, of the agents whose centre is in view (see in_view). Only the horizontal geometry is gated
    (level camera), so the centre is taken in the z = 0 plane and its height does not matter."""
    out = []
    for i in sorted(states):
        x, y, vx, vy = states[i]
        pc = to_camera([x, y, 0.0], R_cw, t_cw)
        if in_view(pc, fx, width, min_depth, max_depth):
            out.append((i, x, y, vx, vy))
    return out


# --------------------------------------------------------------------------------------------------------------------------------------
# Oracle (camera-limited): disc visibility with occlusion, coasting
# --------------------------------------------------------------------------------------------------------------------------------------
ORACLE_NAME = "oracle (camera-limited)"
UNMATCHED_PUBLISH_TIMEOUT = 0.5     # s, SCOT v1.1 arena_v11.yaml (tracker_node and rematch_node), rosbag_v11_real.yaml (rematch_node)
N_RAYS = 7
RAY_STEP = 0.025                    # m, spacing of the static-map lookups along a ray (map resolution 0.05 m)
RAY_END_GAP = 0.05                  # m, a static-map ray stops this far before the disc (a pedestrian next to a wall is not hidden by the wall it touches)
STATUS_CONFIRMED, STATUS_COASTING = 1, 2    # frontend_msgs/ScotTrack.msg
REASONS = ("visible", "fov", "depth", "occluded", "coasting")


def camera_plane(R_cw, t_cw):
    """(camera position xy in odom, forward unit vector xy, right unit vector xy, camera z) from the optical frame's lookup_transform(optical, odom)
    (p_cam = R_cw p_odom + t_cw). Forward = optical z axis, right = optical x axis, projected on the floor plane."""
    R_cw = np.asarray(R_cw, float)
    R_wc = R_cw.T
    c = -R_wc @ np.asarray(t_cw, float)
    f, r = R_wc[:2, 2].copy(), R_wc[:2, 0].copy()
    f /= max(np.hypot(*f), 1e-12)
    r /= max(np.hypot(*r), 1e-12)
    return c[:2], f, r, float(c[2])


def segment_hits_disc(a, b, centre, radius):
    """True iff the segment a-b (2D points) comes within `radius` of `centre`."""
    a, b, c = np.asarray(a, float), np.asarray(b, float), np.asarray(centre, float)
    ab = b - a
    L2 = float(ab @ ab)
    s = 0.0 if L2 <= 0.0 else min(1.0, max(0.0, float((c - a) @ ab) / L2))
    return float(np.hypot(*(a + s * ab - c))) <= radius


def sample_rays(cam_xy, fwd, right, centre, radius, fx, width, min_depth=0.3, max_depth=7.0, n_rays=N_RAYS):
    """Sample rays to the visible arc of one pedestrian disc. Returns (reason, hits): reason 'fov' (no part of the disc inside the horizontal FOV),
    'depth' (the camera is inside the disc, or every sample hit is outside [min_depth, max_depth] axial depth), or None; hits = [hit point xy]
    of the sample rays that return inside the depth range (can be empty). Rays: n_rays bearings evenly spaced (both ends included) over
    [bearing of the centre -+ asin(r / d)] intersected with the FOV [-half_fov, +half_fov]; each ray ends at its first hit on the disc."""
    cam_xy = np.asarray(cam_xy, float)
    d_vec = np.asarray(centre, float) - cam_xy
    d = float(np.hypot(*d_vec))
    if d <= radius:
        return "depth", []
    z_c, x_c = float(d_vec @ fwd), float(d_vec @ right)
    a = math.atan2(x_c, z_c)
    beta = math.asin(min(1.0, radius / d))
    hf = half_fov(fx, width)
    lo, hi = max(a - beta, -hf), min(a + beta, hf)
    if lo > hi + 1e-12:
        return "fov", []
    bearings = [0.5 * (lo + hi)] if n_rays <= 1 else [lo + (hi - lo) * k / (n_rays - 1) for k in range(n_rays)]
    hits = []
    for b in bearings:
        u = fwd * math.cos(b) + right * math.sin(b)
        proj = float(d_vec @ u)
        perp2 = d * d - proj * proj
        if perp2 > radius * radius + 1e-9 or proj <= 0.0:
            continue
        s = proj - math.sqrt(max(radius * radius - perp2, 0.0))
        if not (min_depth <= s * math.cos(b) <= max_depth):
            continue
        hits.append(cam_xy + s * u)
    return (None if hits else "depth"), hits


def ray_blocked(cam_xy, hit_xy, occ, others, step=RAY_STEP, end_gap=RAY_END_GAP):
    """True iff the ray cam -> hit is blocked: by the static raster `occ` (object with lookup(xs, ys) -> bool array; None = no static occluder),
    sampled every `step` metres from the camera up to `end_gap` before the hit, or by any disc (centre, radius) of `others`."""
    cam_xy, hit_xy = np.asarray(cam_xy, float), np.asarray(hit_xy, float)
    for c, r in others:
        if segment_hits_disc(cam_xy, hit_xy, c, r):
            return True
    if occ is not None:
        L = float(np.hypot(*(hit_xy - cam_xy)))
        n = int((L - end_gap) / step)
        if n >= 1:
            u = (hit_xy - cam_xy) / L
            s = step * np.arange(1, n + 1)
            if np.any(occ.lookup(cam_xy[0] + u[0] * s, cam_xy[1] + u[1] * s)):
                return True
    return False


def oracle_visibility(cam_xy, fwd, right, centre, radius, fx, width, occ=None, others=(), min_depth=0.3, max_depth=7.0, n_rays=N_RAYS):
    """(visible, reason, n_rays_returning_in_range, n_clear) of one pedestrian disc; reason in fov / depth / occluded / visible."""
    reason, hits = sample_rays(cam_xy, fwd, right, centre, radius, fx, width, min_depth, max_depth, n_rays)
    if reason is not None:
        return False, reason, 0, 0
    clear = sum(1 for h in hits if not ray_blocked(cam_xy, h, occ, others))
    if clear:
        return True, "visible", len(hits), clear
    return False, "occluded", len(hits), 0


class Oracle:
    """Per-frame state machine of the oracle front end (ROS-free). update() takes the pedestrian states at the frame stamp and the camera pose and
    returns (tracks, rows): tracks = [dict(id, x, y, vx, vy, status, radius, last_update)] sorted by id (status 1 confirmed = visible, 2 coasting);
    rows = one log dict per pedestrian in `states`, plus one per pedestrian that is only coasting (absent from `states`)."""

    def __init__(self, fx, width, min_depth=0.3, max_depth=7.0, coast_timeout=UNMATCHED_PUBLISH_TIMEOUT, n_rays=N_RAYS, occ=None, default_radius=0.25):
        self.fx, self.width, self.min_depth, self.max_depth = float(fx), float(width), float(min_depth), float(max_depth)
        self.coast_timeout, self.n_rays, self.occ, self.default_radius = float(coast_timeout), int(n_rays), occ, float(default_radius)
        self.last = {}          # id -> (t, x, y, vx, vy) at its last visible frame

    def update(self, t, states, radii, R_cw, t_cw):
        cam_xy, fwd, right, _ = camera_plane(R_cw, t_cw)
        rad = {i: float(radii.get(i, self.default_radius)) for i in states}
        tracks, rows = [], []
        for i in sorted(states):
            x, y, vx, vy = states[i]
            others = [((states[j][0], states[j][1]), rad[j]) for j in states if j != i]
            vis, reason, n_h, n_c = oracle_visibility(cam_xy, fwd, right, (x, y), rad[i], self.fx, self.width, self.occ, others,
                                                      self.min_depth, self.max_depth, self.n_rays)
            dxy = np.array([x, y]) - cam_xy
            row = dict(t=t, id=i, x=x, y=y, vx=vx, vy=vy, dist=float(np.hypot(*dxy)),
                       bearing_deg=math.degrees(math.atan2(float(dxy @ right), float(dxy @ fwd))),
                       visible=int(vis), reason=reason, geom_reason=reason, exported=0, status="", n_rays=n_h, n_clear=n_c, t_since_visible=0.0)
            if vis:
                self.last[i] = (t, x, y, vx, vy)
                tracks.append(dict(id=i, x=x, y=y, vx=vx, vy=vy, status=STATUS_CONFIRMED, radius=rad[i], last_update=t))
                row.update(exported=1, status="confirmed")
            rows.append(row)
        by_id = {r["id"]: r for r in rows}
        for i in sorted(self.last):
            if i in by_id and by_id[i]["visible"]:
                continue
            ts, x0, y0, vx, vy = self.last[i]
            age = t - ts
            if age > self.coast_timeout + 1e-9:
                del self.last[i]
                continue
            x, y = x0 + vx * age, y0 + vy * age
            tracks.append(dict(id=i, x=x, y=y, vx=vx, vy=vy, status=STATUS_COASTING, radius=rad.get(i, float(radii.get(i, self.default_radius))), last_update=ts))
            if i in by_id:
                by_id[i].update(reason="coasting", exported=1, status="coasting", t_since_visible=age)
            else:
                rows.append(dict(t=t, id=i, x=float("nan"), y=float("nan"), vx=float("nan"), vy=float("nan"), dist=float("nan"), bearing_deg=float("nan"),
                                 visible=0, reason="coasting", geom_reason="absent", exported=1, status="coasting", n_rays=0, n_clear=0, t_since_visible=age))
        for i in [k for k in self.last if k not in states and t - self.last[k][0] > self.coast_timeout + 1e-9]:
            del self.last[i]
        tracks.sort(key=lambda d: d["id"])
        return tracks, rows


LOG_COLUMNS = ("t", "id", "x", "y", "vx", "vy", "dist", "bearing_deg", "visible", "reason", "geom_reason", "exported", "status", "n_rays", "n_clear",
               "t_since_visible")


def load_known_static(map_dir, clutter_csv, harness_dir="/scripts", clutter_occludes="flag"):
    """Static raster for the ray test: known_static.KnownStatic (map + clutter footprints). clutter_occludes 'flag' (default): the map plus only the
    clutter rows with occludes = 1 (tall, pole, scene occluders); 'all': every clutter footprint (KnownStatic exactly, the A* reference path's definition).
    Returns the object (lookup(xs, ys)) or None when map_dir is empty."""
    if not map_dir:
        return None
    import csv
    import os
    import sys
    for d in (harness_dir, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "harness", "arena")):
        if d and os.path.exists(os.path.join(d, "known_static.py")):
            sys.path.insert(0, d)
            break
    import known_static as ks
    if clutter_occludes == "all":
        return ks.KnownStatic(map_dir, clutter_csv)
    obj = ks.KnownStatic(map_dir, None)
    polys = []
    if clutter_csv and os.path.exists(clutter_csv):
        for row in csv.DictReader(open(clutter_csv)):
            if str(row.get("occludes", "1")).strip() not in ("1", "True", "true"):
                continue
            pts = [tuple(float(v) for v in p.split()) for p in row["polygon_xy"].split(";") if p.strip()]
            if len(pts) >= 3:
                polys.append(pts)
    if polys:
        obj.occ = obj.occ | ks.rasterise_polygons(obj.occ.shape, obj.to_px, polys)
    obj.n_polys = len(polys)
    return obj


def run():
    import csv
    import json
    import sys
    import os
    import rospy
    import tf2_ros
    from pedsim_msgs.msg import AgentStates
    from sensor_msgs.msg import CameraInfo
    from frontend_msgs.msg import ScotTrack, ScotTrackArray, ScotTrackMode

    rospy.init_node("gt_frontend")
    agents_topic = rospy.get_param("~agents_topic", "/pedsim_simulator/simulated_agents")
    info_topic = rospy.get_param("~camera_info_topic", "/scot_disc/rgbd/depth/camera_info")
    out_topic = rospy.get_param("~output_topic", "/frontend/tracks")
    world = rospy.get_param("~world_frame", "odom")
    min_depth = float(rospy.get_param("~min_depth", 0.3))
    max_depth = float(rospy.get_param("~max_depth", 7.0))
    default_radius = float(rospy.get_param("~radius", 0.25))   # agents that are not in the scene yaml
    name = rospy.get_param("~frontend_name", ORACLE_NAME)
    coast_timeout = float(rospy.get_param("~coast_timeout", UNMATCHED_PUBLISH_TIMEOUT))
    n_rays = int(rospy.get_param("~n_rays", N_RAYS))
    clutter_occludes = rospy.get_param("~clutter_occludes", "flag")
    scene_path = rospy.get_param("~scene", "") or rospy.get_param("/scot_arena/scene_yaml", "")
    radii = {}
    if scene_path:
        import yaml
        with open(scene_path) as f:
            radii = agent_radii(yaml.load(f, Loader=yaml.CSafeLoader))
    else:
        rospy.logwarn("gt_frontend: no ~scene / /scot_arena/scene_yaml: every agent gets radius %.2f", default_radius)
    rospy.loginfo("gt_frontend: per-agent radii from %s: %s", scene_path or "(none)", radii)
    # known static world for the occlusion rays: the same map + clutter the static decay gate merges into the planner grid (its private params)
    map_dir = rospy.get_param("~static_map_dir", "") or rospy.get_param("/static_decay_gate/static_map_dir", "")
    clutter_csv = rospy.get_param("~clutter_csv", "") or rospy.get_param("/static_decay_gate/clutter_csv", "")
    harness_dir = rospy.get_param("~harness_dir", "") or rospy.get_param("/static_decay_gate/harness_dir", "/scripts")
    occ = None
    try:
        occ = load_known_static(map_dir, clutter_csv, harness_dir, clutter_occludes)
    except Exception as e:  # noqa: BLE001
        # A map dir was given but cannot be loaded: running on would silently switch the static occlusion off (the oracle sees through walls).
        rospy.logfatal("gt_frontend: cannot load the known static map (%s), exiting: %r", map_dir, e)
        sys.exit(1)
    if occ is None:
        rospy.logwarn("gt_frontend: NO known static map (~static_map_dir empty): only pedestrians occlude pedestrians")
    buf_s = float(rospy.get_param("~buffer_s", 1.0))
    tf_timeout = float(rospy.get_param("~tf_timeout", 0.1))
    run_dir = os.environ.get("RUN_DIR", "")
    log_path = rospy.get_param("~log_csv", "") or (os.path.join(run_dir, "oracle_visibility.csv") if run_dir and os.path.isdir(run_dir) else "")
    params_path = rospy.get_param("~params_json", "") or (os.path.join(run_dir, "oracle_params.json") if run_dir and os.path.isdir(run_dir) else "")

    params = {"name": name, "frontend_name": name, "unmatched_publish_timeout_s": coast_timeout, "min_depth_m": min_depth, "max_depth_m": max_depth,
              "n_rays": n_rays, "ray_step_m": RAY_STEP, "ray_end_gap_m": RAY_END_GAP, "clutter_occludes": clutter_occludes,
              "static_map_dir": map_dir, "clutter_csv": clutter_csv, "static_occlusion": occ is not None,
              "n_occluding_clutter_polygons": int(getattr(occ, "n_polys", 0)) if occ is not None else 0, "agent_radii": {str(k): v for k, v in radii.items()},
              "visibility": "disc (scene radius) partly inside the horizontal FOV, >= 1 of n_rays unobstructed ray to the visible arc returning in [min_depth, max_depth]; "
                            "occluders: known static map + occluding clutter + other pedestrians' discs",
              "coasting": "constant velocity from the last visible state for coast_timeout s, status COASTING (2), existence 1.0",
              "velocity": "linear interpolation at the frame stamp"}
    rospy.set_param("~frontend_name", name)
    rospy.loginfo("gt_frontend: front end = %s; params %s", name, json.dumps({k: v for k, v in params.items() if k != "agent_radii"}))
    if params_path:
        try:
            with open(params_path, "w") as f:
                json.dump(params, f, indent=1)
        except OSError as e:
            rospy.logwarn("gt_frontend: cannot write %s: %s", params_path, e)
    logf, logw = None, None
    if log_path:
        try:
            logf = open(log_path, "w", newline="")
            logw = csv.writer(logf)
            logw.writerow(LOG_COLUMNS)
        except OSError as e:
            rospy.logwarn("gt_frontend: cannot write %s: %s", log_path, e)
    rospy.on_shutdown(lambda: logf and logf.close())

    samples = deque()           # (stamp, {id: (x, y, vx, vy)}), time ordered
    stats = {"frames": 0, "tf_fallback": 0, "tf_fail": 0, "stale": 0, "nonempty": 0, "coasting_frames": 0}
    tfbuf = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
    tf2_ros.TransformListener(tfbuf)
    pub = rospy.Publisher(out_topic, ScotTrackArray, queue_size=5)
    cam = Oracle(0.0, 1.0, min_depth, max_depth, coast_timeout, n_rays, occ, default_radius)   # fx / width are set per frame from camera_info

    def on_agents(msg):
        d = {}
        for s in msg.agent_states:
            i = agent_track_id(s.id)
            if i is not None:
                d[i] = (s.pose.position.x, s.pose.position.y, s.twist.linear.x, s.twist.linear.y)
        t = msg.header.stamp.to_sec()
        if not d:
            return              # no scripted pedestrian in it: Arena's own pedsim publishes this topic too (empty list, interleaved with the
                                # scene node's messages); keeping it would make state_at() bracket the pedestrian with a sample that lacks it
        if samples and t <= samples[-1][0]:
            return              # out of order / duplicate stamp (a second publisher on the topic)
        samples.append((t, d))
        while len(samples) > 2 and t - samples[0][0] > buf_s:
            samples.popleft()

    def lookup(cam_frame, stamp):
        try:
            return tfbuf.lookup_transform(cam_frame, world, stamp, rospy.Duration(tf_timeout))
        except Exception:
            try:
                tf = tfbuf.lookup_transform(cam_frame, world, rospy.Time(0))
                stats["tf_fallback"] += 1
                return tf
            except Exception:
                return None

    def on_info(info):
        stamp = info.header.stamp
        t = stamp.to_sec()
        st = state_at(list(samples), t)
        if st is None and not samples:
            st = {}             # no scripted pedestrian has been published (yet / in this scene): an empty array per frame
        if st is None:
            stats["stale"] += 1
            rospy.logwarn_throttle(5.0, "gt_frontend: no pedestrian sample around the frame stamp %.3f (newest %s)", t,
                                   "%.3f" % samples[-1][0] if samples else "none")
            return
        tf = lookup(info.header.frame_id, stamp)
        if tf is None:
            stats["tf_fail"] += 1
            rospy.logwarn_throttle(5.0, "gt_frontend: no TF %s -> %s, frame skipped", world, info.header.frame_id)
            return
        q, tr = tf.transform.rotation, tf.transform.translation
        cam.fx, cam.width = float(info.K[0]), float(info.width)
        tracks, rows = cam.update(t, st, radii, quat_to_R(q.x, q.y, q.z, q.w), [tr.x, tr.y, tr.z])
        out = ScotTrackArray()
        out.header.stamp = stamp
        out.header.frame_id = world
        for d in tracks:
            tk = ScotTrack()
            tk.id = int(d["id"])
            tk.status = ScotTrack.STATUS_CONFIRMED if d["status"] == STATUS_CONFIRMED else ScotTrack.STATUS_COASTING
            tk.mover = True
            tk.existence = 1.0
            tk.radius = d["radius"]
            tk.z = 0.9
            tk.height = 1.7
            tk.last_update = d["last_update"]
            tk.episode_id = -1
            tk.ambiguity_mass = 0.0
            tk.n_candidates = 1
            tk.appearance_margin = float("nan")
            m = ScotTrackMode()
            m.weight = 1.0
            m.x = [d["x"], d["y"], d["vx"], d["vy"]]
            m.P = [0.0] * 16
            tk.modes = [m]
            out.tracks.append(tk)
        pub.publish(out)
        stats["frames"] += 1
        stats["nonempty"] += 1 if tracks else 0
        stats["coasting_frames"] += 1 if any(d["status"] == STATUS_COASTING for d in tracks) else 0
        if logw is not None:
            for r in rows:
                logw.writerow([("%.4f" % r[c]) if isinstance(r[c], float) else r[c] for c in LOG_COLUMNS])
            logf.flush()

    rospy.Subscriber(agents_topic, AgentStates, on_agents, queue_size=50)
    rospy.Subscriber(info_topic, CameraInfo, on_info, queue_size=5)
    rospy.loginfo("gt_frontend: %s: %s + %s (%s) -> %s, depth range [%.1f, %.1f] m, horizontal FOV from camera_info, coast %.2f s, log %s",
                  name, agents_topic, info_topic, world, out_topic, min_depth, max_depth, coast_timeout, log_path or "(none)")

    def report(_e):
        rospy.loginfo("gt_frontend stats: %s", stats)
    rospy.Timer(rospy.Duration(30.0), report)
    rospy.spin()


if __name__ == "__main__":
    run()
