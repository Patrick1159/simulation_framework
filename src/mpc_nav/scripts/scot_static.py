"""ROS-free core of the static-channel point filter (no rospy import; unit tested in test/test_scot_static.py).

The planner has two channels: dynamic (tracks exported by the adapter, ellipsoids) and static (perception costmap -> half-spaces).
A point on an exported obstacle must reach exactly one of them, otherwise the pedestrian is avoided twice, once as an ellipsoid and
once as a (smeared, delayed) static obstacle. The rule is "exported to the dynamic channel": every mode of every obstacle that the
adapter PUBLISHES (mpc_planner_msgs/ObstacleArray) removes the points inside its footprint disc from the static cloud; whatever the
adapter does not publish (static boxes, tracks that are not movers yet, tracks dropped by the slot budget) stays in the static cloud.
"""
import numpy as np


def quat_to_rot(qx, qy, qz, qw):
    """3x3 rotation matrix of a unit quaternion (x, y, z, w)."""
    n = qx * qx + qy * qy + qz * qz + qw * qw
    if n <= 0.0:
        return np.eye(3)
    s = 2.0 / n
    xx, yy, zz = qx * qx * s, qy * qy * s, qz * qz * s
    xy, xz, yz = qx * qy * s, qx * qz * s, qy * qz * s
    wx, wy, wz = qw * qx * s, qw * qy * s, qw * qz * s
    return np.array([[1.0 - yy - zz, xy - wz, xz + wy],
                     [xy + wz, 1.0 - xx - zz, yz - wx],
                     [xz - wy, yz + wx, 1.0 - xx - yy]])


def transform_points(xyz, R, t):
    """p' = R p + t for an (n,3) array."""
    return xyz @ np.asarray(R).T + np.asarray(t)


def mode_centers(obstacle_modes, t_msg, t_points, dt):
    """Footprint centres [m] of every exported mode, at the time of the points.

    obstacle_modes: iterable of (p0, p1) = the first two predicted mean positions of one mode (the adapter publishes poses at
    now + (k+1) dt of a constant-velocity mode; `t_msg` is that `now`). Position at `now` = 2 p0 - p1 (exact for CV), velocity
    (p1 - p0)/dt, position at the point time t = now + v (t - now), i.e. the pedestrian is moved back by the latency of the cloud.
    A mode with a single predicted pose is a stationary footprint at p0. Returns an (m,2) array.
    """
    out = []
    for p0, p1 in obstacle_modes:
        p0 = np.asarray(p0, dtype=float)
        if p1 is None:
            out.append(p0)
            continue
        p1 = np.asarray(p1, dtype=float)
        v = (p1 - p0) / dt
        now = p0 - v * dt
        out.append(now + v * (t_points - t_msg))
    return np.array(out, dtype=float).reshape(-1, 2)


def exclusion_radii(obstacle_radii, fallback, margin=0.1):
    """Per-obstacle exclusion radius [m] = r_i + margin (the margin covers voxel quantisation and centre error). An obstacle whose
    own radius is unknown (r_i <= 0 or not finite: old publishers, ObstacleGMM.radius = 0) gets `fallback` (the old fixed
    planner obstacle_radius + margin). Returns an (m,) array."""
    r = np.asarray(list(obstacle_radii), dtype=float).reshape(-1)
    ok = np.isfinite(r) & (r > 0.0)
    return np.where(ok, r + margin, float(fallback))


def inside_footprints(xy, centers, radius):
    """Boolean mask: point (xy row) lies within `radius` of any centre (2D disc footprint). `radius`: a scalar (every disc) or one
    value per centre."""
    xy = np.asarray(xy, dtype=float).reshape(-1, 2)
    if xy.shape[0] == 0 or len(centers) == 0:
        return np.zeros(xy.shape[0], dtype=bool)
    d2 = ((xy[:, None, :] - np.asarray(centers)[None, :, :]) ** 2).sum(axis=2)
    r = np.broadcast_to(np.asarray(radius, dtype=float), (len(centers),))
    return (d2 <= (r * r)[None, :]).any(axis=1)


def filter_points(points_cam, R, t, centers, radius):  # radius: scalar or one per centre
    """Remove the camera-frame points whose ground-plane projection (after p' = R p + t into the track frame) lies inside a
    footprint. Returns (kept camera-frame points, number removed). Footprints are 2D discs: a pedestrian's points at any height
    belong to it."""
    pts = np.asarray(points_cam, dtype=np.float32).reshape(-1, 3)
    if pts.shape[0] == 0 or len(centers) == 0:
        return pts, 0
    world = transform_points(pts.astype(np.float64), R, t)
    mask = inside_footprints(world[:, :2], centers, radius)
    return pts[~mask], int(mask.sum())
