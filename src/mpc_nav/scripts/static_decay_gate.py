#!/usr/bin/env python3
"""Time decay of the rolling static costmap: a lethal cell survives only while points keep landing in it.

Why. costmap_2d's ObstacleLayer keeps a mark until a later ray-trace clears it, and a ray-trace only reaches cells inside the camera's view.
A mark left beside or behind the robot (e.g. body points of a pedestrian that the exclusion filter did not remove, or a pedestrian that
passed too close to be exported) is therefore never cleared and blocks the planner for good (Arena smoke37 M2_I1: robot stopped 20 s beside two such cells).
Standard answer: time-based decay of cells that are not re-observed, the voxel decay of the spatio-temporal voxel layer (Macenski, Tsai, Feinberg,
"Spatio-temporal voxel layer: a view on robot perception for the dynamic 3D world", SoftwareX 12, 2020). The ROS1 costmap_2d in the image has no such
layer, so it is applied here as a gate on the grid costmap_2d publishes:

  out(c) = raw(c)  if  c is LETHAL in costmap_2d's grid  and  a point of /scot/static_points (the cloud that costmap_2d marks from) fell into c, or one of its
                       8 neighbours (tolerance for the cloud-to-grid origin lag), within the last T_decay seconds;  else FREE.

costmap_2d's own ray-trace clearing is untouched (a visible free cell is still cleared at once); the gate only adds forgetting for cells nobody sees.

T_decay (derived, not tuned). An object that is really there must stay remembered as long as the robot can still touch it after it left the view:
it leaves the camera wedge (half angle h/2) when the camera has passed it by o / tan(h/2), where o = robot_radius + decomp margin + cell/2 is the
planner's own offset to a cell (decomp_constraints.cpp), and the robot body is past it o after that, the camera sitting `cam_fwd` ahead of the
base. The robot must cover x_blind = o / tan(h/2) + cam_fwd + o in that time. A robot counts as moving above v_move = 0.2 m/s (the harness's own
`moving` threshold, arena_metrics.py), so
  T_decay = x_blind / v_move            (0.85 m / 0.2 m/s = 4.3 s with robot_radius 0.25, margin 0.05, res 0.05, h = 87 deg, cam_fwd 0.18).
A robot slower than that is not counted as moving, so the object it has not passed may be forgotten; the global
costmap and the map keep the static world, and the reference path is re-planned from them.

Output /static_costmap/decayed_costmap (same grid, cells forgotten set to 0) = the perceived grid after decay; /scot/static_decay_stats =
[stamp, n_lethal_in, n_dropped, T_decay, n_known_added].

Known static map (2026-11-24, pilot decision): what T-MPC reads is /static_costmap/planner_costmap = max(decayed perceived grid, the KNOWN static map rasterised into the same
rolling window). Known = walls and racks of the Arena map plus the footprints of the episode's spawned static clutter (scot/known_static.py; the same set the A* reference path
is planned on). It is NOT inflated: this grid goes to the planner's DecompUtil module, which shifts every half-space by robot radius + margin + half a cell itself (decomp_constraints.cpp;
arena_static_costmap.yaml "no inflation"), so inflating here would count the robot radius twice. Reason: the time decay above forgets real static cells beside or behind a stopped
robot after T_decay, and T-MPC has no other memory of them; the building is known to every front end, dynamic-obstacle perception is the only perception variable. Params:
~static_map_dir (a map.yaml + image directory, run dir static_map/), ~clutter_csv (run dir clutter.csv), ~harness_dir (/scripts, for known_static.py). Both empty = no known map
(planner_costmap = decayed_costmap, logged). Cells outside the map image are not added.
"""
import math
import sys

import numpy as np


class DecayState:
    """Pure numpy core (no ROS): last-mark time per cell of a rolling grid, shifted when the grid origin moves."""

    def __init__(self, decay_s, dilate_cells=1):
        self.T = float(decay_s)
        self.dilate = int(dilate_cells)
        self.last = None
        self.origin = None
        self.res = None

    def shape_origin(self, w, h, res, ox, oy):
        """Align the last-mark array with a grid message (size, resolution, origin); shift it by whole cells when the rolling window moved."""
        if self.last is None or self.last.shape != (h, w) or abs(res - self.res) > 1e-9:
            self.last = np.full((h, w), -1e18)
        else:
            sx, sy = int(round((ox - self.origin[0]) / res)), int(round((oy - self.origin[1]) / res))
            if sx or sy:
                new = np.full((h, w), -1e18)
                ys0, ys1 = max(0, -sy), min(h, h - sy)
                xs0, xs1 = max(0, -sx), min(w, w - sx)
                if ys1 > ys0 and xs1 > xs0:
                    new[ys0:ys1, xs0:xs1] = self.last[ys0 + sy:ys1 + sy, xs0 + sx:xs1 + sx]
                self.last = new
        self.res, self.origin = res, (ox, oy)

    def mark(self, xy, t):
        """xy (n,2) world points of the marking cloud at time t."""
        if self.last is None or len(xy) == 0:
            return 0
        h, w = self.last.shape
        ix = np.floor((xy[:, 0] - self.origin[0]) / self.res).astype(int)
        iy = np.floor((xy[:, 1] - self.origin[1]) / self.res).astype(int)
        ok = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        self.last[iy[ok], ix[ok]] = np.maximum(self.last[iy[ok], ix[ok]], t)
        return int(ok.sum())

    def gate(self, data, now):
        """data: (h,w) int occupancy (>0 lethal). Returns (gated copy, n_lethal_in, n_dropped)."""
        alive = (now - self.last) <= self.T
        if self.dilate > 0:
            a = alive.copy()
            k = self.dilate
            h, w = alive.shape
            for dy in range(-k, k + 1):
                for dx in range(-k, k + 1):
                    if dx == 0 and dy == 0:
                        continue
                    ys0, ys1, xs0, xs1 = max(0, dy), min(h, h + dy), max(0, dx), min(w, w + dx)
                    a[ys0 - dy:ys1 - dy, xs0 - dx:xs1 - dx] |= alive[ys0:ys1, xs0:xs1]
            alive = a
        lethal = data > 0
        keep = lethal & alive
        out = np.where(keep, data, 0).astype(data.dtype)
        return out, int(lethal.sum()), int((lethal & ~alive).sum())


def decay_time(robot_radius, margin, res, h_fov_deg, cam_fwd, v_move):
    """T_decay = x_blind / v_move (see the module docstring)."""
    o = robot_radius + margin + 0.5 * res
    x_blind = o / math.tan(math.radians(h_fov_deg) / 2.0) + cam_fwd + o
    return x_blind / v_move


def main():
    import threading
    import rospy
    import tf2_ros
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Float64MultiArray
    sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
    from static_points_filter import cloud_to_xyz  # noqa: E402
    import scot_static as ss  # noqa: E402

    rospy.init_node("static_decay_gate")
    p = rospy.get_param
    res = float(p("~resolution", 0.05))
    T = float(p("~decay_s", 0.0)) or decay_time(float(p("~robot_radius", 0.25)), float(p("~margin", 0.05)), res,
                                                float(p("~h_fov_deg", 87.0)), float(p("~cam_fwd_m", 0.18)), float(p("~v_move", 0.2)))
    st = DecayState(T, int(p("~dilate_cells", 1)))
    world = p("~world_frame", "odom")
    zlo, zhi = float(p("~min_z", 0.0)), float(p("~max_z", 2.0))
    lock = threading.Lock()
    buf = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
    tf2_ros.TransformListener(buf)
    pub = rospy.Publisher(p("~output_topic", "/static_costmap/decayed_costmap"), OccupancyGrid, queue_size=1)
    spub = rospy.Publisher("/scot/static_decay_stats", Float64MultiArray, queue_size=10)
    n_tf_fail = [0]

    def on_cloud(msg):
        xyz = cloud_to_xyz(msg)
        if not len(xyz):
            return
        try:
            tf = buf.lookup_transform(world, msg.header.frame_id, msg.header.stamp, rospy.Duration(0.1))
        except tf2_ros.TransformException:
            n_tf_fail[0] += 1
            return
        q, tr = tf.transform.rotation, tf.transform.translation
        pw = xyz @ ss.quat_to_rot(q.x, q.y, q.z, q.w).T + np.array([tr.x, tr.y, tr.z])
        pw = pw[(pw[:, 2] >= zlo) & (pw[:, 2] <= zhi)]
        with lock:
            st.mark(pw[:, :2], msg.header.stamp.to_sec())

    known = None
    smap = p("~static_map_dir", "")
    if smap:
        sys.path.insert(0, p("~harness_dir", "/scripts"))
        from known_static import KnownStatic  # noqa: E402
        known = KnownStatic(smap, p("~clutter_csv", ""))
        rospy.loginfo("static_decay_gate: known static map %s + %d clutter footprints (uninflated) merged into %s", smap, known.n_polys, "/static_costmap/planner_costmap")
    else:
        rospy.logwarn("static_decay_gate: NO known static map (~static_map_dir empty): planner_costmap = decayed perceived grid")
    ppub = rospy.Publisher(p("~planner_topic", "/static_costmap/planner_costmap"), OccupancyGrid, queue_size=1)

    def on_grid(msg):
        i = msg.info
        with lock:
            st.shape_origin(i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y)
            data = np.array(msg.data, dtype=np.int8).reshape(i.height, i.width)
            out, n_in, n_drop = st.gate(data, rospy.Time.now().to_sec())
        msg.data = out.ravel().tolist()
        pub.publish(msg)
        n_known = 0
        if known is not None:
            xs = i.origin.position.x + (np.arange(i.width) + 0.5) * i.resolution
            ys = i.origin.position.y + (np.arange(i.height) + 0.5) * i.resolution
            k = known.lookup(xs[None, :], ys[:, None])
            n_known = int((k & (out == 0)).sum())
            out = np.where(k, np.int8(100), out).astype(np.int8)
        msg.data = out.ravel().tolist()
        ppub.publish(msg)
        spub.publish(Float64MultiArray(data=[rospy.Time.now().to_sec(), n_in, n_drop, T, n_known]))

    rospy.Subscriber(p("~cloud_topic", "/scot/static_points"), PointCloud2, on_cloud, queue_size=2, buff_size=2 ** 24)
    rospy.Subscriber(p("~input_topic", "/static_costmap/costmap_node/costmap/costmap"), OccupancyGrid, on_grid, queue_size=1, buff_size=2 ** 24)
    rospy.loginfo("static_decay_gate: T_decay %.2f s, dilate %d cells, cloud -> grid -> %s", T, st.dilate, pub.name)
    rospy.spin()


if __name__ == "__main__":
    main()
