#!/usr/bin/env python3
"""Low-obstacle approach test of the static-channel costmap (costmap_2d_node + arena_static_costmap.yaml), synthetic clouds, no Gazebo.
Needs a running roscore and the costmap node: static_low_obstacle_test.sh starts both (inside scot-arena:noetic).

Question (harness-speedup report.md §4): the camera is level at z 0.55 m, 0.18 m ahead of the robot centre, vertical half FOV 35.4 deg.
A low box leaves the image when the robot comes close. Its cells stay marked only as long as no clearing ray passes over them; the
floor in front of the box stays visible beyond 0.77 m from the camera, and the 2-D ray from the camera to such a floor point
passes over the box's cells. Does the costmap forget a low box before the robot reaches it?

Geometry of the real robot (scot_disc.urdf.xacro, arena_perception.yaml): camera (x_r + 0.18, 0, 0.55), hFOV 87 deg,
vFOV half atan(240 / 337.2) = 35.4 deg, depth 0.1..7 m; non-ground points > 0.10 m above the floor, voxel 0.05 m; ground points
voxel 0.10 m. A box (0.4 x 0.4 m footprint, height h) stands on the robot's path with its front face at x = 3.0. The robot drives
along +x from x_r = 0 in 0.05 m steps until its front edge (x_r + 0.25) is 0.02 m from the box. At each step the test publishes
the TF of that pose and the clouds the camera would see (visible box faces; visible floor minus footprint and box shadow).
Reported per step: robot-edge-to-box distance, number of box points in view, number of LETHAL cells in the box footprint.
Cases h = 0.15, 0.30, 0.50 m and a 1.0 m control, depth 0.4 m (a box: its top face stays in view almost to contact), and
h = 0.15 / 0.30 / 0.50 m with depth 0.05 m (a board or low bar: only the front edge, which leaves the image earlier).
Also reported: front_gap = distance from the true front face to the nearest LETHAL cell in the footprint (rays to the still-visible
back of the top face clear the front cells, so the planner may see a box that starts later than it does).
Output: one line per case with the edge distance at which the box leaves the image and the distance at which its footprint has no
LETHAL cell left. Exit 0 always (this is a measurement, not a pass/fail test); the verdict is written by whoever reads the numbers.
"""
import sys
import time

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField

CAM_DX, CAM_Z = 0.18, 0.55
TAN_V, TAN_H = 240.0 / 337.2, np.tan(np.radians(43.5))
NEAR, FAR = 0.1, 7.0
R_ROBOT = 0.25
XF, BW = 3.0, 0.4                   # box front face x, width (y); depth (x) BD is set per case
BD = 0.4
R = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)   # p_odom = R p_cam + cam


def quat_from_rot(M):
    t = np.trace(M)
    w = np.sqrt(max(0.0, 1 + t)) / 2
    x = np.sqrt(max(0.0, 1 + M[0, 0] - M[1, 1] - M[2, 2])) / 2 * np.sign(M[2, 1] - M[1, 2] or 1)
    y = np.sqrt(max(0.0, 1 - M[0, 0] + M[1, 1] - M[2, 2])) / 2 * np.sign(M[0, 2] - M[2, 0] or 1)
    z = np.sqrt(max(0.0, 1 - M[0, 0] - M[1, 1] + M[2, 2])) / 2 * np.sign(M[1, 0] - M[0, 1] or 1)
    return x, y, z, w


def cloud(points_odom, cam, stamp):
    p = (np.asarray(points_odom, float).reshape(-1, 3) - cam) @ R
    m = PointCloud2()
    m.header.stamp, m.header.frame_id = stamp, "cam_optical"
    m.height, m.width = 1, p.shape[0]
    m.fields = [PointField('x', 0, PointField.FLOAT32, 1), PointField('y', 4, PointField.FLOAT32, 1), PointField('z', 8, PointField.FLOAT32, 1)]
    m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 12, 12 * p.shape[0], True
    m.data = np.ascontiguousarray(p, dtype='<f4').tobytes()
    return m


def in_view(P, cam):
    a = P[:, 0] - cam[0]
    ok = (a > NEAR) & (a < FAR)
    a = np.where(ok, a, 1.0)
    return ok & (np.abs(P[:, 2] - cam[2]) <= TAN_V * a) & (np.abs(P[:, 1] - cam[1]) <= TAN_H * a)


def box_surface(h):
    """front face (x = XF) and top face (z = h) on a 0.05 m grid; only points > 0.10 m above the floor (the detector's ground cut)"""
    ys = np.arange(-BW / 2, BW / 2 + 1e-6, 0.05)
    zs = np.arange(0.125, h + 1e-6, 0.05) if h > 0.10 else np.zeros(0)
    yy, zz = np.meshgrid(ys, zs)
    front = np.stack([np.full(yy.size, XF), yy.ravel(), zz.ravel()], axis=1)
    xs = np.arange(XF, XF + BD + 1e-6, 0.05)
    xx, yy = np.meshgrid(xs, ys)
    top = np.stack([xx.ravel(), yy.ravel(), np.full(xx.size, h)], axis=1) if h > 0.10 else np.zeros((0, 3))
    return np.vstack([front, top])


def occluded_by_box(P, cam, h, n=40):
    """True where the segment camera -> P passes through the box volume"""
    s = np.linspace(0.0, 1.0, n)[None, :, None]
    seg = cam[None, None, :] + s * (P[:, None, :] - cam[None, None, :])
    inside = (seg[..., 0] > XF + 1e-3) & (seg[..., 0] < XF + BD) & (np.abs(seg[..., 1]) < BW / 2) & (seg[..., 2] < h)
    return inside[:, :-1].any(axis=1)


FLOOR = np.stack(np.meshgrid(np.arange(-1.0, 11.0, 0.10), np.arange(-4.0, 4.01, 0.10)), axis=-1).reshape(-1, 2)
FLOOR = np.hstack([FLOOR, np.zeros((len(FLOOR), 1))])


class Probe:
    def __init__(self, topic):
        self.grid = None
        rospy.Subscriber(topic, OccupancyGrid, lambda m: setattr(self, "grid", m), queue_size=1)
        self.pn = rospy.Publisher("/scot/static_points", PointCloud2, queue_size=1)
        self.pg = rospy.Publisher("/umap/ground_points", PointCloud2, queue_size=1)
        self.br = tf2_ros.TransformBroadcaster()

    def tf(self, xr, stamp):
        out = []
        for child, t, q in (("base_link", (xr, 0.0, 0.0), (0, 0, 0, 1)), ("cam_optical", (xr + CAM_DX, 0.0, CAM_Z), quat_from_rot(R))):
            m = TransformStamped()
            m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, "odom", child
            m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = t
            m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = q
            out.append(m)
        self.br.sendTransform(out)

    def step(self, xr, h, frames=6):
        cam = np.array([xr + CAM_DX, 0.0, CAM_Z])
        surf = box_surface(h)
        vis = surf[in_view(surf, cam)] if len(surf) else surf
        fl = FLOOR[in_view(FLOOR, cam)]
        foot = (fl[:, 0] >= XF - 0.05) & (fl[:, 0] <= XF + BD + 0.05) & (np.abs(fl[:, 1]) <= BW / 2 + 0.05)
        fl = fl[~foot]
        fl = fl[~occluded_by_box(fl, cam, h)] if len(fl) else fl
        for _ in range(frames):                          # 15 Hz, ~0.4 s per pose
            now = rospy.Time.now()
            self.tf(xr, now)
            time.sleep(0.01)
            self.pn.publish(cloud(vis, cam, now))
            self.pg.publish(cloud(fl, cam, now))
            time.sleep(1.0 / 15.0)
        time.sleep(0.25)
        return len(vis), len(fl)

    def lethal_in_box(self):
        """(number of LETHAL cells in the footprint, distance from the front face to the nearest LETHAL cell's near edge or None)"""
        g = self.grid
        d = np.array(g.data).reshape(g.info.height, g.info.width)
        r, ox, oy = g.info.resolution, g.info.origin.position.x, g.info.origin.position.y
        i0, i1 = int((XF - ox) / r), int((XF + BD - ox) / r)
        j0, j1 = int((-BW / 2 - oy) / r), int((BW / 2 - oy) / r)
        sub = d[j0:j1 + 1, i0:i1 + 1] >= 90
        cols = np.where(sub.any(axis=0))[0]
        gap = (ox + (i0 + cols[0]) * r - XF) if len(cols) else None
        return int(sub.sum()), gap


def main():
    global BD
    rospy.init_node("static_low_obstacle_test")
    topic = rospy.get_param("~costmap_topic", "/static_costmap/costmap_node/costmap/costmap")
    P = Probe(topic)
    summary = []
    for h, BD in ((0.15, 0.4), (0.30, 0.4), (0.50, 0.4), (1.00, 0.4), (0.15, 0.05), (0.30, 0.05), (0.50, 0.05)):
        # reset: robot far back, empty floor in view clears everything near the box
        for _ in range(3):
            P.step(-2.0, 0.0)
        assert P.grid is not None, "no costmap on %s" % topic
        print("=== box h=%.2f m depth %.2f m (front face x=%.2f), reset lethal=%d" % (h, BD, XF, P.lethal_in_box()[0]), flush=True)
        left_view = forgot = None
        max_lethal = 0
        gaps = []
        xr = 0.0
        while xr + R_ROBOT <= XF - 0.02 + 1e-9:
            nv, nf = P.step(xr, h)
            L, gap = P.lethal_in_box(); max_lethal = max(max_lethal, L)
            edge = XF - (xr + R_ROBOT)
            gaps.append((edge, gap))
            print("  h=%.2f d=%.2f edge=%.2f box_pts=%d floor_pts=%d lethal_in_box=%d front_gap=%s" % (h, BD, edge, nv, nf, L, "%.2f" % gap if gap is not None else "-"), flush=True)
            if nv == 0 and left_view is None and max_lethal > 0:
                left_view = edge
            if L == 0 and max_lethal > 0 and forgot is None:
                forgot = edge
            xr += 0.05
        # first edge distance at which the marked region starts >= 0.10 m behind the true front face (planner sees the box shorter)
        recede = next((e for e, g in gaps if g is not None and g >= 0.10), None)
        line = ("RESULT h=%.2f depth=%.2f max_lethal_in_box=%d front_recedes_0.10m_at_edge=%s left_view_at_edge=%s forgotten_at_edge=%s"
                % (h, BD, max_lethal, "%.2f" % recede if recede is not None else "never", "%.2f" % left_view if left_view is not None else "never",
                   "%.2f" % forgot if forgot is not None else "never"))
        print(line, flush=True); summary.append(line)
    print("SUMMARY"); print("\n".join(summary), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
