#!/usr/bin/env python3
"""Integration test of the static-channel costmap (costmap_2d_node + arena_static_costmap.yaml, obstacle layer with ray-trace
clearing) on synthetic clouds. Needs a running roscore and the costmap node (static_channel_test.sh starts both).

Camera at (0,0,0.46) in `odom` looking along +x (optical frame `cam_optical`), robot frame `base_link` at the origin.
  T1  blob (pedestrian-like, 0.3 x 0.3 m, z 0.1..1.7) at (3.0, 0.5): its cell becomes LETHAL, a cell 2 m beside it stays FREE
  T2  the blob moves to (3.0, -1.0) while ground points cover the old place: old cell CLEARED, new cell LETHAL (no stale trail)
  T3  the blob disappears (no non-ground points at all) while ground points still cover the place: cell CLEARED by the ground
      cloud alone (an obstacle-points-only layer could not clear it)
  T4  control: marked cell, then NO ground cloud and no non-ground points: the cell stays LETHAL (documents why the ground cloud is needed)
Exit code 0 = all passed.
"""
import sys
import time

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField

CAM = np.array([0.0, 0.0, 0.46])
R = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)   # p_odom = R p_cam + CAM  (x_o = z_c, y_o = -x_c, z_o = -y_c)


def quat_from_rot(M):
    t = np.trace(M)
    w = np.sqrt(max(0.0, 1 + t)) / 2
    x = np.sqrt(max(0.0, 1 + M[0, 0] - M[1, 1] - M[2, 2])) / 2 * np.sign(M[2, 1] - M[1, 2] or 1)
    y = np.sqrt(max(0.0, 1 - M[0, 0] + M[1, 1] - M[2, 2])) / 2 * np.sign(M[0, 2] - M[2, 0] or 1)
    z = np.sqrt(max(0.0, 1 - M[0, 0] - M[1, 1] + M[2, 2])) / 2 * np.sign(M[1, 0] - M[0, 1] or 1)
    return x, y, z, w


def cloud(points_odom, stamp):
    p = (np.asarray(points_odom, float).reshape(-1, 3) - CAM) @ R          # R^T (p - CAM) as row vectors
    m = PointCloud2()
    m.header.stamp, m.header.frame_id = stamp, "cam_optical"
    m.height, m.width = 1, p.shape[0]
    m.fields = [PointField('x', 0, PointField.FLOAT32, 1), PointField('y', 4, PointField.FLOAT32, 1), PointField('z', 8, PointField.FLOAT32, 1)]
    m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 12, 12 * p.shape[0], True
    m.data = np.ascontiguousarray(p, dtype='<f4').tobytes()
    return m


def blob(cx, cy):
    """the FRONT face of a 0.3 m wide body (a depth camera sees no interior/back): points at x = cx - 0.125, y in cy +- 0.15, z 0.1..1.7"""
    ys, zs = np.meshgrid(np.arange(-0.15, 0.1501, 0.025), np.arange(0.1, 1.7, 0.1))
    return np.stack([np.full(ys.size, cx - 0.125), cy + ys.ravel(), zs.ravel()], axis=1)


def floor_points():
    xs, ys = np.meshgrid(np.arange(0.6, 6.5, 0.1), np.arange(-3.0, 3.01, 0.1))
    return np.stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)], axis=1)


def visible_floor(ground, cx, cy):
    """floor points the camera can see when a blob stands at (cx, cy): not the ones inside its footprint or in its shadow (behind it)"""
    d = ground[:, :2] - np.array([cx, cy])
    inside = (np.abs(d[:, 0]) < 0.25) & (np.abs(d[:, 1]) < 0.25)
    # shadow: along the camera ray through the blob centre, behind it
    ang_b, ang_g = np.arctan2(cy, cx), np.arctan2(ground[:, 1], ground[:, 0])
    shadow = (np.abs(ang_g - ang_b) < 0.05) & (ground[:, 0] > cx)
    return ground[~(inside | shadow)]


class Test:
    def __init__(self, topic):
        self.grid = None
        rospy.Subscriber(topic, OccupancyGrid, lambda m: setattr(self, "grid", m), queue_size=1)
        self.pn = rospy.Publisher("/scot/static_points", PointCloud2, queue_size=1)
        self.pg = rospy.Publisher("/umap/ground_points", PointCloud2, queue_size=1)
        self.ok = True

    def cell(self, x, y):
        g = self.grid
        i = int((x - g.info.origin.position.x) / g.info.resolution)
        j = int((y - g.info.origin.position.y) / g.info.resolution)
        return g.data[j * g.info.width + i]

    def drive(self, seconds, nonground=None, ground=None):
        t_end = time.time() + seconds
        while time.time() < t_end and not rospy.is_shutdown():
            now = rospy.Time.now()
            if nonground is not None:
                self.pn.publish(cloud(nonground, now))
            if ground is not None:
                self.pg.publish(cloud(ground, now))
            time.sleep(1.0 / 15.0)
        time.sleep(0.4)

    def check(self, name, cond, detail):
        print("%s  %s  %s" % ("PASS" if cond else "FAIL", name, detail), flush=True)
        self.ok = self.ok and cond


def main():
    rospy.init_node("static_channel_test")
    topic = rospy.get_param("~costmap_topic", "/static_costmap/costmap_node/costmap/costmap")
    br = tf2_ros.StaticTransformBroadcaster()
    msgs = []
    for parent, child, t, q in (("odom", "base_link", (0, 0, 0), (0, 0, 0, 1)), ("odom", "cam_optical", tuple(CAM), quat_from_rot(R))):
        m = TransformStamped()
        m.header.stamp, m.header.frame_id, m.child_frame_id = rospy.Time.now(), parent, child
        m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = t
        m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = q
        msgs.append(m)
    br.sendTransform(msgs)
    T = Test(topic)
    ground, fl = floor_points(), floor_points()
    T.drive(2.0, nonground=np.array([[9.0, 9.0, 1.0]]), ground=ground)   # warm-up (one far point so the layer has data)
    assert T.grid is not None, "no costmap received on %s" % topic
    g = T.grid.info
    print("costmap %dx%d res %.3f origin (%.2f, %.2f)" % (g.width, g.height, g.resolution, g.origin.position.x, g.origin.position.y), flush=True)
    # T1
    for k in range(6):
        T.drive(0.5, nonground=blob(3.0, 0.525), ground=visible_floor(ground, 3.0, 0.525))
        print('  T1 t=%.1f s cost(2.875,0.525)=%d nlethal=%d' % (0.5 * (k + 1), T.cell(2.875, 0.525), sum(1 for v in T.grid.data if v >= 90)), flush=True)
    b = blob(3.0, 0.525); gi = T.grid.info
    print("  DIAG injected T1 points (odom) min %s max %s n=%d" % (b.min(0).round(3), b.max(0).round(3), len(b)), flush=True)
    print("  DIAG lethal cells (world centre): %s" % [(round(gi.origin.position.x + (i % gi.width + 0.5) * gi.resolution, 3), round(gi.origin.position.y + (i // gi.width + 0.5) * gi.resolution, 3)) for i, v in enumerate(T.grid.data) if v >= 90][:20], flush=True)
    print("  DIAG grid origin (%.3f, %.3f) res %.3f, probe cell index (%d, %d)" % (gi.origin.position.x, gi.origin.position.y, gi.resolution, int((2.875 - gi.origin.position.x) / gi.resolution), int((0.525 - gi.origin.position.y) / gi.resolution)), flush=True)
    T.check("T1 blob cell LETHAL", T.cell(2.875, 0.525) >= 90, "cost %d" % T.cell(2.875, 0.525))
    T.check("T1 cell 2 m beside stays FREE", T.cell(3.0, -1.5) == 0, "cost %d" % T.cell(3.0, -1.5))
    # T2: the blob moves; ground points cover the old place
    T.drive(1.5, nonground=blob(3.0, -1.025), ground=visible_floor(ground, 3.0, -1.025))
    T.check("T2 old cell cleared (no stale trail)", T.cell(2.875, 0.525) == 0, "cost %d" % T.cell(2.875, 0.525))
    T.check("T2 new cell LETHAL", T.cell(2.875, -1.025) >= 90, "cost %d" % T.cell(2.875, -1.025))
    # T3: no non-ground points at all, ground cloud only
    T.drive(1.5, nonground=np.zeros((0, 3)), ground=ground)
    T.check("T3 cell cleared by the ground cloud alone", T.cell(2.875, -1.025) == 0, "cost %d" % T.cell(2.875, -1.025))
    # T4: control, no ground cloud
    T.drive(1.5, nonground=blob(3.0, 1.475), ground=visible_floor(ground, 3.0, 1.475))
    T.check("T4 control marked", T.cell(2.875, 1.475) >= 90, "cost %d" % T.cell(2.875, 1.475))
    # (a layer keeps its LAST observation when a source falls silent, so 'no ground cloud' = a ground cloud that does not cover the cell)
    far = ground[ground[:, 1] < -2.0]
    T.drive(1.5, nonground=np.zeros((0, 3)), ground=far)
    T.check("T4 control: without ground points covering it the stale cell stays (why the clearing cloud exists)", T.cell(2.875, 1.475) >= 90, "cost %d" % T.cell(2.875, 1.475))
    # T5: the real pipeline's sampling: a flat wall face NOT aligned with the grid (x = 4.013), one point per 0.05 m voxel (camera-frame
    # voxels, stride 2) with a random sub-cell offset in y and x, z 0.1..1.6. Marked footprint along the face: max gap in cells.
    rng = np.random.default_rng(1)
    ys = np.arange(-1.0, 1.0001, 0.05) + rng.uniform(-0.025, 0.025, 41)
    zs = np.arange(0.1, 1.61, 0.15)
    yy, zz = np.meshgrid(ys, zs)
    wall = np.stack([4.013 + rng.uniform(-0.02, 0.02, yy.size), yy.ravel() + rng.uniform(-0.02, 0.02, yy.size), zz.ravel()], axis=1)
    T.drive(1.0, nonground=np.zeros((0, 3)), ground=far)   # let the previous marks go (ground cloud covers x 0.6..6.5, y -3..3 minus nothing near)
    T.drive(2.5, nonground=wall, ground=visible_floor(ground, 4.013, 0.0))
    g = T.grid.info
    ix = int((4.013 - g.origin.position.x) / g.resolution)
    d = np.array(T.grid.data).reshape(g.height, g.width)
    j0, j1 = int((-0.9 - g.origin.position.y) / g.resolution), int((0.9 - g.origin.position.y) / g.resolution)
    hit = (d[j0:j1 + 1, ix - 1:ix + 2] >= 90).any(axis=1)
    gaps, run = [], 0
    for h in hit:
        if h:
            if run: gaps.append(run)
            run = 0
        else:
            run += 1
    max_gap = max(gaps + [run]) if (gaps or run) else 0
    T.check("T5 non-grid-aligned wall (voxel-sampled, random offsets): marked face has no gap wider than 1 cell", max_gap <= 1,
            "max gap %d cells (%.2f m) over %d cells (%.1f m), marked %d" % (max_gap, max_gap * g.resolution, len(hit), len(hit) * g.resolution, int(hit.sum())))
    print("ALL PASSED" if T.ok else "SOME TESTS FAILED", flush=True)
    return 0 if T.ok else 1


if __name__ == "__main__":
    sys.exit(main())
