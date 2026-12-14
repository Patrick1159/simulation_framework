#!/usr/bin/env python3
"""scot_debug_viz: debug markers for the SCOT closed loop (runs INSIDE the scot-arena container, live and in replay). Subscribes only.

Publishes on its own namespace, never on a topic the pipeline reads:
  /scot_debug/markers  visualization_msgs/MarkerArray (frame of the source messages, odom = map = Gazebo world)
      ns track_disc / track_text / track_vel / track_pred  SCOT tracks (/frontend/tracks): disc (orange = mover, grey = static, faint = coasting), "T<id> v=.. M" text,
                                                          velocity arrow (length = speed * 1 s), ghost disc at the 1 s constant-velocity prediction
      ns gt_disc / gt_text / gt_vel                        GT pedestrians (/pedsim_simulator/simulated_agents), cyan, with ids and speed arrow
      ns robot / robot_text / robot_fov                    robot disc (/scot_disc/odom), speed and min centre distance to the GT pedestrians, camera FOV wedge
      ns det3d                                             SCOT 3-D detections (/scot_frontend/umap/3D_bounding_boxes, boxes in the camera optical frame)
  /scot_debug/cloud    sensor_msgs/PointCloud2  every CLOUD_STRIDE-th point of /scot_disc/rgbd/depth/points, at most CLOUD_HZ (only live; the bag has no clouds)
Params (private): ~robot_radius 0.25, ~ped_radius 0.3, ~rate 10, ~cloud_stride 8, ~cloud_hz 4.
"""
import math

import numpy as np
import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

try:
    from frontend_msgs.msg import ScotTrackArray
    from umap.msg import BoundingBoxes3D
except Exception as e:                                      # noqa: BLE001
    ScotTrackArray = BoundingBoxes3D = None
    rospy.logwarn("scot_debug_viz: umap messages not importable (%s): tracks / detections off" % e)
try:
    from pedsim_msgs.msg import AgentStates
except Exception as e:                                      # noqa: BLE001
    AgentStates = None
    rospy.logwarn("scot_debug_viz: pedsim_msgs not importable (%s): GT off" % e)

STALE_S = 1.0


def col(r, g, b, a=1.0):
    return ColorRGBA(r, g, b, a)


class Viz:
    def __init__(self):
        self.R = rospy.get_param("~robot_radius", 0.25)
        self.RP = rospy.get_param("~ped_radius", 0.3)
        self.stride = int(rospy.get_param("~cloud_stride", 8))
        self.cloud_dt = 1.0 / float(rospy.get_param("~cloud_hz", 4.0))
        self.tracks = self.gt = self.odom = self.boxes = None
        self.t_cloud = 0.0
        self.pub = rospy.Publisher("/scot_debug/markers", MarkerArray, queue_size=2)
        self.pub_cloud = rospy.Publisher("/scot_debug/cloud", PointCloud2, queue_size=1)
        if ScotTrackArray is not None:
            rospy.Subscriber("/frontend/tracks", ScotTrackArray, lambda m: setattr(self, "tracks", (rospy.get_time(), m)), queue_size=1)
            rospy.Subscriber("/scot_frontend/umap/3D_bounding_boxes", BoundingBoxes3D, lambda m: setattr(self, "boxes", (rospy.get_time(), m)), queue_size=1)
        if AgentStates is not None:
            rospy.Subscriber("/pedsim_simulator/simulated_agents", AgentStates, lambda m: setattr(self, "gt", (rospy.get_time(), m)), queue_size=1)
        rospy.Subscriber("/scot_disc/odom", Odometry, lambda m: setattr(self, "odom", (rospy.get_time(), m)), queue_size=1)
        rospy.Subscriber("/scot_disc/rgbd/depth/points", PointCloud2, self.on_cloud, queue_size=1, buff_size=2 ** 24)
        rospy.Timer(rospy.Duration(1.0 / float(rospy.get_param("~rate", 10.0))), self.tick)
        self.seen = set()

    def on_cloud(self, m):
        t = rospy.get_time()
        if t - self.t_cloud < self.cloud_dt or m.point_step <= 0:
            return
        self.t_cloud = t
        a = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)[::self.stride]
        out = PointCloud2(header=m.header, height=1, width=a.shape[0], fields=m.fields, is_bigendian=m.is_bigendian, point_step=m.point_step,
                          row_step=a.shape[0] * m.point_step, data=a.tobytes(), is_dense=False)
        self.pub_cloud.publish(out)

    def fresh(self, x):
        return x is not None and rospy.get_time() - x[0] < STALE_S

    def mk(self, ns, i, typ, frame, stamp=None):
        m = Marker()
        m.header.frame_id, m.header.stamp = frame, rospy.Time(0) if stamp is None else stamp
        m.ns, m.id, m.type, m.action = ns, i, typ, Marker.ADD
        m.pose.orientation.w = 1.0
        m.lifetime = rospy.Duration(0.5)
        return m

    def disc(self, ns, i, frame, x, y, r, c, h=0.12, z=0.06):
        m = self.mk(ns, i, Marker.CYLINDER, frame)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.scale.x = m.scale.y = 2 * r
        m.scale.z = h
        m.color = c
        return m

    def text(self, ns, i, frame, x, y, z, s, c, size=0.4):
        m = self.mk(ns, i, Marker.TEXT_VIEW_FACING, frame)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.scale.z = size
        m.text, m.color = s, c
        return m

    def arrow(self, ns, i, frame, x, y, vx, vy, c, z=0.2, w=0.06):
        m = self.mk(ns, i, Marker.ARROW, frame)
        m.points = [Point(x, y, z), Point(x + vx, y + vy, z)]
        m.scale.x, m.scale.y, m.scale.z = w, 2.5 * w, 3 * w
        m.color = c
        return m

    def tick(self, _):
        out = MarkerArray()
        cur = set()

        def add(m):
            out.markers.append(m)
            cur.add((m.ns, m.id))
        # ---- robot
        rx = ry = None
        rv = 0.0
        if self.fresh(self.odom):
            o = self.odom[1]
            fr = "odom"                       # /scot_disc/odom header says scot_disc/odom (identity to odom = world), markers go in the fixed frame
            rx, ry = o.pose.pose.position.x, o.pose.pose.position.y
            q = o.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            rv = math.hypot(o.twist.twist.linear.x, o.twist.twist.linear.y)
            add(self.disc("robot", 0, fr, rx, ry, self.R, col(0.1, 0.8, 0.2, 0.55), h=0.2, z=0.1))
            add(self.arrow("robot", 1, fr, rx, ry, 0.6 * math.cos(yaw), 0.6 * math.sin(yaw), col(0.0, 0.5, 0.1, 1.0), z=0.25, w=0.08))
            fov = self.mk("robot_fov", 0, Marker.LINE_STRIP, fr)           # camera wedge in the odom frame (87 deg, 7 m, camera 0.18 m ahead of the base)
            fov.scale.x, fov.color = 0.03, col(0.2, 0.9, 0.9, 0.7)
            cx, cy = rx + 0.18 * math.cos(yaw), ry + 0.18 * math.sin(yaw)
            h = math.radians(87.0 / 2)
            pts = [(0.0, 0.0)] + [(7.0 * math.cos(a), 7.0 * math.sin(a)) for a in np.linspace(-h, h, 9)] + [(0.0, 0.0)]
            fov.points = [Point(cx + px * math.cos(yaw) - py * math.sin(yaw), cy + px * math.sin(yaw) + py * math.cos(yaw), 0.04) for px, py in pts]
            add(fov)
        # ---- GT pedestrians
        dmin, dmin_id = None, None
        if self.fresh(self.gt):
            g = self.gt[1]
            fr = g.header.frame_id.lstrip("/") or "odom"
            for a in g.agent_states:
                if "robot" in a.type.lower():
                    continue
                try:
                    k = int(a.id)
                except ValueError:
                    k = abs(hash(a.id)) % 100000
                x, y = a.pose.position.x, a.pose.position.y
                vx, vy = a.twist.linear.x, a.twist.linear.y
                add(self.disc("gt_disc", k, fr, x, y, self.RP, col(0.1, 0.6, 1.0, 0.55)))
                add(self.text("gt_text", k, fr, x, y, 0.55, "GT%s %.1f" % (a.id, math.hypot(vx, vy)), col(0.4, 0.9, 1.0), size=0.45))
                if math.hypot(vx, vy) > 0.05:
                    add(self.arrow("gt_vel", k, fr, x, y, vx, vy, col(0.0, 0.4, 1.0, 1.0), z=0.15, w=0.04))
                if rx is not None:
                    d = math.hypot(x - rx, y - ry)
                    if dmin is None or d < dmin:
                        dmin, dmin_id = d, a.id
        if rx is not None:
            hit = dmin is not None and dmin < self.R + self.RP
            s = "v=%.2f m/s" % rv + ("" if dmin is None else "   min d(GT%s)=%.2f m%s" % (dmin_id, dmin, "  CONTACT" if hit else ""))
            add(self.text("robot_text", 0, "odom", rx, ry, 1.0, s, col(1.0, 0.2, 0.2) if hit else col(1, 1, 1), size=0.55))
        # ---- SCOT tracks
        if self.fresh(self.tracks):
            tr = self.tracks[1]
            fr = tr.header.frame_id.lstrip("/") or "odom"
            for t in tr.tracks:
                if not t.modes:
                    continue
                md = max(t.modes, key=lambda z: z.weight)
                x, y, vx, vy = md.x[0], md.x[1], md.x[2], md.x[3]
                coast = t.status == 2
                if coast:
                    c = col(0.8, 0.8, 0.3, 0.25)
                elif t.mover:
                    c = col(1.0, 0.5, 0.0, 0.6)
                else:
                    c = col(0.6, 0.6, 0.6, 0.5)
                r = min(max(float(t.radius), 0.1), 1.0)       # drawn radius capped at 1 m (a track can carry a huge size estimate; the number is in the text)
                add(self.disc("track_disc", t.id, fr, x, y, r, c, h=0.3, z=0.15))
                sp = math.hypot(vx, vy)
                add(self.text("track_text", t.id, fr, x, y, 0.75, "T%d v=%.2f%s%s%s" % (t.id, sp, " M" if t.mover else "", " coast" if coast else "", " r=%.1f" % t.radius if t.radius > 1.0 else ""), col(1.0, 0.9, 0.3), size=0.5))
                if sp > 0.05:
                    add(self.arrow("track_vel", t.id, fr, x, y, vx, vy, col(1.0, 0.1, 0.1, 1.0), z=0.35, w=0.06))
                    add(self.disc("track_pred", t.id, fr, x + vx, y + vy, r, col(1.0, 0.5, 0.0, 0.2), h=0.05, z=0.03))
        # ---- 3-D detections
        if self.fresh(self.boxes):
            b = self.boxes[1]
            for i in range(len(b.x)):
                m = self.mk("det3d", i, Marker.CUBE, b.header.frame_id.lstrip("/"))
                m.pose.position.x, m.pose.position.y, m.pose.position.z = b.x[i], b.y[i], b.z[i]
                m.scale.x, m.scale.y, m.scale.z = max(b.width[i], 0.02), max(b.height[i], 0.02), max(b.thickness[i], 0.02)
                m.color = col(1.0, 0.1, 1.0, 0.35)
                add(m)
        self.pub.publish(out)


if __name__ == "__main__":
    rospy.init_node("scot_debug_viz")
    Viz()
    rospy.spin()
