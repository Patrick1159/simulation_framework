#!/usr/bin/env python3
"""Straight-line reference path start -> goal for the contouring T-MPC (/input/reference_path, latched, 1 Hz).
Params: ~sx ~sy ~gx ~gy ~spacing (0.5) ~extension (1.0) ~frame_id (odom)."""
import math
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

rospy.init_node("arena_ref_path")
sx, sy, gx, gy = [float(rospy.get_param("~" + k)) for k in ("sx", "sy", "gx", "gy")]
sp, ext, frame = rospy.get_param("~spacing", 0.5), rospy.get_param("~extension", 1.0), rospy.get_param("~frame_id", "odom")
L = math.hypot(gx - sx, gy - sy); ux, uy = (gx - sx) / L, (gy - sy) / L
yaw = math.atan2(gy - sy, gx - sx)
path = Path(); path.header.frame_id = frame
n = int(math.ceil((L + ext) / sp))
for i in range(n + 1):
    s = min(i * sp, L + ext)
    p = PoseStamped(); p.header.frame_id = frame
    p.pose.position.x, p.pose.position.y = sx + ux * s, sy + uy * s
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    path.poses.append(p)
pub = rospy.Publisher("/input/reference_path", Path, queue_size=1, latch=True)
rospy.loginfo("reference path (%.2f,%.2f)->(%.2f,%.2f) +%.1f m, %d pts, frame %s", sx, sy, gx, gy, ext, len(path.poses), frame)
r = rospy.Rate(1.0)
while not rospy.is_shutdown():
    path.header.stamp = rospy.Time.now()
    pub.publish(path)
    r.sleep()
