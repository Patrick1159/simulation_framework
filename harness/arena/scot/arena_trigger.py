#!/usr/bin/env python3
"""One-shot start trigger. At ONE sim time it publishes (all latched)
  /scot_arena/goal            geometry_msgs/PoseStamped  T-MPC goal
  /input/reference_path       nav_msgs/Path              straight start->goal line (T-MPC is contouring based and starts
                                                         driving as soon as it has a path + obstacles, even without a goal,
                                                         so the path is published HERE and not earlier)
  /scot_arena/go              std_msgs/Empty             start of the scripted pedestrians' clock
Args: gx gy sx sy [spacing=0.5 extension=1.0]; param ~frame_id (odom). The node then keeps the latched publishers alive and
republishes the path at 1 Hz (same points: the planner ignores a repeated identical path)."""
import math
import sys

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Empty

rospy.init_node("scot_arena_trigger")
args = [a for a in sys.argv[1:] if not a.startswith("__") and not a.startswith("_")]
gx, gy, sx, sy = [float(v) for v in args[:4]]
spacing = float(args[4]) if len(args) > 4 else 0.5
ext = float(args[5]) if len(args) > 5 else 1.0
frame = rospy.get_param("~frame_id", "odom")
pg = rospy.Publisher("/scot_arena/goal", PoseStamped, queue_size=1, latch=True)
pp = rospy.Publisher("/input/reference_path", Path, queue_size=1, latch=True)
pgo = rospy.Publisher("/scot_arena/go", Empty, queue_size=1, latch=True)
while not rospy.is_shutdown() and rospy.Time.now().to_sec() == 0.0:
    rospy.sleep(0.05)
rospy.sleep(0.5)
L = math.hypot(gx - sx, gy - sy)
ux, uy, yaw = (gx - sx) / L, (gy - sy) / L, math.atan2(gy - sy, gx - sx)
path = Path()
path.header.frame_id = frame
for i in range(int(math.ceil((L + ext) / spacing)) + 1):
    s = min(i * spacing, L + ext)
    p = PoseStamped()
    p.header.frame_id = frame
    p.pose.position.x, p.pose.position.y = sx + ux * s, sy + uy * s
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    path.poses.append(p)
now = rospy.Time.now()
g = PoseStamped()
g.header.stamp, g.header.frame_id = now, frame
g.pose.position.x, g.pose.position.y = gx, gy
g.pose.orientation.z, g.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
path.header.stamp = now
pg.publish(g)
pp.publish(path)
pgo.publish(Empty())
rospy.loginfo("trigger: goal (%.2f, %.2f), reference path (%.2f,%.2f)->(%.2f,%.2f) %d pts, go at sim t=%.3f",
              gx, gy, sx, sy, gx, gy, len(path.poses), now.to_sec())
r = rospy.Rate(1.0)
while not rospy.is_shutdown():
    path.header.stamp = rospy.Time.now()
    pp.publish(path)
    r.sleep()
