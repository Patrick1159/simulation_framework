#!/usr/bin/env python3
"""One-shot start trigger. At ONE sim time it publishes (all latched)
  /scot_arena/goal            geometry_msgs/PoseStamped  T-MPC goal
  /input/reference_path       nav_msgs/Path              the stored A* reference path (T-MPC is contouring based and starts driving as soon as
                                                         it has a path + obstacles, even without a goal, so the path is published HERE and not earlier)
  /scot_arena/go              std_msgs/Empty             start of the scripted pedestrians' clock
Args: gx gy sx sy; params ~frame_id (odom), ~path_file (required: csv x,y,yaw written by arena_astar_path.py before the run; the path is NOT recomputed, every
republication is the same message), ~fire_file (required): armed start, the node initialises, then waits until this file exists before the goal / path / go
sequence (arena_scot_run.sh creates it at GO). The node then keeps the latched publishers alive and republishes the path at 1 Hz (same points: the planner
ignores a repeated identical path). No pre-roll (retired 2026-12-02): the scene node holds every pedestrian until its start clock is released."""
import math
import sys

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Empty

rospy.init_node("scot_arena_trigger")
args = [a for a in sys.argv[1:] if not a.startswith("__") and not a.startswith("_")]
gx, gy, sx, sy = [float(v) for v in args[:4]]
frame = rospy.get_param("~frame_id", "odom")
pg = rospy.Publisher("/scot_arena/goal", PoseStamped, queue_size=1, latch=True)
pp = rospy.Publisher("/input/reference_path", Path, queue_size=1, latch=True)
pgo = rospy.Publisher("/scot_arena/go", Empty, queue_size=1, latch=True)
while not rospy.is_shutdown() and rospy.Time.now().to_sec() == 0.0:
    rospy.sleep(0.05)
rospy.sleep(0.5)
fire_file = rospy.get_param("~fire_file")      # armed start: python start-up, publisher registration and the sim-clock wait are done; wait for the harness to create the file at GO
import os
import time
rospy.loginfo("trigger: armed, waiting for %s", fire_file)
while not os.path.exists(fire_file) and not rospy.is_shutdown():
    time.sleep(0.02)
rospy.loginfo("trigger: fired")
yaw = math.atan2(gy - sy, gx - sx)
path = Path()
path.header.frame_id = frame
path_file = rospy.get_param("~path_file")
import csv
for row in csv.DictReader(open(path_file)):
    p = PoseStamped()
    p.header.frame_id = frame
    p.pose.position.x, p.pose.position.y = float(row["x"]), float(row["y"])
    p.pose.orientation.z, p.pose.orientation.w = math.sin(float(row["yaw"]) / 2), math.cos(float(row["yaw"]) / 2)
    path.poses.append(p)
rospy.loginfo("trigger: reference path from %s (%d poses)", path_file, len(path.poses))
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
