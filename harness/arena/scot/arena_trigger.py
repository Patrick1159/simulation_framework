#!/usr/bin/env python3
"""One-shot start trigger. At ONE sim time it publishes (all latched)
  /scot_arena/goal            geometry_msgs/PoseStamped  T-MPC goal
  /input/reference_path       nav_msgs/Path              straight start->goal line (T-MPC is contouring based and starts
                                                         driving as soon as it has a path + obstacles, even without a goal,
                                                         so the path is published HERE and not earlier)
  /scot_arena/go              std_msgs/Empty             start of the scripted pedestrians' clock
Pre-roll (2026-11-08): the scene node latches /scot_arena/preroll (Float32, s). If > 0 the trigger first publishes the latched
/scot_arena/pre_go (Empty): pedestrians whose designed pose at go would be visible start walking from an invisible point NOW, and the
goal / reference path / go follow after `preroll` sim seconds, when they are at their designed poses. Preroll 0: no pre_go, as before.
Args: gx gy sx sy [spacing=0.5 extension=1.0]; params ~frame_id (odom), ~publish_path (true; `_publish_path:=false` = goal and go only: the path then
comes from arena_global_path.py, `arena_scot_run.sh --ref-path global`), ~path_file (csv x,y,yaw: publish exactly these poses as the reference path instead of the straight line; written by
arena_astar_path.py before the run, `--ref-path astar`; the path is NOT recomputed, every republication is the same message). The node then keeps the latched publishers alive and
republishes the path at 1 Hz (same points: the planner ignores a repeated identical path).
~fire_file (default none = start at once, as before): armed start, the node initialises, then waits until this file exists before the preroll / pre_go / goal / path / go sequence (arena_scot_run.sh creates it at GO)."""
import math
import sys

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Empty, Float32

rospy.init_node("scot_arena_trigger")
args = [a for a in sys.argv[1:] if not a.startswith("__") and not a.startswith("_")]
gx, gy, sx, sy = [float(v) for v in args[:4]]
spacing = float(args[4]) if len(args) > 4 else 0.5
ext = float(args[5]) if len(args) > 5 else 1.0
frame = rospy.get_param("~frame_id", "odom")
pg = rospy.Publisher("/scot_arena/goal", PoseStamped, queue_size=1, latch=True)
publish_path = bool(rospy.get_param("~publish_path", True))
pp = rospy.Publisher("/input/reference_path", Path, queue_size=1, latch=True) if publish_path else None
pgo = rospy.Publisher("/scot_arena/go", Empty, queue_size=1, latch=True)
while not rospy.is_shutdown() and rospy.Time.now().to_sec() == 0.0:
    rospy.sleep(0.05)
rospy.sleep(0.5)
fire_file = rospy.get_param("~fire_file", "")
if fire_file:
    # armed start (2026-11-25): python start-up, publisher registration and the sim-clock wait are done; wait for the harness to create the file at GO, then run the sequence below unchanged
    import os
    import time
    rospy.loginfo("trigger: armed, waiting for %s", fire_file)
    while not os.path.exists(fire_file) and not rospy.is_shutdown():
        time.sleep(0.02)
    rospy.loginfo("trigger: fired")
try:
    pre = float(rospy.wait_for_message("/scot_arena/preroll", Float32, timeout=10.0).data)
except rospy.ROSException:
    rospy.logwarn("no /scot_arena/preroll from the scene node within 10 s: assuming 0")
    pre = 0.0
if pre > 0.0:
    ppre = rospy.Publisher("/scot_arena/pre_go", Empty, queue_size=1, latch=True)
    rospy.sleep(0.2)
    t_pre = rospy.Time.now()
    ppre.publish(Empty())
    rospy.loginfo("trigger: pre_go at sim t=%.3f, go in %.2f s", t_pre.to_sec(), pre)
    rospy.sleep(max(0.0, (t_pre + rospy.Duration(pre) - rospy.Time.now()).to_sec()))
L = math.hypot(gx - sx, gy - sy)
ux, uy, yaw = (gx - sx) / L, (gy - sy) / L, math.atan2(gy - sy, gx - sx)
path = Path()
path.header.frame_id = frame
path_file = rospy.get_param("~path_file", "")
if path_file:
    import csv
    for row in csv.DictReader(open(path_file)):
        p = PoseStamped()
        p.header.frame_id = frame
        p.pose.position.x, p.pose.position.y = float(row["x"]), float(row["y"])
        p.pose.orientation.z, p.pose.orientation.w = math.sin(float(row["yaw"]) / 2), math.cos(float(row["yaw"]) / 2)
        path.poses.append(p)
    rospy.loginfo("trigger: reference path from %s (%d poses)", path_file, len(path.poses))
else:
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
if publish_path:
    pp.publish(path)
pgo.publish(Empty())
rospy.loginfo("trigger: goal (%.2f, %.2f), reference path (%.2f,%.2f)->(%.2f,%.2f) %d pts, go at sim t=%.3f",
              gx, gy, sx, sy, gx, gy, len(path.poses), now.to_sec())
r = rospy.Rate(1.0)
while not rospy.is_shutdown():
    path.header.stamp = rospy.Time.now()
    if publish_path:
        pp.publish(path)
    r.sleep()
