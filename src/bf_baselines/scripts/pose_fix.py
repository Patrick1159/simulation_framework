#!/usr/bin/env python3
"""Static camera pose for the real-robot bags (2026-11-30). The camera is fixed on a table; its mocap orientation jitters 1-2 deg
and glitches by up to 36 deg (measured), which makes every static point of the baselines' world cloud jump. On every incoming
/camera/current_pose message (kept only as the clock/rate source) this node publishes the constant per-bag extrinsic
(~q_static [x,y,z,w], ~t_static [x,y,z] from realbag_floor_calib.py, config/realbag_floor_calib.yaml: robust mean mocap pose,
levelled on the floor plane, floor at z = 0) with the message's header, on /bf_realbag/pose (PoseStamped) and /bf_realbag/odom
(nav_msgs/Odometry, zero twist; FAPP's mot_mapping reads its sensor position from Odometry). Without the params it relays the
mocap pose unchanged (BF_NOFIX=1)."""
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

rospy.init_node("bf_pose_fix")
qs = rospy.get_param("~q_static", None); ts = rospy.get_param("~t_static", None)
rospy.loginfo("pose_fix static q %s t %s", qs, ts)
pp = rospy.Publisher("/bf_realbag/pose", PoseStamped, queue_size=10)
po = rospy.Publisher("/bf_realbag/odom", Odometry, queue_size=10)


def cb(m):
    s = PoseStamped(); s.header = m.header; s.pose = m.pose
    if qs is not None:
        s.pose.position.x, s.pose.position.y, s.pose.position.z = ts
        s.pose.orientation.x, s.pose.orientation.y, s.pose.orientation.z, s.pose.orientation.w = qs
    pp.publish(s)
    od = Odometry(); od.header = m.header; od.child_frame_id = "camera_mocap"; od.pose.pose = s.pose; po.publish(od)


rospy.Subscriber("/camera/current_pose", PoseStamped, cb, queue_size=10)
rospy.spin()
