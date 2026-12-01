#!/usr/bin/env python3
"""Relay the real bags' mocap camera pose (/camera/current_pose, PoseStamped, frame 'world') as nav_msgs/Odometry on
/bf_realbag/odom (same stamp, frame and pose, zero twist): FAPP's mot_mapping takes its sensor position from an Odometry topic."""
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

rospy.init_node("bf_pose_to_odom")
pub = rospy.Publisher("/bf_realbag/odom", Odometry, queue_size=10)


def cb(m):
    o = Odometry()
    o.header = m.header
    o.child_frame_id = "camera_mocap"
    o.pose.pose = m.pose
    pub.publish(o)


rospy.Subscriber("/camera/current_pose", PoseStamped, cb, queue_size=10)
rospy.spin()
