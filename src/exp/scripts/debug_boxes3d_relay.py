#!/usr/bin/env python3
"""Relay /umap/3D_bounding_boxes -> /dbg/boxes3d with the per-box `mask` images removed.

umap_extract fills BoundingBoxes3D.mask with one mono8 Image per box (full crop, several 100 kB per
box at 30 Hz); recording the raw topic would dominate the bag. Used by run_avoidance_exp.sh
--record-debug; scripts/render_run.py prefers /dbg/boxes3d over the raw topic.
"""
import rospy
from umap.msg import BoundingBoxes3D


class Relay:
    def __init__(self):
        in_topic = rospy.get_param("~input_topic", "/umap/3D_bounding_boxes")
        out_topic = rospy.get_param("~output_topic", "/dbg/boxes3d")
        self.pub = rospy.Publisher(out_topic, BoundingBoxes3D, queue_size=10)
        rospy.Subscriber(in_topic, BoundingBoxes3D, self.cb, queue_size=10)

    def cb(self, msg):
        msg.mask = []
        self.pub.publish(msg)


if __name__ == "__main__":
    rospy.init_node("debug_boxes3d_relay")
    Relay()
    rospy.spin()
