#!/usr/bin/env python3
"""pointcloud_generator's depth callback returns until it has received one colour image (it only copies the colour into
PointXYZRGB points, which FAPP's PointXYZ cloud discards).  The bags carry no RGB stream, so publish one latched black image."""
import rospy
from sensor_msgs.msg import Image

rospy.init_node("bf_dummy_color")
w, h = int(rospy.get_param("~width", 640)), int(rospy.get_param("~height", 480))
pub = rospy.Publisher("/RED/pointcloud_process/color_image", Image, queue_size=1, latch=True)
m = Image()
m.header.frame_id = "scot_disc/rgbd_camera_optical_frame"
m.width, m.height, m.encoding, m.step = w, h, "bgr8", w * 3
m.data = bytes(w * h * 3)
rospy.sleep(1.0)
m.header.stamp = rospy.Time.now()
pub.publish(m)
rospy.spin()
