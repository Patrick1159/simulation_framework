#!/usr/bin/env python3
"""Spawn the fixed overview camera of a study map (scot/overview_cams.yaml) into the running Gazebo as a static model `overview_cam`.
A Gazebo camera sensor (libgazebo_ros_camera) in a link without visual or collision: no other camera sees it, no physics touches it. Topic /overview_cam/image_raw
(sensor_msgs/Image rgb8, 640x480; the sensor runs at 20 Hz sim time because a 10 Hz Gazebo camera delivered only ~8 Hz in the measured run (skipped frames), the video recorder takes a 10 Hz grid from it), camera_info alongside, frame `overview_cam_link`. Args: --map NAME [--cfg yaml] [--out pose.json].
Writes the pose json (eye, target, yaw, pitch, fov, fx = fy, cx, cy) that the video recorder / Part D need to project world points into the overview image."""
import argparse
import json
import math
import os
import sys

import yaml


def pose_from_lookat(eye, target):
    dx, dy, dz = target[0] - eye[0], target[1] - eye[1], target[2] - eye[2]
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))      # Gazebo: positive pitch = nose down
    return yaw, pitch


def camera_sdf(name, eye, yaw, pitch, fov_deg, w=640, h=480, rate=20.0):
    fov = math.radians(fov_deg)
    return """<?xml version="1.0"?>
<sdf version="1.6"><model name="%(n)s"><static>true</static>
 <link name="%(n)s_link"><gravity>false</gravity>
  <sensor type="camera" name="%(n)s_sensor"><update_rate>%(r)f</update_rate><always_on>true</always_on><visualize>false</visualize>
   <camera><horizontal_fov>%(fov)f</horizontal_fov><image><width>%(w)d</width><height>%(h)d</height><format>R8G8B8</format></image><clip><near>0.2</near><far>80</far></clip></camera>
   <plugin name="%(n)s_ctrl" filename="libgazebo_ros_camera.so"><alwaysOn>true</alwaysOn><updateRate>%(r)f</updateRate><cameraName>%(n)s</cameraName>
    <imageTopicName>image_raw</imageTopicName><cameraInfoTopicName>camera_info</cameraInfoTopicName><frameName>%(n)s_link</frameName></plugin>
  </sensor></link></model></sdf>""" % dict(n=name, x=eye[0], y=eye[1], z=eye[2], p=pitch, yw=yaw, r=rate, fov=fov, w=w, h=h)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", required=True)
    ap.add_argument("--cfg", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "overview_cams.yaml"))
    ap.add_argument("--out", default="")
    ap.add_argument("--name", default="overview_cam")
    a, _ = ap.parse_known_args([x for x in sys.argv[1:] if not x.startswith("__")])
    cfg = yaml.safe_load(open(a.cfg))[a.map]
    eye, target, fov = cfg["eye"], cfg["target"], float(cfg["fov_deg"])
    yaw, pitch = pose_from_lookat(eye, target)
    w, h = 640, 480
    fx = (w / 2.0) / math.tan(math.radians(fov) / 2.0)
    info = {"map": a.map, "eye": eye, "target": target, "yaw_rad": yaw, "pitch_rad_down": pitch, "roll_rad": 0.0, "fov_h_deg": fov, "width": w, "height": h, "fx": fx, "fy": fx,
            "cx": w / 2.0, "cy": h / 2.0, "rate_hz": 10.0, "sensor_rate_hz": 20.0, "frame": "world (= odom = map); camera optical axis = +x of overview_cam_link rotated by (roll 0, pitch, yaw)", "topic": "/%s/image_raw" % a.name}
    if a.out:
        json.dump(info, open(a.out, "w"), indent=1)
    import rospy
    from gazebo_msgs.srv import SpawnModel
    from geometry_msgs.msg import Pose
    rospy.init_node("arena_overview_cam_spawn")
    rospy.wait_for_service("/gazebo/spawn_sdf_model")
    pose = Pose()      # the pose goes in initial_pose ONLY (no <pose> in the sdf): Gazebo composes initial_pose with the model <pose> (measured with get_model_state: both -> their sum), and an identity
    pose.position.x, pose.position.y, pose.position.z = eye   # initial_pose with a <pose> in the sdf gave the world origin (the zero Pose() message is not a valid quaternion). rpy = (0, pitch, yaw): q = Rz(yaw) Ry(pitch)
    cy, sy_, cp, sp_ = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = cy * cp, -sy_ * sp_, cy * sp_, sy_ * cp
    r = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)(a.name, camera_sdf(a.name, eye, yaw, pitch, fov, w, h), "", pose, "world")
    if not r.success:
        rospy.logfatal("spawn %s failed: %s", a.name, r.status_message)
        return 3
    try:      # what Gazebo actually holds (recorded: the pose of the model in the world after the spawn)
        from gazebo_msgs.srv import GetModelState
        rospy.wait_for_service("/gazebo/get_model_state", 5.0)
        ms = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)(a.name, "world")
        gp = {"position": [ms.pose.position.x, ms.pose.position.y, ms.pose.position.z],
              "quat_xyzw": [ms.pose.orientation.x, ms.pose.orientation.y, ms.pose.orientation.z, ms.pose.orientation.w]}
        rospy.loginfo("gazebo reports %s", gp)
        if a.out:
            info["gazebo_pose_after_spawn"] = gp
            json.dump(info, open(a.out, "w"), indent=1)
    except Exception as e:
        rospy.logwarn("get_model_state failed: %s", e)
    rospy.loginfo("overview camera %s spawned: eye %s target %s fov %.0f deg", a.name, eye, target, fov)
    return 0


if __name__ == "__main__":
    sys.exit(main())
