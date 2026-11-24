#!/usr/bin/env python3
"""Node-level test of scot_global_planner's clear_obstacle_layers (run by global_clear_test.sh inside the container, ROS master + map_server + static tf +
arena_global_path.launch up; no Gazebo). Publishes a small box of obstacle points on /scot/static_points in the frame of a robot at a fixed pose, and checks on the
published global costmap (/global_planner_node/costmap/costmap, 1 Hz; LETHAL = 100):
  1. marks:      the box produces lethal cells near it                                   (the obstacle layer works)
  2. ghost:      after the view changed (clouds without the box, 4 s), the lethal cells are still there  (the problem: marks outlive the view)
  3. clear:      after clear_obstacle_layers + 3 s the lethal cells near the box are gone and the lethal cells of the prior map are all still there
  4. re-mark:    a cloud published after the clear marks again                            (clearing does not blind the layer)
  5. plan:       make_plan from the robot to a goal behind the box finds a path, and after clear + 3 s the path may go straight (length <= the detour's)
Prints one JSON line {"pass": bool, "checks": {...}, "numbers": {...}}; exit code 0 iff all pass."""
import json
import sys
import time

import numpy as np
import rospy
from nav_msgs.msg import OccupancyGrid
from navfn.srv import MakeNavPlan
from geometry_msgs.msg import PoseStamped
from sensor_msgs import point_cloud2
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger

ROBOT = (6.0, 6.0)          # must match the static tf published by global_clear_test.sh
BOX_REL = (3.0, 0.0)        # box centre in the robot frame -> map (9, 6)


def lethal(m):
    d = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
    return d == 100, m.info.resolution, (m.info.origin.position.x, m.info.origin.position.y)


def main():
    rospy.init_node("global_clear_test")
    state = {"cost": None}
    rospy.Subscriber("/global_planner_node/costmap/costmap", OccupancyGrid, lambda m: state.update(cost=m), queue_size=1)
    pub = rospy.Publisher("/scot/static_points", PointCloud2, queue_size=1)
    rospy.wait_for_service("/global_planner_node/clear_obstacle_layers")
    clear = rospy.ServiceProxy("/global_planner_node/clear_obstacle_layers", Trigger)
    rospy.wait_for_service("/global_planner_node/make_plan")
    plan = rospy.ServiceProxy("/global_planner_node/make_plan", MakeNavPlan)
    while state["cost"] is None and not rospy.is_shutdown():
        rospy.sleep(0.2)
    xs = np.arange(-0.2, 0.21, 0.05)
    box = [(BOX_REL[0] + a, BOX_REL[1] + b, z) for a in xs for b in xs for z in (0.2, 0.5, 0.8)]

    away = [(-3.0 + a, 0.0 + b, 0.5) for a in xs for b in xs]     # the robot has turned away: a cloud that no longer contains the box (and replaces the buffered one)

    def publish_for(seconds, pts=None):
        t_end = time.time() + seconds
        while time.time() < t_end and not rospy.is_shutdown():
            h = Header(frame_id="scot_disc/base_link", stamp=rospy.Time.now())
            pub.publish(point_cloud2.create_cloud_xyz32(h, box if pts is None else pts))
            rospy.sleep(0.1)

    def snapshot(wait=1.5):
        rospy.sleep(wait)                   # at least one publish of the 1 Hz grid after the event
        t0 = time.time()
        m = state["cost"]
        while time.time() - t0 < 2.5 and m is state["cost"]:
            rospy.sleep(0.1)
        m = state["cost"]
        L, res, org = lethal(m)
        bx, by = ROBOT[0] + BOX_REL[0], ROBOT[1] + BOX_REL[1]
        jj, ii = np.mgrid[0:L.shape[0], 0:L.shape[1]]
        xx, yy = org[0] + (ii + 0.5) * res, org[1] + (jj + 0.5) * res
        near = (np.abs(xx - bx) < 0.6) & (np.abs(yy - by) < 0.6)
        return int((L & near).sum()), int((L & ~near).sum())

    def plan_len():
        s, g = PoseStamped(), PoseStamped()
        for q, (x, y) in ((s, ROBOT), (g, (ROBOT[0] + 6.0, ROBOT[1]))):
            q.header.frame_id, q.header.stamp = "map", rospy.Time.now()
            q.pose.position.x, q.pose.position.y, q.pose.orientation.w = x, y, 1.0
        r = plan(s, g)
        if not r.plan_found or len(r.path) < 2:
            return None
        p = [(a.pose.position.x, a.pose.position.y) for a in r.path]
        return sum(np.hypot(p[i + 1][0] - p[i][0], p[i + 1][1] - p[i][1]) for i in range(len(p) - 1)), max(abs(a[1] - ROBOT[1]) for a in p)

    n = {}
    n["near_before"], n["prior_before"] = snapshot(1.0)
    publish_for(4.0)
    n["near_marked"], n["prior_marked"] = snapshot(0.5)
    n["plan_with_marks"] = plan_len()
    publish_for(4.0, away)                                   # the view no longer contains the box
    n["near_ghost"], n["prior_ghost"] = snapshot(0.5)
    publish_for(0.3, away)
    r = clear()
    n["clear_response"] = [r.success, r.message]
    t_pub = rospy.Timer(rospy.Duration(0.1), lambda e: pub.publish(point_cloud2.create_cloud_xyz32(Header(frame_id="scot_disc/base_link", stamp=rospy.Time.now()), away)))
    n["near_cleared"], n["prior_cleared"] = snapshot(3.0)
    t_pub.shutdown()
    n["plan_after_clear"] = plan_len()
    publish_for(2.0)
    n["near_remarked"], n["prior_remarked"] = snapshot(0.5)
    c = {
        "1_marks": n["near_marked"] > n["near_before"] + 5,
        "2_ghost": n["near_ghost"] >= 0.9 * n["near_marked"],
        "3_clear_removes": n["near_cleared"] <= n["near_before"] + 1,
        "3_prior_kept": n["prior_before"] <= n["prior_cleared"] <= n["prior_before"] + 80,   # every prior-map lethal cell still there (+ the 'away' cluster's cells, not near the box)
        "4_remark": n["near_remarked"] > n["near_before"] + 5,
        "5_plan": n["plan_with_marks"] is not None and n["plan_after_clear"] is not None and n["plan_after_clear"][1] < n["plan_with_marks"][1] - 0.2,
    }
    print(json.dumps({"pass": all(c.values()), "checks": c, "numbers": n}, default=str))
    return 0 if all(c.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
