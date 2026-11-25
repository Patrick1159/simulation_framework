#!/usr/bin/env python3
"""Gate for the early scene spawn (runs in the scot-arena container, /opt/arena_venv/bin/python3).

  arena_wait_reset.py --x SX --y SY [--tol 0.6] [--timeout 120]

Exit 0 once Arena's task generator has finished its first reset_task (the latched /scenario_reset message, published by
TaskGenerator.reset_task after the task reset, `after_reset_task` (Gazebo unpaused) and before `task_generator_setup_finished`) AND the robot model
is within --tol of the scenario start in /gazebo/model_states (the reset's move_entity has been applied). From this moment Arena
no longer touches the world until it sets task_generator_setup_finished (a rospy.sleep(5) later), so the scripted scene can be spawned
in parallel with that sleep. Prints `reset_seen <epoch>` and `robot_at_start <epoch>`. Exit 1 on timeout.
"""
import argparse
import math
import sys
import time

import rospy
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import Int16


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--x", type=float, required=True)
    ap.add_argument("--y", type=float, required=True)
    ap.add_argument("--tol", type=float, default=0.6)
    ap.add_argument("--timeout", type=float, default=120.0)
    a = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node("scot_wait_reset", anonymous=True)
    t0 = time.monotonic()
    rospy.wait_for_message("/scenario_reset", Int16, a.timeout)
    print("reset_seen %.3f" % time.time()); sys.stdout.flush()
    while time.monotonic() - t0 < a.timeout and not rospy.is_shutdown():
        try:
            ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, 5.0)
        except rospy.ROSException:
            continue
        for n, p in zip(ms.name, ms.pose):
            if n == "scot_disc" and math.hypot(p.position.x - a.x, p.position.y - a.y) < a.tol:
                print("robot_at_start %.3f (%.3f, %.3f)" % (time.time(), p.position.x, p.position.y)); sys.stdout.flush()
                return 0
        time.sleep(0.05)
    print("TIMEOUT waiting for reset / robot at start"); sys.stdout.flush()
    return 1


if __name__ == "__main__":
    sys.exit(main())
