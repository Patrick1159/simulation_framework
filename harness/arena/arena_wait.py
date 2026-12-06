#!/usr/bin/env python3
"""Run clock of an episode (runs in the scot-arena container, /opt/arena_venv/bin/python3). Wait in SIM time until DURATION s have passed, or until the robot has come within TOL of the goal and
SETTLE more seconds have passed (goal rule: success = min distance to the goal <= TOL at any time; the run ends SETTLE s
after the FIRST entry, the robot does not have to stay).
    arena_wait.py DURATION GX GY TOL SETTLE
Prints one line `reason=<duration|goal|odom_lost> sim_elapsed=<s> [t_goal_s=<s since start> settle_s=<SETTLE>]`.

"""
import math
import sys

import rospy
from nav_msgs.msg import Odometry


def run_clock(argv):
    dur, gx, gy, tol, settle = [float(v) for v in argv[:5]]
    rospy.init_node("scot_arena_wait")
    st = {"x": None, "y": None, "rx": None}
    rospy.Subscriber("/scot_disc/odom", Odometry,
                     lambda m: st.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y, rx=rospy.Time.now()))
    while not rospy.is_shutdown() and rospy.Time.now().to_sec() == 0.0:   # sim time not received yet
        rospy.sleep(0.05)
    t0 = rospy.Time.now()
    t_goal = None   # sim elapsed at the first entry into the goal tolerance
    r = rospy.Rate(5)
    while not rospy.is_shutdown():
        now = rospy.Time.now()
        el = (now - t0).to_sec()
        if t_goal is not None and el - t_goal >= settle:
            print("reason=goal sim_elapsed=%.2f t_goal_s=%.2f settle_s=%.2f" % (el, t_goal, settle)); break
        if el >= dur:
            print("reason=duration sim_elapsed=%.2f" % el); break
        if st["x"] is not None:
            if t_goal is None and math.hypot(st["x"] - gx, st["y"] - gy) <= tol:
                t_goal = el
            if (now - st["rx"]).to_sec() > 5.0:
                print("reason=odom_lost sim_elapsed=%.2f" % el); break
        r.sleep()
    sys.stdout.flush()
    return 0


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("__")]
    sys.exit(run_clock(args))
