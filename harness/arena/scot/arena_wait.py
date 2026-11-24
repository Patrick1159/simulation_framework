#!/usr/bin/env python3
"""Two modes (runs in the scot-arena container, /opt/arena_venv/bin/python3).

1. Run clock (default). Wait in SIM time until DURATION s have passed, or until the robot has come within TOL of the goal and
   SETTLE more seconds have passed (goal rule: success = min distance to the goal <= TOL at any time; the run ends SETTLE s
   after the FIRST entry, the robot does not have to stay).
       arena_wait.py DURATION GX GY TOL SETTLE
   Prints one line `reason=<duration|goal|odom_lost> sim_elapsed=<s> [t_goal_s=<s since start> settle_s=<SETTLE>]`.

2. Readiness gate (wall time, before GO).
       arena_wait.py --ready [--appearance] [--timeout S]
   Waits until /scot/perception_ok has been seen True (tracker + adapter alive) and, with --appearance, until the latched
   /scot/appearance_ready has been seen True (CLIP loaded and every batch size warmed up). Exit 0 and one line
   `ready perception_ok=<wall s since start> appearance_ready=<wall s | disabled>`; on timeout exit 1 and a line
   `NOT READY after <S> s: missing <names>` (a worker that never published at all is reported as "no message").
"""
import math
import sys
import time

import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


def wait_ready(argv):
    need_app = "--appearance" in argv
    timeout = float(argv[argv.index("--timeout") + 1]) if "--timeout" in argv else 180.0
    rospy.init_node("scot_arena_ready", anonymous=True)
    seen = {"perception_ok": None, "appearance_ready": None}
    last = {"perception_ok": None, "appearance_ready": None}
    t0 = time.monotonic()

    def cb(name):
        def f(m):
            last[name] = bool(m.data)
            if m.data and seen[name] is None:
                seen[name] = time.monotonic() - t0
        return f

    rospy.Subscriber("/scot/perception_ok", Bool, cb("perception_ok"))
    if need_app:
        rospy.Subscriber("/scot/appearance_ready", Bool, cb("appearance_ready"))
    names = ["perception_ok"] + (["appearance_ready"] if need_app else [])
    while not rospy.is_shutdown() and time.monotonic() - t0 < timeout:
        if all(seen[n] is not None for n in names):
            print("ready perception_ok=%.1f appearance_ready=%s" % (
                seen["perception_ok"], "%.1f" % seen["appearance_ready"] if need_app else "disabled"))
            sys.stdout.flush()
            return 0
        time.sleep(0.1)
    missing = ["%s (%s)" % (n, "no message" if last[n] is None else "False") for n in names if seen[n] is None]
    print("NOT READY after %.0f s: missing %s" % (timeout, ", ".join(missing)))
    sys.stdout.flush()
    return 1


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
    sys.exit(wait_ready(args) if "--ready" in args else run_clock(args))
