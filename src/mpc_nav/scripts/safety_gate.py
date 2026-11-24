#!/usr/bin/env python3
"""cmd_vel safety gate for the SCOT v2 pipeline.

planner -> ~input_topic -> [gate] -> ~output_topic -> robot.
Forwards the planner command only while /scot/perception_ok was received
within t_dead and is True; otherwise publishes zero velocity (also from the
timer, so the robot stops even if the planner is silent).  "No heartbeat" is
treated as unsafe, never as "empty scene".  Every transition is logged and
counted; /scot/safety_stop (Bool) is True while the gate is closed.
"""

import os
import sys

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scot_bridge as bridge  # noqa: E402


class SafetyGate:
    def __init__(self):
        p = rospy.get_param
        self.t_dead = float(p('~t_dead', 0.5))
        self.rate = float(p('~rate', 20.0))
        in_topic = p('~input_topic', '/mpc/cmd_vel_raw')
        out_topic = p('~output_topic', '/cmd_vel')
        ok_topic = p('~perception_ok_topic', '/scot/perception_ok')
        stop_topic = p('~stop_topic', '/scot/safety_stop')

        self.ok_value = None
        self.ok_rx = None          # receive time of the last heartbeat (gate clock)
        self.closed = None
        self.n_stops = 0

        self.pub = rospy.Publisher(out_topic, Twist, queue_size=1)
        self.stop_pub = rospy.Publisher(stop_topic, Bool, queue_size=1)
        rospy.Subscriber(ok_topic, Bool, self.on_ok, queue_size=1)
        rospy.Subscriber(in_topic, Twist, self.on_cmd, queue_size=1)
        rospy.Timer(rospy.Duration(1.0 / self.rate), self.on_timer)
        rospy.loginfo("safety_gate: %s -> %s, heartbeat %s, t_dead=%.2f s",
                      in_topic, out_topic, ok_topic, self.t_dead)

    def on_ok(self, msg):
        self.ok_value = bool(msg.data)
        self.ok_rx = rospy.Time.now().to_sec()

    def is_open(self):
        return bridge.gate_open(rospy.Time.now().to_sec(), self.ok_value,
                                self.ok_rx, self.t_dead)

    def _update_state(self, is_open):
        closed = not is_open
        if closed != self.closed:
            if closed:
                self.n_stops += 1
                rospy.logwarn("safety_gate: CLOSED (perception failure #%d): zero velocity",
                              self.n_stops)
            else:
                rospy.loginfo("safety_gate: open")
            self.closed = closed
        self.stop_pub.publish(Bool(data=closed))

    def on_cmd(self, msg):
        is_open = self.is_open()
        self._update_state(is_open)
        self.pub.publish(msg if is_open else Twist())

    def on_timer(self, _event):
        is_open = self.is_open()
        self._update_state(is_open)
        if not is_open:
            self.pub.publish(Twist())


if __name__ == '__main__':
    rospy.init_node('safety_gate')
    SafetyGate()
    rospy.spin()
