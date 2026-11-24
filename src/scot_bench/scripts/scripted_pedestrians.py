#!/usr/bin/env python3
"""Scripted pedestrian publisher (ROS node, thin wrapper).

Loads a scenario YAML, builds and validates the trajectories (scot_bench core), then publishes
them on sim time as pedsim_msgs/AgentStates on /pedsim_simulator/simulated_agents. This bypasses
the social force model; Arena's PedsimGazeboActorPlugin moves the Gazebo actors from that topic.
Pedestrian ids must not collide with ids pedsim itself publishes (TO VERIFY ON ARENA: either run
the scene without pedsim agents or give scripted ids a separate range).

Params: ~scenario (path), ~rate (30 Hz), ~frame_id ("odom"; TO VERIFY), ~start_delay (sim s after
node start before t=0 of the script; poses are held at t=0 until then), ~id_offset (0),
~skip_validation (false), ~topic.
"""
import math

import numpy as np
import rospy

from scot_bench.ros_mapping import make_agent_states_msg
from scot_bench.scenario import load_scenario
from scot_bench.trajectory import build_trajectories
from scot_bench.validator import validate_scenario


def main():
    rospy.init_node("scripted_pedestrians")
    scn = load_scenario(rospy.get_param("~scenario"))
    trajs = build_trajectories(scn)
    rep = validate_scenario(scn, trajs=trajs)
    if not rep.ok and not rospy.get_param("~skip_validation", False):
        rospy.logfatal("scenario %s rejected: %s", scn.scenario_id, rep)
        raise SystemExit(2)
    rate = rospy.get_param("~rate", 30.0)
    frame_id = rospy.get_param("~frame_id", "odom")
    id_off = int(rospy.get_param("~id_offset", 0))
    topic = rospy.get_param("~topic", "/pedsim_simulator/simulated_agents")
    from pedsim_msgs.msg import AgentStates  # type: ignore
    pub = rospy.Publisher(topic, AgentStates, queue_size=1)
    t0 = rospy.Time.now() + rospy.Duration(rospy.get_param("~start_delay", 0.0))
    last_yaw = {pid: 0.0 for pid in trajs}
    rospy.loginfo("scripted_pedestrians: %s, %d pedestrians, t0=%.2f", scn.scenario_id, len(trajs), t0.to_sec())
    r = rospy.Rate(rate)
    eps = 0.05
    while not rospy.is_shutdown():
        now = rospy.Time.now()
        t = max(0.0, (now - t0).to_sec())
        agents = []
        for pid, tr in trajs.items():
            p = tr.pos(t)
            v = (tr.pos(t + eps) - tr.pos(max(0.0, t - eps))) / (eps + min(eps, t))
            if np.linalg.norm(v) > 0.05:
                last_yaw[pid] = math.atan2(v[1], v[0])
            agents.append({"id": pid + id_off, "x": p[0], "y": p[1], "vx": v[0], "vy": v[1], "yaw": last_yaw[pid]})
        pub.publish(make_agent_states_msg(now, frame_id, agents))
        r.sleep()


if __name__ == "__main__":
    main()
