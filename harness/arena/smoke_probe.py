#!/usr/bin/env python3
"""Print pedestrian / model counts: python3 smoke_probe.py  (needs ROS master). Used by smoke.sh."""
import rospy, sys
from gazebo_msgs.msg import ModelStates
from pedsim_msgs.msg import AgentStates
rospy.init_node("smoke_probe", anonymous=True)
ms = None; ag = None
try:
    ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=5)
except Exception as e:
    print("model_states: none (%s)" % e)
try:
    ag = rospy.wait_for_message("/pedsim_simulator/simulated_agents", AgentStates, timeout=5)
except Exception as e:
    print("simulated_agents: none (%s)" % e)
if ms is not None:
    names = list(ms.name)
    print("gazebo model_states: n=%d, jackal=%s" % (len(names), [n for n in names if "jackal" in n.lower()]))
    print("  non-world-looking: %s" % [n for n in names if n[:1].isdigit() or n.split("_")[0].lower() in ("doctor","nurse","visitor","patient","actor")][:40])
if ag is not None:
    print("pedsim simulated_agents: n=%d ids=%s" % (len(ag.agent_states), [a.id for a in ag.agent_states][:30]))
