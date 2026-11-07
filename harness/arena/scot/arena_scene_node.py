#!/usr/bin/env python3
"""Scripted scene for the SCOT closed loop in Arena (ROS node, runs in the scot-arena container).

Reads a scot_bench scenario YAML and
  1. spawns the scripted pedestrians as Gazebo actors (Arena's `actor1` skin, same skin for every pedestrian
     unless the scenario lists a different `skin_model`), named ``ped<id>``, with PedsimGazeboActorPlugin
     (the plugin matches AgentState.id == actor model name; collision plugin dropped: the walk is open loop),
  2. spawns static boxes: scenario `occluders` (polygon bounding boxes) and `arena.clutter`
     ([cx, cy, sx, sy, height, yaw]) as Gazebo static models,
  3. publishes the pedestrians on /pedsim_simulator/simulated_agents (pedsim_msgs/AgentStates, string ids
     ``ped<id>``) at ~rate Hz of SIM time. The poses are held at t=0 until a message arrives on
     /scot_arena/go (std_msgs/Empty), which starts the script clock (t = sim time since go).
Arena's own pedsim keeps publishing its (here: no) background agents on the same topic; ids do not clash
(PedsimGazeboActorPlugin only reacts to its own id).
Static occluders (Task A, 2026-11-07): when the scene yaml has `arena.occluders_by: arena` the boxes are NOT spawned here: Arena's task
generator spawns them from `obstacles.static` of the per-seed scenario JSON (models of Arena's static library, names `arena.occluder_names`).
This node then only VERIFIES that they exist in /gazebo/model_states at the scene poses (fatal otherwise). Fallback `~spawn_occluders:=true`
(or a legacy scene without the marker) spawns plain boxes from the yaml polygons as before.
Pedestrian skin: PedSpec.skin `arena_<name>` -> Arena dynamic entity `<name>/sdf/<name>.sdf` (~skin_dir); unknown skin -> ~actor_sdf / actor1.
Params: ~scenario, ~spawn_occluders (auto), ~skin_dir, ~rate (50), ~frame_id (odom), ~actor_sdf, ~arena_offset (default: scenario arena.offset, [0,0] if absent: shift added to scenario coords)
"""
import math
import re
import sys

import numpy as np
import rospy
from std_msgs.msg import Empty

from scot_bench.scenario import load_scenario
from scot_bench.trajectory import build_trajectories
from scot_bench.validator import validate_scenario

ACTOR_SDF = "/ws/src/arena/simulation-setup/entities/obstacles/dynamic/actor1/sdf/actor1.sdf"


def actor_sdf(name, skin_sdf=None):
    s = open(skin_sdf or ACTOR_SDF).read()
    s = re.sub(r'<actor name="[^"]*"', '<actor name="%s"' % name, s, count=1)
    s = re.sub(r'(<plugin name=")pedsim_name(")', r'\g<1>%s\g<2>' % name, s)
    # drop the collision plugin: scripted walk is open loop, collisions are evaluated from GT
    s = re.sub(r'<plugin name="actor_collisions_plugin".*?</plugin>', '', s, flags=re.S)
    return s


SKIN_DIR = "/ws/src/arena/simulation-setup/entities/obstacles/dynamic"


def skin_sdf_path(skin, skin_dir=SKIN_DIR):
    import os
    name = skin[len("arena_"):] if skin.startswith("arena_") else skin
    p = os.path.join(skin_dir, name, "sdf", name + ".sdf")
    return p if os.path.isfile(p) else None


def box_sdf(name, sx, sy, h, rgba=(0.55, 0.55, 0.55, 1)):
    col = " ".join(str(v) for v in rgba)
    return ('<?xml version="1.0"?><sdf version="1.5"><model name="%s"><static>true</static><link name="l">'
            '<collision name="c"><geometry><box><size>%f %f %f</size></box></geometry></collision>'
            '<visual name="v"><geometry><box><size>%f %f %f</size></box></geometry>'
            '<material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual></link></model></sdf>'
            % (name, sx, sy, h, sx, sy, h, col, col))


def main():
    rospy.init_node("arena_scene")
    scn = load_scenario(rospy.get_param("~scenario"))
    trajs = build_trajectories(scn)
    rep = validate_scenario(scn, trajs=trajs)
    if not rep.ok:
        rospy.logfatal("scenario %s rejected by the validator: %s", scn.scenario_id, rep)
        sys.exit(2)
    rospy.loginfo("scenario %s validated: %s", scn.scenario_id, rep.achieved)
    import yaml
    raw = yaml.safe_load(open(rospy.get_param("~scenario")))
    arena = raw.get("arena", {}) or {}
    off = np.array(rospy.get_param("~arena_offset", arena.get("offset", [0.0, 0.0])), float)
    rate = float(rospy.get_param("~rate", 50.0))
    frame = rospy.get_param("~frame_id", "odom")
    skin_sdf = rospy.get_param("~actor_sdf", "") or None

    from gazebo_msgs.srv import SpawnModel
    from geometry_msgs.msg import Pose
    from pedsim_msgs.msg import AgentState, AgentStates
    rospy.wait_for_service("/gazebo/spawn_sdf_model")
    spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)

    def do_spawn(name, xml, x, y, z=0.0, yaw=0.0):
        p = Pose()
        p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        r = spawn(name, xml, "", p, "world")
        if not r.success:
            rospy.logfatal("spawn %s failed: %s", name, r.status_message)
            sys.exit(3)

    by_arena = arena.get("occluders_by") == "arena"
    spawn_occ = rospy.get_param("~spawn_occluders", None)
    spawn_occ = (not by_arena) if spawn_occ is None else bool(spawn_occ)
    if by_arena and not spawn_occ:
        from gazebo_msgs.msg import ModelStates
        want = arena.get("occluder_names", {}) or {}
        samp = {q["id"]: q for q in (raw.get("sampled", {}) or {}).get("occluders", [])}
        ok, bad = False, []
        for _ in range(60):
            ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, 30)
            pos = {n: (p.position.x, p.position.y) for n, p in zip(ms.name, ms.pose)}
            bad = []
            for oid, nm in want.items():
                q = samp.get(oid)
                if nm not in pos:
                    bad.append("%s missing" % nm)
                elif q is not None and math.hypot(pos[nm][0] - (q["x"] + off[0]), pos[nm][1] - (q["y"] + off[1])) > 0.05:
                    bad.append("%s at (%.2f,%.2f) expected (%.2f,%.2f)" % (nm, pos[nm][0], pos[nm][1], q["x"] + off[0], q["y"] + off[1]))
            if not bad:
                ok = True
                break
            rospy.sleep(1.0)
        if not ok:
            rospy.logfatal("static occluders from Arena not as in the scene: %s", bad)
            sys.exit(3)
        rospy.loginfo("static occluders spawned by Arena verified in /gazebo/model_states: %s", sorted(want.values()))
    for o in (scn.occluders if spawn_occ else []):
        a = np.array(o.polygon, float)
        lo, hi = a.min(0) + off, a.max(0) + off
        c, sz = (lo + hi) / 2, hi - lo
        do_spawn("occ_" + o.id, box_sdf("occ_" + o.id, sz[0], sz[1], 2.0), c[0], c[1], 1.0)
        rospy.loginfo("occluder %s box %.2fx%.2f at (%.2f,%.2f)", o.id, sz[0], sz[1], c[0], c[1])
    for i, c in enumerate(arena.get("clutter", []) or []):
        cx, cy, sx, sy, h, yaw = [float(v) for v in c]
        do_spawn("clutter_%d" % i, box_sdf("clutter_%d" % i, sx, sy, h, (0.4, 0.3, 0.2, 1)), cx + off[0], cy + off[1], h / 2, yaw)
    names = {}
    for ped in scn.pedestrians:
        nm = "ped%d" % ped.id
        names[ped.id] = nm
        p0 = trajs[ped.id].pos(0.0) + off
        sp = skin_sdf_path(ped.skin, rospy.get_param("~skin_dir", SKIN_DIR)) or skin_sdf
        do_spawn(nm, actor_sdf(nm, sp), p0[0], p0[1], 0.0, 0.0)
        rospy.loginfo("ped%d skin %s -> %s", ped.id, ped.skin, sp or ACTOR_SDF)
    rospy.loginfo("spawned %d pedestrians %s", len(names), sorted(names.values()))

    pub = rospy.Publisher("/pedsim_simulator/simulated_agents", AgentStates, queue_size=1)
    state = {"t0": None}

    def on_go(_msg):
        if state["t0"] is None:
            state["t0"] = rospy.Time.now()
            rospy.loginfo("go: script clock started at sim t=%.3f", state["t0"].to_sec())
    rospy.Subscriber("/scot_arena/go", Empty, on_go)
    last_yaw = {pid: 0.0 for pid in trajs}
    eps = 0.05
    r = rospy.Rate(rate)
    while not rospy.is_shutdown():
        now = rospy.Time.now()
        t = 0.0 if state["t0"] is None else max(0.0, (now - state["t0"]).to_sec())
        msg = AgentStates()
        msg.header.stamp, msg.header.frame_id = now, frame
        for pid, tr in trajs.items():
            p = tr.pos(t) + off
            v = (tr.pos(t + eps) - tr.pos(max(0.0, t - eps))) / (eps + min(eps, t))
            if np.linalg.norm(v) > 0.05:
                last_yaw[pid] = math.atan2(v[1], v[0])
            s = AgentState()
            s.header = msg.header
            s.id, s.type, s.social_state = names[pid], "adult", "walking"
            s.pose.position.x, s.pose.position.y = float(p[0]), float(p[1])
            s.pose.orientation.z, s.pose.orientation.w = math.sin(last_yaw[pid] / 2), math.cos(last_yaw[pid] / 2)
            s.twist.linear.x, s.twist.linear.y = float(v[0]), float(v[1])
            msg.agent_states.append(s)
        pub.publish(msg)
        try:
            r.sleep()
        except rospy.ROSInterruptException:
            break


if __name__ == "__main__":
    main()
