#!/usr/bin/env python3
"""Scripted scene for the SCOT closed loop in Arena (ROS node, runs in the scot-arena container).

Reads a scot_bench scenario YAML and
  1. spawns the scripted pedestrians as Gazebo actors (Arena's `actor1` skin, same skin for every pedestrian
     unless the scenario lists a different `skin_model`), named ``ped<id>``, with PedsimGazeboActorPlugin
     (the plugin matches AgentState.id == actor model name; collision plugin dropped: the walk is open loop),
  2. spawns the static clutter (`arena.clutter`, dict form) as Gazebo static models,
  3. publishes the pedestrians on /pedsim_simulator/simulated_agents (pedsim_msgs/AgentStates, string ids
     ``ped<id>``) at ~rate Hz of SIM time: pose AND twist of the scripted trajectory (the twist is the ACTUAL velocity: 0 while a
     pedestrian is held, the derivative of the trajectory otherwise; before 2026-11-08 it was the planned velocity, also while held).
     Pedestrians never wait in view: a pedestrian is held at its pre-go pose, which the validator guarantees to be invisible from the robot
     start pose (FOV / depth / occlusion), until its sync group is released (start clocks below). The start clocks start at GO
     (/scot_arena/go, std_msgs/Empty; GO = the robot's start). There is no pre-roll (retired 2026-12-02): a scene with `pre_roll` is rejected.
     After the end of the scripted trajectory a pedestrian keeps walking with its last velocity (it does not stop in view).
Non-human scripted agents (2026-11-21, scene type I10; PedSpec.kind != person: robot / cart / box / ...): same trajectory, clock and AgentState
     as a pedestrian, name ``ped<id>`` (every consumer that filters ``ped*`` keeps working), AgentState.type = kind (the actor plugin only reacts to
     actor names). Spawned as a NON-static model with gravity off and NO collision element (visual only, like the pedestrians: collisions are
     evaluated from GT): ``model: prim`` (default) = one box ``size`` at z = h/2, or ``model: <path.sdf>`` (a dropped-in model: its root <model name>
     is replaced, <static> forced false, <collision> elements removed, gravity off, spawned with its origin on the floor). Motion: every loop tick a
     gazebo_msgs/ModelState (pose + twist, reference_frame world) goes to /gazebo/set_model_state from the SAME trajectory sample as the AgentState.
Arena's own pedsim keeps publishing its (here: no) background agents on the same topic; ids do not clash
(PedsimGazeboActorPlugin only reacts to its own id).
Static occluders: the scene yaml must have `arena.occluders_by: world` (the occluder polygons are part of the Gazebo world, own map): the node neither
spawns nor verifies them. Any other value is rejected (the `arena` mode and the box fallback were retired 2026-12-02; every scene of scenes/fb is `world`).
Pedestrian skin: PedSpec.skin `arena_<name>` -> Arena dynamic entity `<name>/sdf/<name>.sdf` (~skin_dir); unknown skin -> ~actor_sdf / actor1.
Parameter: ~scenario (the scene yaml path); everything else is constant (rate 50 Hz, frame odom, scenario `arena.offset`, Arena's actor1 / skin sdf).
Static layer (scot_bench.static_layout): `arena.clutter` entries in dict form {id, shape: box|cyl, x, y, yaw, sx, sy | r, h, cls, occludes, color, role}: boxes and
     cylinders spawned as static models ``clutter_<id>``, verified in /gazebo/model_states (pose within 0.02 m, fatal otherwise). The list form
     [cx, cy, sx, sy, h, yaw] was retired 2026-12-02 (no scene of scenes/fb has it) and is rejected.
Start clocks (plan 4.4). Every agent has a local clock tau (its trajectory is `timed`: samples at tau0 + k*dt, onset tau_on, held at the first
     sample before). Scene yaml per pedestrian: `start: {sync_group: g, s_trigger_m: s*, tau_trigger_s: tau*}`. tau(g) = tau* + (t_sim - T_f(g)) from the
     moment T_f(g) the robot's progress s(t) first reaches s*; before T_f the agent is held at its first sample (invisible by the study design).
     s(t) = running maximum of the projection of /scot_disc/odom onto the start -> goal segment; T_f is the linear interpolation between the odom samples
     around the crossing. A trigger that is never reached stays held: there is DELIBERATELY NO time-out fallback (a fallback start would change what the
     episode means). Requires a start block on every agent and tau_on >= tau* (checked at start-up). The `time` start mode was retired 2026-12-02.
     The latched /scot_arena/triggers (std_msgs/String, JSON, republished at every fire; recorded in the bag) carries t_go and per group {s_trigger_m,
     tau_trigger_s, agents, fired, T_f, s_fire} (sim seconds).
`study.held_onset: true` (scene yaml) is passed to the validator as ``held_onset=True`` (an onset after GO is accepted when the held pose is invisible).
"""
import math
import os
import re
import sys

import numpy as np

from scot_bench.scenario import load_scenario
from scot_bench.static_layout import clutter_entries, spawn_name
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


KIND_COLORS = {"robot": (0.15, 0.15, 0.2, 1), "cart": (0.6, 0.45, 0.25, 1), "box": (0.75, 0.6, 0.4, 1)}


def moving_box_sdf(name, sx, sy, h, rgba):
    """Visual-only moving box: non-static, gravity off, no collision element; moved by /gazebo/set_model_state."""
    col = " ".join(str(v) for v in rgba)
    return ('<?xml version="1.0"?><sdf version="1.5"><model name="%s"><static>false</static><link name="l"><gravity>false</gravity>'
            '<inertial><mass>1</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>'
            '<visual name="v"><geometry><box><size>%f %f %f</size></box></geometry>'
            '<material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual></link></model></sdf>'
            % (name, sx, sy, h, col, col))


def dropped_model_sdf(name, sdf_text):
    """A user-supplied SDF as a scripted agent: root <model name> replaced by ``name``, <static> forced false, every <collision> removed, gravity off on every link."""
    s = re.sub(r'(<model\s+name=")[^"]*(")', r'\g<1>%s\g<2>' % name, sdf_text, count=1)
    s = re.sub(r'<static>\s*(?:true|1)\s*</static>', '<static>false</static>', s)
    s = re.sub(r'<collision\b.*?</collision>', '', s, flags=re.S)
    s = re.sub(r'<gravity>[^<]*</gravity>', '', s)
    return re.sub(r'(<link\b[^>]*[^/]>)', r'\g<1><gravity>false</gravity>', s)


def agent_model_sdf(name, ped, sdf_text=None):
    """SDF + spawn height of a non-person agent (PedSpec.kind != person)."""
    if ped.model not in (None, "prim"):
        return dropped_model_sdf(name, sdf_text if sdf_text is not None else open(ped.model).read()), 0.0
    sx, sy, h = ped.size
    return moving_box_sdf(name, sx, sy, h, tuple(ped.color) if ped.color is not None else KIND_COLORS.get(ped.kind, (0.5, 0.5, 0.5, 1))), h / 2.0


HELD = -1e9            # script time of an agent that has not started: every trajectory is held at its first sample (velocity 0)


def cyl_sdf(name, r, h, rgba=(0.4, 0.3, 0.2, 1)):
    """Static cylinder (collision + visual), centre at the model origin (spawn z = h/2)."""
    col = " ".join(str(v) for v in rgba)
    return ('<?xml version="1.0"?><sdf version="1.5"><model name="%s"><static>true</static><link name="l">'
            '<collision name="c"><geometry><cylinder><radius>%f</radius><length>%f</length></cylinder></geometry></collision>'
            '<visual name="v"><geometry><cylinder><radius>%f</radius><length>%f</length></cylinder></geometry>'
            '<material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual></link></model></sdf>'
            % (name, r, h, r, h, col, col))


def clutter_sdf(e):
    """(model name, sdf xml, spawn z) of a normalised static_layout entry."""
    nm = spawn_name(e)
    col = tuple(e["color"]) if e.get("color") is not None else (0.4, 0.3, 0.2, 1)
    if e["shape"] == "cyl":
        return nm, cyl_sdf(nm, e["r"], e["h"], col), e["h"] / 2
    return nm, box_sdf(nm, e["sx"], e["sy"], e["h"], col), e["h"] / 2


def route_progress(xy, start_xy, goal_xy):
    """Progress along the start -> goal segment [m]: projection of xy, clipped to [0, length]."""
    a, b, p = (np.asarray(v, float)[:2] for v in (start_xy, goal_xy, xy))
    ab = b - a
    L = float(np.linalg.norm(ab))
    return float(np.clip(((p - a) @ ab) / L, 0.0, L)) if L > 0 else 0.0


class StartClocks(object):
    """Per sync group agent clocks (ROS-free). groups = {name: {"s_trigger_m": s*, "tau_trigger_s": tau*, "agents": [ids]}}.
    `on_odom(t, xy)` (sim time, world xy) updates the monotone progress and latches T_f(g) = the first time s(t) >= s*, linearly interpolated between
    the odom samples around the crossing (never before t_go). `tau(t_sim, g)`: the group's script time, HELD before T_f, tau* + (t_sim - T_f) after.
    Nothing ever starts a group on a time-out."""

    def __init__(self, start_xy, goal_xy, groups):
        self.start_xy, self.goal_xy = np.asarray(start_xy, float)[:2], np.asarray(goal_xy, float)[:2]
        self.groups = {g: dict(v) for g, v in groups.items()}
        for g, v in self.groups.items():
            if not float(v["s_trigger_m"]) > 0.0:
                raise ValueError("group %s: s_trigger_m must be > 0 (progress 0 is not an event: the robot has not moved), got %r" % (g, v["s_trigger_m"]))
        self.t_go = None
        self.s = 0.0                    # monotone progress [m]
        self._prev = None               # (t, s) of the previous odom sample after GO
        self.fired = {}                 # g -> {"T_f", "s_fire"}

    def set_go(self, t_go):
        self.t_go = float(t_go)

    def on_odom(self, t, xy):
        """Feed one odometry sample; returns the names of the groups that fire on it."""
        if self.t_go is None or t < self.t_go:
            return []
        s_new = max(self.s, route_progress(xy, self.start_xy, self.goal_xy))
        t_prev, s_prev = self._prev if self._prev is not None else (self.t_go, 0.0)
        fired = []
        for g, v in self.groups.items():
            s_star = float(v["s_trigger_m"])
            if g in self.fired or s_new < s_star:
                continue
            frac = (s_star - s_prev) / (s_new - s_prev) if s_new > s_prev else 1.0
            T_f = t_prev + min(max(frac, 0.0), 1.0) * (t - t_prev)
            self.fired[g] = {"T_f": float(T_f), "s_fire": float(s_new)}
            fired.append(g)
        self.s = s_new
        self._prev = (t, s_new)
        return fired

    def tau(self, t_sim, g):
        f = self.fired.get(g)
        return HELD if f is None else float(self.groups[g]["tau_trigger_s"]) + (t_sim - f["T_f"])

    def report(self):
        """JSON-able state for /scot_arena/triggers."""
        return {"mode": "progress", "t_go": self.t_go, "start_xy": self.start_xy.tolist(), "goal_xy": self.goal_xy.tolist(),
                "route_len_m": float(np.linalg.norm(self.goal_xy - self.start_xy)), "progress_m": self.s,
                "groups": {g: dict(v, fired=g in self.fired, T_f=self.fired.get(g, {}).get("T_f"), s_fire=self.fired.get(g, {}).get("s_fire"))
                           for g, v in self.groups.items()}}


def agent_groups(raw, trajs):
    """({agent id: group}, {group: {"s_trigger_m", "tau_trigger_s", "agents"}}) from the scene's per-pedestrian `start` blocks; ValueError when a
    block is malformed or the members of a group disagree on s* / tau*. Agents without a start block are simply absent from the first dict."""
    of, groups = {}, {}
    for p in raw.get("pedestrians", []) or []:
        st = p.get("start")
        if st is None:
            continue
        pid = int(p["id"])
        for k in ("sync_group", "s_trigger_m", "tau_trigger_s"):
            if k not in st:
                raise ValueError("pedestrian %d: start block needs %s" % (pid, k))
        g, s_star, tau_star = str(st["sync_group"]), float(st["s_trigger_m"]), float(st["tau_trigger_s"])
        d = groups.setdefault(g, {"s_trigger_m": s_star, "tau_trigger_s": tau_star, "agents": []})
        if abs(d["s_trigger_m"] - s_star) > 1e-9 or abs(d["tau_trigger_s"] - tau_star) > 1e-9:
            raise ValueError("sync group %s: members disagree on s_trigger_m / tau_trigger_s" % g)
        d["agents"].append(pid)
        of[pid] = g
    return of, groups


def check_progress_scene(scene_agents, of, groups, trajs, tol=1e-6):
    """Progress-mode requirements (plan 4.4 constraint 1); returns a list of problems (empty = ok): a start block on every agent, tau_on >= tau* - tol
    (the node passes tol = the scene's dt: the onset of a sampled trajectory is quantised to its grid)."""
    bad = []
    for pid in scene_agents:
        if pid not in of:
            bad.append("agent %d has no start block" % pid)
            continue
        on = float(trajs[pid].onset)
        if on < groups[of[pid]]["tau_trigger_s"] - tol:
            bad.append("agent %d: onset %.3f s < tau_trigger_s %.3f s (it would already move when its group is released)" % (pid, on, groups[of[pid]]["tau_trigger_s"]))
    return bad


def main():
    import json
    import rospy
    from std_msgs.msg import Empty, String
    from nav_msgs.msg import Odometry
    rospy.init_node("arena_scene")
    scn = load_scenario(rospy.get_param("~scenario"))
    import yaml
    raw = yaml.safe_load(open(rospy.get_param("~scenario")))
    study = raw.get("study", {}) or {}
    for p in scn.pedestrians:
        if float((p.trajectory or {}).get("pre_roll", 0.0) or 0.0) != 0.0:
            rospy.logfatal("pedestrian %d has pre_roll: the pre-roll protocol was retired (2026-12-02)", p.id)
            sys.exit(2)
    arena = raw.get("arena", {}) or {}
    if arena.get("occluders_by") != "world":
        rospy.logfatal("arena.occluders_by must be 'world' (got %r): the `arena` mode and the box fallback were retired (2026-12-02)", arena.get("occluders_by"))
        sys.exit(2)
    trajs = build_trajectories(scn, with_pre_roll=True)      # one grid from -max(pre_roll) (= from the first sample: no scene has a pre_roll); a pedestrian is held at its first sample until its onset
    vkw = {"held_onset": True} if study.get("held_onset") else {}
    rep = validate_scenario(scn, trajs=trajs, **vkw)
    if not rep.ok:
        rospy.logfatal("scenario %s rejected by the validator: %s", scn.scenario_id, rep)
        sys.exit(2)
    rospy.loginfo("scenario %s validated: %s", scn.scenario_id, rep.achieved)
    off = np.array(arena.get("offset", [0.0, 0.0]), float)
    rate, frame = 50.0, "odom"
    try:
        of, groups = agent_groups(raw, trajs)
    except ValueError as ex:
        rospy.logfatal("start blocks: %s", ex)
        sys.exit(2)
    bad = check_progress_scene([p.id for p in scn.pedestrians], of, groups, trajs, tol=scn.dt + 1e-9)
    if bad:
        rospy.logfatal("the progress start clocks are not possible for scene %s: %s", scn.scenario_id, "; ".join(bad))
        sys.exit(2)
    clocks = StartClocks(np.array(scn.robot.start[:2], float) + off, np.array(scn.robot.goal[:2], float) + off, groups)
    rospy.loginfo("start clocks: sync groups %s", {g: (v["s_trigger_m"], v["tau_trigger_s"], v["agents"]) for g, v in groups.items()})

    from gazebo_msgs.srv import SpawnModel
    from geometry_msgs.msg import Pose
    from gazebo_msgs.msg import ModelState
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

    rospy.loginfo("occluders_by world: the %d occluder polygons are part of the Gazebo world (not spawned, not verified here)", len(scn.occluders))
    clutter = clutter_entries(arena)
    if any(e["form"] != "dict" for e in clutter):
        rospy.logfatal("list-form clutter entries were retired (2026-12-02): use the dict form")
        sys.exit(2)
    for e in clutter:
        nm, xml, z = clutter_sdf(e)
        do_spawn(nm, xml, e["x"] + off[0], e["y"] + off[1], z, e["yaw"])
    if clutter:
        rospy.loginfo("spawned %d clutter objects (%s)", len(clutter), {c: sum(1 for e in clutter if e["cls"] == c) for c in sorted(set(e["cls"] for e in clutter))})
    dict_form = clutter
    if dict_form:     # verify the objects in Gazebo (pose within 0.02 m)
        from gazebo_msgs.msg import ModelStates
        bad = []
        for _ in range(30):
            ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, 30)
            pos = {n: (p.position.x, p.position.y) for n, p in zip(ms.name, ms.pose)}
            bad = []
            for e in dict_form:
                nm = spawn_name(e)
                if nm not in pos:
                    bad.append("%s missing" % nm)
                elif math.hypot(pos[nm][0] - (e["x"] + off[0]), pos[nm][1] - (e["y"] + off[1])) > 0.02:
                    bad.append("%s at (%.3f,%.3f) expected (%.3f,%.3f)" % (nm, pos[nm][0], pos[nm][1], e["x"] + off[0], e["y"] + off[1]))
            if not bad:
                break
            rospy.sleep(0.5)
        if bad:
            rospy.logfatal("clutter not as in the scene: %s", bad)
            sys.exit(3)
        rospy.loginfo("clutter verified in /gazebo/model_states: %d dict-form objects within 0.02 m", len(dict_form))
    names = {}
    loaded_skins = set()
    for ped in scn.pedestrians:
        nm = "ped%d" % ped.id
        names[ped.id] = nm
        p0 = trajs[ped.id].pos_ext(trajs[ped.id].t[0]) + off      # pre-go pose (invisible, validated)
        if not ped.is_person:
            if ped.model not in (None, "prim") and not os.path.isfile(ped.model):
                rospy.logfatal("%s (kind %s): model file %s not found", nm, ped.kind, ped.model)
                sys.exit(3)
            xml, z0 = agent_model_sdf(nm, ped)
            do_spawn(nm, xml, p0[0], p0[1], z0, 0.0)
            rospy.loginfo("%s kind %s model %s size %s (visual only, moved by /gazebo/set_model_state)", nm, ped.kind, ped.model or "prim", ped.size)
            continue
        sp = skin_sdf_path(ped.skin)
        do_spawn(nm, actor_sdf(nm, sp), p0[0], p0[1], 0.0, 0.0)
        rospy.loginfo("ped%d skin %s -> %s", ped.id, ped.skin, sp or ACTOR_SDF)
        # gzserver crashed (boost::lock_error in pthread_mutex_lock, exit 134) when several DIFFERENT skin meshes were spawned < 1 s apart (skins probe 2026-11-22, harness/arena/scot/skins):
        # after the first spawn of every distinct skin file wait for Gazebo to finish loading it (repeats of a cached skin need no wait)
        if sp and "/scot_" in sp and sp not in loaded_skins:
            loaded_skins.add(sp)
            rospy.sleep(1.5)
    rospy.loginfo("spawned %d scripted agents %s (non-human: %s)", len(names), sorted(names.values()),
                  sorted(names[p.id] for p in scn.pedestrians if not p.is_person))

    pub = rospy.Publisher("/pedsim_simulator/simulated_agents", AgentStates, queue_size=1)
    movers = {p.id: p for p in scn.pedestrians if not p.is_person}
    set_state_pub = rospy.Publisher("/gazebo/set_model_state", ModelState, queue_size=10) if movers else None
    for pid, tr in trajs.items():
        rospy.loginfo("ped%d pre-go pose (%.2f, %.2f), onset at t=%.2f s (GO = 0)", pid, *(tr.xy[0] + off), tr.onset)
    trig_pub = rospy.Publisher("/scot_arena/triggers", String, queue_size=10, latch=True)
    trig_pub.publish(String(json.dumps(clocks.report())))
    state = {"t_go": None}

    def on_go(_msg):
        now = rospy.Time.now()
        state["t_go"] = now
        clocks.set_go(now.to_sec())
        rospy.loginfo("go: script clock started at sim t=%.3f", now.to_sec())

    def on_odom(m):
        p = m.pose.pose.position
        for g in clocks.on_odom(m.header.stamp.to_sec(), (p.x, p.y)):
            f = clocks.fired[g]
            rospy.loginfo("trigger %s fired: T_f = sim %.3f (t_go + %.3f s, nominal %.3f s), progress %.3f m (s* = %.3f m)", g, f["T_f"],
                          f["T_f"] - state["t_go"].to_sec(), groups[g]["tau_trigger_s"], f["s_fire"], groups[g]["s_trigger_m"])

    fired_pub_n = [0]

    def publish_triggers():
        if len(clocks.fired) != fired_pub_n[0]:
            fired_pub_n[0] = len(clocks.fired)
            trig_pub.publish(String(json.dumps(clocks.report())))
    rospy.Subscriber("/scot_arena/go", Empty, on_go)
    rospy.Subscriber("/scot_disc/odom", Odometry, on_odom, queue_size=50)
    last_yaw = {pid: 0.0 for pid in trajs}
    z_of = {pid: (0.0 if q.model not in (None, "prim") else q.size[2] / 2.0) for pid, q in movers.items()}
    r = rospy.Rate(rate)
    while not rospy.is_shutdown():
        now = rospy.Time.now()
        t_sim = now.to_sec()
        t_go = None if state["t_go"] is None else state["t_go"].to_sec()
        publish_triggers()
        msg = AgentStates()
        msg.header.stamp, msg.header.frame_id = now, frame
        for pid, tr in trajs.items():
            t = HELD if t_go is None else clocks.tau(t_sim, of[pid])      # before GO every pedestrian is held
            p = tr.pos_ext(t) + off
            v = tr.vel(t)
            if np.linalg.norm(v) > 0.05:
                last_yaw[pid] = math.atan2(v[1], v[0])
            s = AgentState()
            s.header = msg.header
            s.id, s.type, s.social_state = names[pid], ("adult" if pid not in movers else movers[pid].kind), "walking"
            s.pose.position.x, s.pose.position.y = float(p[0]), float(p[1])
            s.pose.orientation.z, s.pose.orientation.w = math.sin(last_yaw[pid] / 2), math.cos(last_yaw[pid] / 2)
            s.twist.linear.x, s.twist.linear.y = float(v[0]), float(v[1])
            msg.agent_states.append(s)
            if pid in movers:      # same trajectory sample as the AgentState above
                ms = ModelState()
                ms.model_name, ms.reference_frame = names[pid], "world"
                ms.pose.position.x, ms.pose.position.y, ms.pose.position.z = float(p[0]), float(p[1]), z_of[pid]
                ms.pose.orientation.z, ms.pose.orientation.w = math.sin(last_yaw[pid] / 2), math.cos(last_yaw[pid] / 2)
                ms.twist.linear.x, ms.twist.linear.y = float(v[0]), float(v[1])
                set_state_pub.publish(ms)
        pub.publish(msg)
        try:
            r.sleep()
        except rospy.ROSInterruptException:
            break


if __name__ == "__main__":
    main()
