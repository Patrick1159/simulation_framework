#!/usr/bin/env python3
"""The GO gate of arena_scot_run.sh (runs in the scot-arena container, /opt/arena_venv/bin/python3), started together with the stack.

  arena_pre_go.py --run-dir R --scene S.yaml --start X Y [--scot-log R/roslaunch_scot_nodes.log] [--timeout 180]

Waits (wall time) until ALL of these hold, each watched from the node's start, none polled through a ROS command-line tool:
  odom            /scot_disc/odom is published
  models          /scot_arena/model_states_20hz reports every `arena.clutter` entry within --tol m (0.02) of its scene pose + arena.offset and every scripted agent `ped<id>`
  perception_ok   /scot/perception_ok has been True (front end + adapter alive)
  appearance, segfirst  (--scot-log, the SCOT front end) the log of the SCOT nodes has their two readiness lines, "[appearance] node running" and "[segfirst] node running"
                  (perception_ok alone does not show that the segmentation node runs: the coarse tracker publishes without it)
  costmap         /static_costmap/costmap_node/costmap/costmap is published (the planner does not solve without it)
  recorder        the rosbag recorder is subscribed to /tf, /scot_disc/odom and /pedsim_simulator/simulated_agents, and both recorded throttle topics have a publisher
Then it checks that the robot stands within 0.6 m of --start and writes into the run dir
  go_model_states.json   {wall, sim, models: {name: {p, q}}, odom, clutter_check}: the scene-identity record, the world as it stands when the trigger is about
                         to start (robot at its start, clutter in place, pedestrians held at their pre-GO poses); two harness versions must give the same names and poses
  perception_ready.txt   `ready perception_ok=<wall s since this node started>` (+ `SCOT appearance and segfirst nodes ready`); arena_metrics.py reads the first line
  static_costmap_info.txt  the grid's MapMetaData
  pre_go.json            wall seconds (since the node's start) at which each condition first held
Exit 0 = GO may fire. Exit 1 = not ready: one line `EXIT_REASON=<reason>` on stdout (not_ready_<missing conditions> | robot_not_at_start) after a line that says what is missing."""
import argparse
import json
import math
import os
import sys
import time

import rosgraph
import rospy
import yaml
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import Bool

from scot_bench.static_layout import clutter_entries, spawn_name

REC_TOPICS = ("/tf", "/scot_disc/odom", "/pedsim_simulator/simulated_agents")
THROTTLED = ("/scot_arena/model_states_20hz", "/scot_arena/static_costmap_3hz")
SCOT_LINES = {"appearance": "[appearance] node running", "segfirst": "[segfirst] node running"}   # SCOT README "Readiness"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--scene", required=True)
    ap.add_argument("--start", type=float, nargs=2, required=True)
    ap.add_argument("--scot-log", default="")
    ap.add_argument("--tol", type=float, default=0.02)
    ap.add_argument("--timeout", type=float, default=180.0)
    a = ap.parse_args(rospy.myargv()[1:])
    t0 = time.monotonic()
    raw = yaml.load(open(a.scene), Loader=yaml.CSafeLoader)
    arena = raw.get("arena", {}) or {}
    off = arena.get("offset", [0.0, 0.0])
    want = {spawn_name(e): (e["x"] + off[0], e["y"] + off[1]) for e in clutter_entries(arena)}
    peds = ["ped%d" % int(p["id"]) for p in raw.get("pedestrians", []) or []]
    rospy.init_node("scot_pre_go")
    st = {"odom": None, "ms": None, "ok_last": None, "grid": None}
    seen = {}

    def mark(k):
        seen.setdefault(k, time.monotonic() - t0)

    def scene_bad(ms):
        pos = {n: (p.position.x, p.position.y) for n, p in zip(ms.name, ms.pose)}
        bad = ["%s missing" % n for n in list(want) + peds if n not in pos]
        return bad + ["%s at (%.3f,%.3f) expected (%.3f,%.3f)" % (n, pos[n][0], pos[n][1], x, y) for n, (x, y) in want.items()
                      if n in pos and math.hypot(pos[n][0] - x, pos[n][1] - y) > a.tol]

    def on_odom(m):
        st["odom"] = m
        mark("odom")

    def on_ms(m):
        st["ms"] = m
        if "models" not in seen and not scene_bad(m):
            mark("models")

    def on_ok(m):
        st["ok_last"] = bool(m.data)
        if m.data:
            mark("perception_ok")

    def on_grid(m):
        if st["grid"] is None:
            st["grid"] = m.info
            mark("costmap")
            grid_sub.unregister()

    rospy.Subscriber("/scot_disc/odom", Odometry, on_odom, queue_size=1)
    rospy.Subscriber("/scot_arena/model_states_20hz", ModelStates, on_ms, queue_size=1)
    rospy.Subscriber("/scot/perception_ok", Bool, on_ok)
    grid_sub = rospy.Subscriber("/static_costmap/costmap_node/costmap/costmap", OccupancyGrid, on_grid, queue_size=1)
    master = rosgraph.Master(rospy.get_name())
    names = ["odom", "models", "perception_ok", "costmap", "recorder"] + (list(SCOT_LINES) if a.scot_log else [])
    clip_pos, t_graph = 0, 0.0
    while not rospy.is_shutdown() and time.monotonic() - t0 < a.timeout and not all(n in seen for n in names):
        if a.scot_log and not all(k in seen for k in SCOT_LINES) and os.path.exists(a.scot_log):
            with open(a.scot_log, errors="replace") as f:      # only the part not read yet (minus a line's length: the line may straddle two reads)
                f.seek(max(0, clip_pos - 40))
                chunk = f.read()
                clip_pos = f.tell()
            for k, line in SCOT_LINES.items():
                if k not in seen and line in chunk:
                    mark(k)
        if "recorder" not in seen and time.monotonic() - t_graph > 0.2:
            t_graph = time.monotonic()
            try:
                pubs, subs, _ = master.getSystemState()
            except Exception:      # master busy: next round
                pubs, subs = [], []
            subs = dict(subs)
            pubs = dict(pubs)
            if all(any(n.startswith("/record") for n in subs.get(t, [])) for t in REC_TOPICS) and all(pubs.get(t) for t in THROTTLED):
                mark("recorder")
        time.sleep(0.02)
    json.dump({"conditions": names, "seen_wall_s": seen}, open(os.path.join(a.run_dir, "pre_go.json"), "w"), indent=1)
    missing = [n for n in names if n not in seen]
    if missing:
        detail = {"perception_ok": "no message" if st["ok_last"] is None else "False", "models": "; ".join(scene_bad(st["ms"])) if st["ms"] is not None else "no message"}
        print("NOT READY after %.0f s: missing %s" % (time.monotonic() - t0, ", ".join("%s (%s)" % (n, detail[n]) if n in detail else n for n in missing)))
        print("EXIT_REASON=not_ready_" + "_".join(missing))
        return 1
    ms, od = st["ms"], st["odom"]
    bad = scene_bad(ms)
    q = od.pose.pose.orientation
    p = od.pose.pose.position
    out = {"wall": time.time(), "sim": rospy.get_time(),
           "models": dict(sorted((n, {"p": [m.position.x, m.position.y, m.position.z], "q": [m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w]})
                                 for n, m in zip(ms.name, ms.pose))),
           "odom": {"stamp": od.header.stamp.to_sec(), "p": [p.x, p.y, p.z], "q": [q.x, q.y, q.z, q.w]},
           "clutter_check": {"ok": not bad, "bad": bad, "tol_m": a.tol}}
    json.dump(out, open(os.path.join(a.run_dir, "go_model_states.json"), "w"), indent=1)
    with open(os.path.join(a.run_dir, "perception_ready.txt"), "w") as f:
        f.write("ready perception_ok=%.1f\n" % seen["perception_ok"] + ("SCOT appearance and segfirst nodes ready\n" if a.scot_log else ""))
    open(os.path.join(a.run_dir, "static_costmap_info.txt"), "w").write(str(st["grid"]) + "\n")
    if bad:      # the scene changed between the first good report and now
        print("scene not as designed just before GO: " + "; ".join(bad))
        print("EXIT_REASON=scene_not_as_designed_at_go")
        return 1
    if math.hypot(p.x - a.start[0], p.y - a.start[1]) >= 0.6:
        print("robot at (%.3f, %.3f), scene start (%.3f, %.3f)" % (p.x, p.y, a.start[0], a.start[1]))
        print("EXIT_REASON=robot_not_at_start")
        return 1
    print("pre-go: %d models (clutter + agents ok), robot at (%.3f, %.3f); ready after %s" % (
        len(ms.name), p.x, p.y, " ".join("%s=%.2f" % (n, seen[n]) for n in sorted(names, key=lambda n: seen[n]))))
    return 0


if __name__ == "__main__":
    rc = main()
    sys.stdout.flush()
    os._exit(rc)      # not sys.exit: rospy's shutdown at interpreter exit takes 0.64 s, and GO waits for this process (its files are written and closed)
