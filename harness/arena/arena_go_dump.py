#!/usr/bin/env python3
"""One-shot dump of the Gazebo world just before GO (runs in the scot-arena container, /opt/arena_venv/bin/python3).

  arena_go_dump.py --out <run dir>/go_model_states.json [--scene scene.yaml --check-clutter]

Writes {wall, sim, models: {name: {p: [x,y,z], q: [x,y,z,w]}}, odom: {...}} of the first /gazebo/model_states and /scot_disc/odom seen now, i.e. the
scene as it stands when the trigger is about to start: robot at its start, clutter in place, pedestrians held at their pre-GO poses.
This is the scene-identity record (harness_speed spec 2026-11-25): two harness versions must produce the same names and poses.

--check-clutter (needs --scene): every `arena.clutter` entry (list and dict form, scot_bench.static_layout) must be in /gazebo/model_states
within --tol m (default 0.02) of its scene pose + arena.offset, and every scripted agent `ped<id>` must exist. Exit 1 and a line `BAD ...` otherwise
(the harness treats that as fatal, the same rule as the scene node's own check after the spawn). The dump file is written first in either case.
"""
import argparse
import json
import math
import sys
import time

import rospy
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--scene", default="")
    ap.add_argument("--check-clutter", action="store_true")
    ap.add_argument("--tol", type=float, default=0.02)
    ap.add_argument("--timeout", type=float, default=20.0)
    a = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node("scot_go_dump", anonymous=True)
    ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, a.timeout)
    od = rospy.wait_for_message("/scot_disc/odom", Odometry, a.timeout)
    models = {n: {"p": [p.position.x, p.position.y, p.position.z], "q": [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]}
              for n, p in zip(ms.name, ms.pose)}
    q = od.pose.pose.orientation
    out = {"wall": time.time(), "sim": rospy.get_time(), "models": dict(sorted(models.items())),
           "odom": {"stamp": od.header.stamp.to_sec(), "p": [od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z], "q": [q.x, q.y, q.z, q.w]}}
    rc, bad = 0, []
    if a.check_clutter:
        import yaml
        from scot_bench.static_layout import clutter_entries, spawn_name
        raw = yaml.safe_load(open(a.scene))
        arena = raw.get("arena", {}) or {}
        off = arena.get("offset", [0.0, 0.0])
        for e in clutter_entries(arena):
            nm = spawn_name(e)
            if nm not in models:
                bad.append("%s missing" % nm)
            elif math.hypot(models[nm]["p"][0] - (e["x"] + off[0]), models[nm]["p"][1] - (e["y"] + off[1])) > a.tol:
                bad.append("%s at (%.3f,%.3f) expected (%.3f,%.3f)" % (nm, models[nm]["p"][0], models[nm]["p"][1], e["x"] + off[0], e["y"] + off[1]))
        for p in raw.get("pedestrians", []) or []:
            if "ped%d" % int(p["id"]) not in models:
                bad.append("ped%d missing" % int(p["id"]))
        out["clutter_check"] = {"ok": not bad, "bad": bad, "tol_m": a.tol}
        rc = 1 if bad else 0
    json.dump(out, open(a.out, "w"), indent=1)
    print("go dump: %d models, odom (%.3f, %.3f)%s" % (len(models), out["odom"]["p"][0], out["odom"]["p"][1], ("; BAD " + "; ".join(bad)) if bad else ("; clutter+agents ok" if a.check_clutter else "")))
    sys.stdout.flush()
    return rc


if __name__ == "__main__":
    sys.exit(main())
