#!/usr/bin/env python3
"""arena_prepare.py: everything arena_scot_run.sh derives from the scene yaml before it launches, in ONE process (the scene yaml is ~300 kB:
it is parsed once here). Runs inside the scot-arena container (/opt/arena_venv/bin/python3), ROS-free.

  arena_prepare.py --scene S.yaml --run-dir R --scen-id ID --lighting P --sf <framework tree> [--map NAME]

Writes into the run dir R (made by arena_scot_run.sh, named after ID = the yaml's scenario_id; another id in the yaml is fatal)
  scene.yaml            copy of the scene
  planner_params.txt    planner_params.derive (the planner settings the adapter mirrors)
  world_info.json       make_world_variant.variant (lighting variant of the map's world) + map, lighting, scene id, robot radius, scene_world
  world/scene.world     THE Gazebo world of the run: the (lighting variant of the) map's world + the scripted scene as <include>s:
                        static clutter `clutter_<id>` and the scripted agents `ped<id>` at their pre-GO poses. Nothing of the scene is spawned later.
  world/<model>/        model.sdf + model.config of every included model (the sdf arena_scene_node builds: clutter_sdf / actor_sdf / agent_model_sdf)
  skins.csv             per pedestrian: kind, the scene's skin, the sdf used, radius, rendered height (skins/skin_table.yaml), skin mode, variant
and prints shell assignments (eval'd by arena_scot_run.sh): MAP WORLD_FILE MODEL_PATH SX SY SYAW GX GY and the planner_params keys.
The pose of an included model is the pose /gazebo/spawn_sdf_model gave it until 2026-12-06: (x, y, z, yaw) applied to the pose of the sdf's top element
(gazebo_ros_api_plugin: initial pose * model pose), so an actor keeps its 0.75 m offset.
Exit 2: bad arguments / unknown map / scene not usable; exit 4: a skin of the scene is not installed (events.txt EXIT_REASON=skin_missing)."""
import argparse
import copy
import csv
import json
import math
import os
import re
import shlex
import shutil
import sys

import numpy as np
import yaml

SD = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SD)


def die(msg, rc=2):
    print("arena_prepare.py: " + msg, file=sys.stderr)
    sys.exit(rc)


def top_pose(xml):
    """Pose (6 floats) of the sdf's top element (<model> / <actor>): its direct <pose> child, zeros when there is none."""
    m = re.search(r"<(model|actor)\b[^>]*>", xml)
    if not m:
        raise ValueError("no <model> / <actor> element")
    depth, pos = 1, m.end()
    for t in re.finditer(r"<(/?)([A-Za-z_][\w:.-]*)\b[^>]*?(/?)>", xml[pos:]):
        close, name, selfclose = t.group(1), t.group(2), t.group(3)
        if close:
            depth -= 1
            if depth == 0:
                break
        elif not selfclose:
            if depth == 1 and name == "pose":
                body = xml[pos + t.end():]
                return [float(v) for v in body[:body.index("<")].split()]
            depth += 1
    return [0.0] * 6


def placed(xml, x, y, z, yaw):
    """World pose string of a model whose sdf is ``xml``, placed at (x, y, z, yaw): the yaw-only placement applied to the sdf's own top pose."""
    px, py, pz, rr, rp, ry = top_pose(xml)
    c, s = math.cos(yaw), math.sin(yaw)
    return "%.9g %.9g %.9g %.9g %.9g %.9g" % (x + c * px - s * py, y + s * px + c * py, z + pz, rr, rp, ry + yaw)


def scene_world(raw, scn, base_world, out_dir, entities, skin_table, skins_csv):
    """Write <out_dir>/scene.world (+ one model dir per scene object) and skins_csv; -> (world path, [model names])."""
    from arena_scene_node import ACTOR_SDF, actor_sdf, agent_model_sdf, clutter_sdf, skin_sdf_path
    from scot_bench.static_layout import clutter_entries
    from scot_bench.trajectory import build_trajectories
    arena = raw.get("arena", {}) or {}
    off = np.array(arena.get("offset", [0.0, 0.0]), float)
    models = []   # (name, sdf xml, x, y, z, yaw)
    for e in clutter_entries(arena):
        if e["form"] != "dict":
            die("list-form clutter entries were retired (2026-12-02): use the dict form")
        nm, xml, z = clutter_sdf(e)
        models.append((nm, xml, e["x"] + off[0], e["y"] + off[1], z, e["yaw"]))
    trajs = build_trajectories(scn, with_pre_roll=True)
    sdf_used = {}
    for ped in scn.pedestrians:
        nm = "ped%d" % ped.id
        p0 = trajs[ped.id].pos_ext(trajs[ped.id].t[0]) + off      # pre-GO pose (invisible from the robot start: validated by the scene node)
        if not ped.is_person:
            if ped.model not in (None, "prim") and not os.path.isfile(ped.model):
                die("%s (kind %s): model file %s not found" % (nm, ped.kind, ped.model))
            xml, z0 = agent_model_sdf(nm, ped)
            models.append((nm, xml, p0[0], p0[1], z0, 0.0))
            continue
        sp = skin_sdf_path(ped.skin, entities)
        sdf_used[ped.id] = sp or ACTOR_SDF
        models.append((nm, actor_sdf(nm, sp), p0[0], p0[1], 0.0, 0.0))
    os.makedirs(out_dir)
    inc = []
    for nm, xml, x, y, z, yaw in models:
        d = os.path.join(out_dir, nm)
        os.mkdir(d)
        ver = (re.search(r'<sdf\s+version="([^"]+)"', xml) or [None, "1.5"])[1]
        open(os.path.join(d, "model.sdf"), "w").write(xml)
        open(os.path.join(d, "model.config"), "w").write('<?xml version="1.0"?>\n<model><name>%s</name><version>1.0</version><sdf version="%s">model.sdf</sdf></model>\n' % (nm, ver))
        inc.append("    <include><uri>%s</uri><pose>%s</pose></include>\n" % (d, placed(xml, x, y, z, yaw)))
    text = open(base_world).read()
    k = text.rindex("</world>")
    world = os.path.join(out_dir, "scene.world")
    open(world, "w").write(text[:k] + "    <!-- scripted scene of this run (arena_prepare.py) -->\n" + "".join(inc) + "  " + text[k:])
    st = raw.get("study") or {}
    with open(skins_csv, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["ped_id", "kind", "skin_scene", "sdf_used", "radius_m", "height_m", "skin_mode", "variant"])
        for p in raw["pedestrians"]:
            i = int(p["id"])
            person = "kind" not in p
            h = skin_table.get(p.get("skin", "")) if person else None
            w.writerow([i, p.get("kind", "person"), p.get("skin", ""), sdf_used.get(i, ""), p.get("radius", ""), h if h is not None else "",
                        st.get("skin_mode", ""), (raw.get("pilot") or {}).get("variant", st.get("variant", ""))])
    return world, [m[0] for m in models]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--scen-id", required=True)
    ap.add_argument("--lighting", default="arena_default")
    ap.add_argument("--map", default="")
    ap.add_argument("--sf", required=True)
    ap.add_argument("--worlds-root", default="/ws/src/arena/simulation-setup/worlds")
    ap.add_argument("--entities", default="/ws/src/arena/simulation-setup/entities/obstacles/dynamic")
    ap.add_argument("--assets", default="/assets/skins")
    a = ap.parse_args()
    import make_world_variant
    import planner_params
    from scot_bench.scenario import scenario_from_dict
    raw = yaml.load(open(a.scene), Loader=yaml.CSafeLoader)
    arena = raw.get("arena", {}) or {}
    scen_id = raw["scenario_id"]
    # map: --map > scene arena.map > scene arena.world > map_empty; the Gazebo world is the map's
    mp = a.map or arena.get("map") or arena.get("world") or "map_empty"
    if not os.path.isfile(os.path.join(a.worlds_root, mp, "map", "map.yaml")):
        die("unknown map %s (no %s/%s/map/map.yaml)" % (mp, a.worlds_root, mp))
    if a.lighting not in make_world_variant.PRESETS:
        die("unknown lighting preset %r (choose from %s)" % (a.lighting, ", ".join(make_world_variant.PRESETS)))
    if arena.get("occluders_by") != "world":
        die("arena.occluders_by must be 'world' (got %r): the occluders are part of the map's Gazebo world" % arena.get("occluders_by"))
    if str(scen_id) != a.scen_id:
        die("the run dir was named after scenario_id %r, the scene yaml says %r" % (a.scen_id, scen_id))
    run_dir = a.run_dir
    shutil.copyfile(a.scene, os.path.join(run_dir, "scene.yaml"))
    # a scene that uses an arena_scot_* skin whose entity or meshes are missing is fatal (the actor would silently fall back to actor1 and the appearance dose would be void)
    bad = []
    for s in sorted({str(p.get("skin", "")) for p in raw.get("pedestrians", []) if str(p.get("skin", "")).startswith("arena_scot_")}):
        e = s[len("arena_"):]
        if not os.path.isfile(os.path.join(SD, "skins", e, "sdf", e + ".sdf")):
            bad.append("skin %s: no %s/skins/%s/sdf/%s.sdf" % (s, SD, e, e))
        elif not os.path.isfile(os.path.join(a.assets, "models", e, "model.config")):
            bad.append("skin %s: no meshes %s/models/%s (assets not synced / not mounted)" % (s, a.assets, e))
    if bad:
        open(os.path.join(run_dir, "events.txt"), "w").write("EXIT_REASON=skin_missing\n")
        die("; ".join(bad), 4)
    pp = planner_params.derive(a.sf, raw)
    open(os.path.join(run_dir, "planner_params.txt"), "w").write(planner_params.shell(pp) + "\n")
    info = make_world_variant.variant(mp, a.lighting, a.worlds_root, mp)
    base_world = os.path.join(info["world_dir"], "worlds", info["world_file"] + ".world")
    tab = {}
    tpath = os.path.join(SD, "skins", "skin_table.yaml")
    if os.path.isfile(tpath):   # skin heights; a missing table leaves height_m empty (warned), a broken one is fatal
        tab = {s["skin_id"]: (s.get("rendered_lit") or {}).get("height_m") for s in yaml.load(open(tpath), Loader=yaml.CSafeLoader)["skins"]}
    else:
        print("WARNING: %s missing: skins.csv height_m empty" % tpath, file=sys.stderr)
    scn = scenario_from_dict(copy.deepcopy(raw))
    world, names = scene_world(raw, scn, base_world, os.path.join(run_dir, "world"), a.entities, tab, os.path.join(run_dir, "skins.csv"))
    info.update(map=mp, world_arg=mp, lighting=a.lighting, scene_id=scen_id, robot_radius=float(pp["ROBOT_R"]), scene_world=world, scene_models=names)
    json.dump(info, open(os.path.join(run_dir, "world_info.json"), "w"), indent=1)
    o = arena.get("offset", [0, 0])
    r = raw["robot"]
    out = {"MAP": mp, "WORLD_FILE": world, "MODEL_PATH": os.path.join(info["world_dir"], "models"),
           "SX": r["start"][0] + o[0], "SY": r["start"][1] + o[1], "SYAW": r["start"][2], "GX": r["goal"][0] + o[0], "GY": r["goal"][1] + o[1]}
    print("\n".join("%s=%s" % (k, shlex.quote(str(v))) for k, v in out.items()))
    print(planner_params.shell(pp))


if __name__ == "__main__":
    main()
