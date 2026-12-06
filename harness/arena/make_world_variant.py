#!/usr/bin/env python3
"""Lighting variants of an Arena Gazebo world as COPIED world dirs (the pinned arena-simulation-setup originals are never edited).

  make_world_variant.py --world NAME|PATH --lighting PRESET [--root /ws/src/arena/simulation-setup/worlds] [--map MAP]
Prints ONE json line on stdout: {"world_file": <world name>, "world_dir": <its dir: the world is <world_dir>/worlds/<world_file>.world>, "variant": bool, ...scene info}
(arena_prepare.py calls variant() directly).
The variant dir `<root>/scot_<world>__<preset>/` holds
    worlds/<same name>.world      rewritten <scene> (ambient/shadows/background) and sun cast_shadows; other files in worlds/ symlinked
    models -> <source world dir>/models   (GAZEBO_MODEL_PATH of the run = <world_dir>/models; hospital/rooms1 link on to ../../gazebo_models)
(the .world inside is named after the variant dir). The map (map yaml/png) stays the original one.

--world: an Arena world name (dir under --root with worlds/<name>.world), an Arena-style world dir path (contains worlds/*.world), or a path to a
single .world file (then --map names the world dir whose models/ are used).
Presets (see the table in docker/arena/README.md, "Maps, worlds, lighting"):
  arena_default  the world exactly as shipped (no copy; world_file = the original name; EXCEPT arena_rooms1: copy with a repaired models path)
  dark           ambient 0 0 0, shadows off, directional sun kept (this IS the shipped map_empty look; for other worlds it darkens them)
  lit            ambient 0.4, directional sun diffuse 0.8 kept/added, shadows OFF
  lit_shadows    as lit with shadows ON (render cost: Gazebo/ogre shadow pass in llvmpipe)
  lit_bright     ambient 0.7, shadows off (the Arena actor skins are dark: brighter crops for CLIP)
Creation is atomic and idempotent (parallel runs may call it at the same time)."""
import argparse
import hashlib
import json
import os
import re
import shutil
import sys

PRESETS = {
    "arena_default": None,
    "dark": {"ambient": "0 0 0 1", "shadows": 0, "background": None},
    "lit": {"ambient": "0.4 0.4 0.4 1", "shadows": 0, "background": "0.7 0.7 0.7 1"},
    "lit_shadows": {"ambient": "0.4 0.4 0.4 1", "shadows": 1, "background": "0.7 0.7 0.7 1"},
    "lit_bright": {"ambient": "0.7 0.7 0.7 1", "shadows": 0, "background": "0.7 0.7 0.7 1"},
}
SUN = ("    <light name='scot_sun' type='directional'>\n      <cast_shadows>%d</cast_shadows>\n      <pose>0 0 10 0 -0 0</pose>\n"
       "      <diffuse>0.8 0.8 0.8 1</diffuse>\n      <specular>0.2 0.2 0.2 1</specular>\n      <direction>-0.5 0.1 -0.9</direction>\n    </light>\n")


def md5(p):
    return hashlib.md5(open(p, "rb").read()).hexdigest()


def scene_info(text):
    """ambient / shadows / background of the world text + directional lights, for the run record"""
    m = re.search(r"<scene>(.*?)</scene>", text, re.S)
    sc = m.group(1) if m else ""
    g = lambda tag: (re.search(r"<%s>\s*([^<]*?)\s*</%s>" % (tag, tag), sc) or [None, None])[1]
    lights = re.findall(r"<light\s+name=['\"]([^'\"]+)['\"]\s+type=['\"]directional['\"]", text)
    return {"ambient": g("ambient"), "shadows": g("shadows"), "background": g("background"),
            "directional_lights": lights, "includes_model_sun": "model://sun" in text,
            "physics_max_step": (re.search(r"<max_step_size>\s*([^<]*?)\s*</max_step_size>", text) or [None, None])[1]}


def patch(text, p):
    scene = "      <ambient>%s</ambient>\n      <shadows>%d</shadows>\n" % (p["ambient"], p["shadows"])
    m = re.search(r"<scene>(.*?)</scene>", text, re.S)
    if m:
        body = m.group(1)
        body = re.sub(r"<ambient>.*?</ambient>", "<ambient>%s</ambient>" % p["ambient"], body, flags=re.S) if "<ambient>" in body else "\n      <ambient>%s</ambient>" % p["ambient"] + body
        body = re.sub(r"<shadows>.*?</shadows>", "<shadows>%d</shadows>" % p["shadows"], body, flags=re.S) if "<shadows>" in body else body + "<shadows>%d</shadows>\n    " % p["shadows"]
        if p["background"]:
            body = re.sub(r"<background>.*?</background>", "<background>%s</background>" % p["background"], body, flags=re.S) if "<background>" in body else body + "<background>%s</background>\n    " % p["background"]
        text = text[:m.start(1)] + body + text[m.end(1):]
    else:
        bg = "      <background>%s</background>\n" % p["background"] if p["background"] else ""
        text = re.sub(r"(<world\b[^>]*>)", lambda mm: mm.group(1) + "\n    <scene>\n" + scene + bg + "    </scene>\n", text, count=1)
    # the sun: cast_shadows follows the preset; a directional light is added when the world has neither one nor model://sun
    text = re.sub(r"(<light\s+name=['\"][^'\"]+['\"]\s+type=['\"]directional['\"]>\s*<cast_shadows>)\s*\d\s*(</cast_shadows>)",
                  lambda mm: mm.group(1) + str(p["shadows"]) + mm.group(2), text)
    if not re.search(r"type=['\"]directional['\"]", text) and "model://sun" not in text:
        text = re.sub(r"(<world\b[^>]*>)", lambda mm: mm.group(1) + "\n" + SUN % p["shadows"], text, count=1)
    return text


def resolve(world, root, map_name):
    """-> (src_world_file, src_models_dir, base_name)"""
    if os.path.isfile(world) and world.endswith(".world"):
        mdir = os.path.join(root, map_name or "", "models")
        return os.path.abspath(world), mdir, os.path.splitext(os.path.basename(world))[0]
    d = world if os.path.isdir(world) else os.path.join(root, world)
    wd = os.path.join(d, "worlds")
    cand = os.path.join(wd, os.path.basename(os.path.normpath(d)) + ".world")
    if not os.path.isfile(cand):
        fs = [f for f in (os.listdir(wd) if os.path.isdir(wd) else []) if f.endswith(".world")]
        if len(fs) != 1:
            sys.exit("cannot resolve world %r: need %s or exactly one *.world in %s" % (world, cand, wd))
        cand = os.path.join(wd, fs[0])
    return cand, os.path.join(d, "models"), os.path.basename(os.path.normpath(d))


def variant(world, lighting, root="/ws/src/arena/simulation-setup/worlds", map_name=""):
    """Make the variant dir when the preset needs one; -> the info dict (world_file, world_dir, variant, scene, world_md5, ...)."""
    if lighting not in PRESETS:
        sys.exit("unknown lighting preset %r (choose from %s)" % (lighting, ", ".join(PRESETS)))
    src, models, base = resolve(world, root, map_name)
    text = open(src).read()
    info = {"source_world": src, "source_md5": md5(src), "lighting": lighting, "source_scene": scene_info(text)}
    in_root = os.path.dirname(os.path.dirname(os.path.dirname(src))) == os.path.abspath(root)
    # arena_rooms1 ships `models/models -> ../../gazebo_models`, a DANGLING link (it resolves to worlds/gazebo_models, the shared dir is
    # simulation-setup/gazebo_models): GAZEBO_MODEL_PATH=<world>/models then lacks model://arena_rooms1 and Gazebo renders an EMPTY world
    # (black frames, found 2026-11-07). The copy points `models` at the shared gazebo_models dir.
    nested = False
    inner = os.path.join(models, "models")
    shared = os.path.join(os.path.dirname(os.path.abspath(root)), "gazebo_models")
    if os.path.islink(inner) and not os.path.exists(inner) and os.path.isdir(shared):
        models, nested = shared, True
    info["models_path_fixed"] = bool(nested)
    if PRESETS[lighting] is None and in_root and not nested:
        info.update(world_file=base, variant=False, world_dir=os.path.dirname(os.path.dirname(src)), scene=info["source_scene"], world_md5=info["source_md5"])
        return info
    name = "scot_%s__%s" % (base, lighting)
    out = os.path.join(root, name)
    new = text if PRESETS[lighting] is None else patch(text, PRESETS[lighting])
    wfile = os.path.join(out, "worlds", name + ".world")
    want = os.path.relpath(os.path.abspath(models), out)
    ok = (os.path.isfile(wfile) and open(wfile).read() == new and os.path.islink(os.path.join(out, "models"))
          and os.readlink(os.path.join(out, "models")) == want)
    if not ok:
        tmp = out + ".tmp%d" % os.getpid()
        shutil.rmtree(tmp, ignore_errors=True)
        os.makedirs(os.path.join(tmp, "worlds"))
        for f in os.listdir(os.path.dirname(src)):               # meshes next to the .world (map_empty: map.dae)
            if f != os.path.basename(src):
                os.symlink(os.path.relpath(os.path.join(os.path.dirname(src), f), os.path.join(tmp, "worlds")), os.path.join(tmp, "worlds", f))
        os.symlink(os.path.relpath(os.path.abspath(models), tmp), os.path.join(tmp, "models"))   # relative: the dir is made on the host or in the container (/ws)
        open(os.path.join(tmp, "worlds", name + ".world"), "w").write(new)
        shutil.rmtree(out, ignore_errors=True)
        try:
            os.rename(tmp, out)
        except OSError:                                          # a parallel run won the race
            shutil.rmtree(tmp, ignore_errors=True)
    info.update(world_file=name, variant=True, world_dir=out, scene=scene_info(open(wfile).read()), world_md5=md5(wfile), models=os.path.abspath(models))
    return info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    ap.add_argument("--lighting", default="arena_default")
    ap.add_argument("--root", default="/ws/src/arena/simulation-setup/worlds")
    ap.add_argument("--map", default="")
    a = ap.parse_args()
    print(json.dumps(variant(a.world, a.lighting, a.root, a.map)))


if __name__ == "__main__":
    main()
