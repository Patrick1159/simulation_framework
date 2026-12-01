#!/usr/bin/env python3
"""build_man_skins.py --man <gazebo_models/actor/meshes> --skins <skin tree>: rebuild the skin files derived from gazebo_models on the
user's machine (2026-12-01). gazebo_models asserts no licence, so these files are not in the published skin archive; every user has
the originals in their own Arena checkout (simulation-setup/gazebo_models/actor/meshes). The steps are exactly those of
build_skins.py --hc --brighten E for these entities (same functions), E read from <skins>/HC_TEXTURES.json:
  scot_anim_walk_man/meshes/walk.dae                  copy of ANIMATION_walking.dae (animation only, not brightened)
  scot_man_blue|green/meshes/SKIN_man_*_shirt.dae      copy, inject the generated sweater / jeans textures (shipped PNGs), brighten
  scot_man_red/meshes/SKIN_man_red_shirt.dae          copy, brighten
  scot_man_{green,red}_s5/meshes/man:SKIN_*_s5.dae    recolour of the original (skins_src.yaml targets), brighten
Then every written file is checked against <skins>/MANIFEST.md5; exit 1 on any mismatch."""
import argparse, hashlib, json, os, re, shutil, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import yaml  # noqa: E402
import build_skins as bs  # noqa: E402  (imports skin_variants, dae_gait, make_hc_textures)

ap = argparse.ArgumentParser(); ap.add_argument("--man", required=True); ap.add_argument("--skins", required=True); a = ap.parse_args()
src = yaml.safe_load(open(os.path.join(bs.SKINS, "skins_src.yaml")))
E = json.load(open(os.path.join(a.skins, "HC_TEXTURES.json")))["brighten"]["emissive_level"]
M = lambda *p: os.path.join(a.skins, "models", *p)
man = lambda s: os.path.join(a.man, s[4:])
written = []


def put(rel, text):
    p = M(rel); os.makedirs(os.path.dirname(p), exist_ok=True); open(p, "w").write(text); written.append(p)


c = src["common"]["walk_man"]
os.makedirs(M("scot_anim_walk_man", "meshes"), exist_ok=True)
shutil.copyfile(man(c["src"]), M("scot_anim_walk_man", "meshes", c["name"])); written.append(M("scot_anim_walk_man", "meshes", c["name"]))
byid = {s["id"]: s for s in src["skins"]}
for s in src["skins"]:
    if not s["entity"].startswith("scot_man_"):
        continue
    if "recolour_of" in s:
        b = byid[s["recolour_of"]]; text = open(man(b["src"])).read()
        new_text = text
        for m in bs.sv.match_materials(bs.sv.list_materials(text), s["materials"]):
            tg = s["target_dE"]; tg = (tg["sweater"] if "sweater" in m["name"] else tg["jeans"]) if isinstance(tg, dict) else tg
            new = bs.sv.find_variant(bs.sv.effective_rgb(m["rgba"]), tg, "de2000", "auto")
            new_text = bs.sv.set_diffuse(new_text, m["effect_id"], new); new_text = bs.set_ambient(new_text, m["effect_id"], new)
        fname = os.path.basename(b["src"]).replace(".dae", "_s5.dae")
    else:
        new_text = open(man(s["src"])).read(); fname = os.path.basename(man(s["src"]))
        if s["pool"] and s["id"] in bs.hc.FLAT:   # hc_flat without regenerating the PNGs (they are in the archive)
            for kind in ("sweater", "jeans"):
                png = "hc_%s_%s.png" % (s["id"], kind)
                if not os.path.isfile(M(s["entity"], "meshes", png)):
                    sys.exit("missing %s (extract the skin archive first)" % M(s["entity"], "meshes", png))
                eid = re.search(r'<effect\b[^>]*\bid="(%s[^"]*)-effect"' % kind, new_text).group(1) + "-effect"
                new_text = bs.inject_texture(new_text, eid, png)
    new_text, _ = bs.brighten_dae(new_text, E)
    put(os.path.join(s["entity"], "meshes", fname), new_text)

want = {}
for l in open(os.path.join(a.skins, "MANIFEST.md5")):
    h, p = l.rstrip("\n").split("  ", 1); want[os.path.join(a.skins, p)] = h
bad = 0
for p in written:
    h = hashlib.md5(open(p, "rb").read()).hexdigest()
    ok = want.get(p) == h; bad += not ok
    print("%s  %s" % ("ok " if ok else "BAD", os.path.relpath(p, a.skins)))
sys.exit(1 if bad else 0)
