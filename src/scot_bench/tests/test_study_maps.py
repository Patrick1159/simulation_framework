"""Acceptance tests of the study maps M1-M4 (scene_build_plan.md section 2.3 a-f) and of install_worlds.sh.
Laptop only: numpy, scipy, PIL, yaml, bash. Reads the committed files under harness/arena/scot/worlds and the generator harness/arena/scot/study."""
import json
import os
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SF = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
ARENA = os.path.join(SF, "harness", "arena")
SCOT = os.path.join(ARENA, "scot")
WORLDS = os.path.join(SCOT, "worlds")
sys.path.insert(0, os.path.join(SCOT, "study"))
sys.path.insert(0, SCOT)

import make_study_maps as G   # noqa: E402
import map_check as MC        # noqa: E402

NAMES = [b().name for b in G.BUILDERS]
RES = 0.05
ROBOT_R = 0.25


def structure(name):
    return json.load(open(os.path.join(WORLDS, name, "structure.json")))


def occ_map(name):
    return MC.load(name, WORLDS)


# (a) -------------------------------------------------------------------------------------------------------------------------------
def test_a_regeneration_is_byte_identical(tmp_path):
    for b in G.BUILDERS:
        m1, m2 = b(), b()
        r1, r2 = G.render(m1), G.render(m2)
        assert r1 == r2
        for rel, data in r1.items():   # and the committed files equal a fresh render
            assert open(os.path.join(WORLDS, m1.name, rel), "rb").read() == data, (m1.name, rel)
    out = tmp_path / "w"
    r = subprocess.run([sys.executable, os.path.join(SCOT, "study", "make_study_maps.py"), "--out", str(out)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    r = subprocess.run([sys.executable, os.path.join(SCOT, "study", "make_study_maps.py"), "--out", str(out), "--check"], capture_output=True, text=True)
    assert r.returncode == 0 and "DIFFERS" not in r.stdout
    r = subprocess.run([sys.executable, os.path.join(SCOT, "study", "make_study_maps.py"), "--out", WORLDS, "--check"], capture_output=True, text=True)
    assert r.returncode == 0 and "DIFFERS" not in r.stdout


# (b) -------------------------------------------------------------------------------------------------------------------------------
def _inside_convex(pts, poly):
    """pts (n,2) inside (or on the boundary of) a convex CCW polygon (k,2)"""
    ok = np.ones(len(pts), bool)
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        cr = (b[0] - a[0]) * (pts[:, 1] - a[1]) - (b[1] - a[1]) * (pts[:, 0] - a[0])
        ok &= cr >= -1e-9
    return ok


@pytest.mark.parametrize("name", NAMES)
def test_b_polygons_equal_pgm_nonfree_cells(name):
    s, m = structure(name), occ_map(name)
    cy, cx = np.mgrid[0:m.h, 0:m.w]
    x = m.origin[0] + (cx + 0.5) * m.res              # cell centres, world frame (image row 0 = y max)
    y = m.origin[1] + (m.h - 1 - cy + 0.5) * m.res
    pts = np.stack([x.ravel(), y.ravel()], 1)
    covered = np.zeros(len(pts), bool)
    for p in s["polygons"]:
        covered |= _inside_convex(pts, np.array(p["polygon"]))
    nonfree = (~m.free).ravel()
    assert m.free.sum() + (~m.free).sum() == m.w * m.h
    assert (m.occ == ~m.free).all(), "map has unknown (gray) cells"
    xor = int((covered ^ nonfree).sum())
    assert xor == 0, "%s: %d cells differ between polygons and pgm" % (name, xor)    # tolerance in the plan: <= 1 cell per polygon edge; achieved: 0
    assert s["canvas"]["x"][1] == pytest.approx(m.w * m.res) and s["canvas"]["y"][1] == pytest.approx(m.h * m.res)
    assert m.origin == [0.0, 0.0, 0.0]


def test_b_map_yaml_convention():
    import yaml
    for n in NAMES:
        y = yaml.safe_load(open(os.path.join(WORLDS, n, "map", "map.yaml")))
        assert y["resolution"] == 0.05 and y["negate"] == 0 and y["free_thresh"] == 0.196 and y["occupied_thresh"] == 0.65 and y["origin"] == [0.0, 0.0, 0.0]


# (c) -------------------------------------------------------------------------------------------------------------------------------
def _free_run(m, x, y, axis):
    """number of contiguous free cells through (x, y) along axis 0 (x) or 1 (y)"""
    r, c = [int(round(v)) for v in m.to_px(x, y)]
    n = 0
    step = (0, 1) if axis == 0 else (1, 0)
    for sgn in (1, -1):
        rr, cc = r, c
        while 0 <= rr < m.h and 0 <= cc < m.w and m.free[rr, cc]:
            n += 1
            rr += sgn * step[0]
            cc += sgn * step[1]
    return n - 1   # the start cell was counted twice


def test_c_door_widths_m3_and_m1_openings():
    m, s = occ_map("scot_m3_office"), structure("scot_m3_office")
    doors = [d for d in s["doors"] if d["kind"] == "doorway"]
    assert len(doors) == 8
    for d in doors:
        cx, cy = d["centre"]
        along = 0 if d["normal"][0] == 0 else 1          # door in a horizontal wall (normal y): the gap is measured along x
        n = _free_run(m, cx, cy, axis=along)
        w = n * RES
        assert 0.9 - 1e-9 <= w <= 1.0 + 1e-9, (d["id"], w)
        assert w == pytest.approx(d["width"], abs=1e-9)
        # independent estimate from the distance transform: 2 * clearance of the cell nearest the centre, within one cell
        dt = m.dist[int(round(m.to_px(cx, cy)[0])), int(round(m.to_px(cx, cy)[1]))]
        assert abs(2 * dt - w) <= RES + 1e-9, (d["id"], 2 * dt, w)
    m1, s1 = occ_map("scot_m1_corridor"), structure("scot_m1_corridor")
    for d in [d for d in s1["doors"] if d["kind"] == "opening"]:
        along = 0 if d["normal"][0] == 0 else 1
        assert _free_run(m1, d["centre"][0], d["centre"][1], along) * RES == pytest.approx(2.0)


def test_c_rack_aisles_m2():
    m, s = occ_map("scot_m2_rackhall"), structure("scot_m2_rackhall")
    aisles = [r for r in s["regions"] if r["kind"] == "rack_aisle"]
    assert len(aisles) == 14
    for r in aisles:
        x0, y0, x1, y1 = r["box"]
        xc, yc = (x0 + x1) / 2, (y0 + y1) / 2
        w = _free_run(m, xc, yc, axis=1) * RES            # across the aisle, from rack face to rack face
        assert 1.2 - 1e-9 <= w <= 1.5 + 1e-9, (r["id"], w)
        assert w == pytest.approx(y1 - y0, abs=1e-9)
    assert _free_run(m, 11.0, 10.0, axis=0) * RES == pytest.approx(4.0)   # main aisle 4.0 m
    assert occ_map("scot_m2_rackhall").clearance(11.0, 10.0) >= 1.9
    racks = [p for p in s["polygons"] if p["kind"] == "rack"]
    assert len(racks) == 16 and all(p["box"]["sy"] == 1.0 and p["box"]["sx"] == 7.0 and p["height"] == 2.2 for p in racks)


def test_m3_lobby_and_corridor_m4_arms():
    m3, s3 = occ_map("scot_m3_office"), structure("scot_m3_office")
    assert _free_run(m3, 4.0, 7.5, axis=1) * RES == pytest.approx(3.0)           # corridor 3.0 m
    lobby = [r for r in s3["regions"] if r["kind"] == "lobby"][0]["box"]
    assert (lobby[2] - lobby[0], lobby[3] - lobby[1]) == (6.0, 6.0)
    pillars = [p for p in s3["polygons"] if p["kind"] == "pillar"]
    assert len(pillars) == 2 and all(p["box"]["sx"] == 0.6 and p["box"]["sy"] == 0.6 for p in pillars)
    s4 = structure("scot_m4_tjunction")
    arms = {r["id"]: r["box"] for r in s4["regions"]}
    assert arms["arm_w"][2] - arms["arm_w"][0] >= 8.0 and arms["arm_e"][2] - arms["arm_e"][0] >= 8.0 and arms["stem"][3] - arms["stem"][1] == 10.0
    assert arms["stem"][2] - arms["stem"][0] == 3.0 and arms["arm_w"][3] - arms["arm_w"][1] == 3.0
    s1 = structure("scot_m1_corridor")
    cor = [r for r in s1["regions"] if r["id"] == "corridor"][0]["box"]
    assert (cor[2] - cor[0], cor[3] - cor[1]) == (26.0, 6.0)
    assert len([d for d in s1["doors"] if d["id"].startswith("pocket")]) == 4        # 2 openings per wall


# (d) -------------------------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("name", NAMES)
def test_d_route_clearance(name):
    s, m = structure(name), occ_map(name)
    assert len(s["routes"]) == 1
    r = s["routes"][0]
    cl, at = m.segment_clearance(r["start"], r["goal"])
    assert cl >= ROBOT_R + 0.3, (name, cl, at)
    assert r["clearance_min"] == pytest.approx(cl, abs=0.06)
    assert m.clearance(*r["start"]) >= ROBOT_R + 0.3 and m.clearance(*r["goal"]) >= ROBOT_R + 0.3
    p = subprocess.run([sys.executable, os.path.join(SCOT, "map_check.py"), "route", "--map", name, "--maps-root", WORLDS,
                        "--sx", str(r["start"][0]), "--sy", str(r["start"][1]), "--gx", str(r["goal"][0]), "--gy", str(r["goal"][1])],
                       capture_output=True, text=True)
    assert p.returncode == 0, p.stdout + p.stderr
    assert json.loads(p.stdout)["route_min_clearance"] >= ROBOT_R + 0.3
    assert r["length"] == pytest.approx({"scot_m1_corridor": 18.0, "scot_m2_rackhall": 17.0, "scot_m3_office": 18.0, "scot_m4_tjunction": 17.0}[name])


# (e) -------------------------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("name", NAMES)
def test_e_survey_finds_route_segment(name):
    s, m = structure(name), occ_map(name)
    r = s["routes"][0]
    horiz = abs(r["goal"][1] - r["start"][1]) < 1e-9
    found = False
    for L, seg in MC.survey(m, 0.6, 12.0):
        x0, y0, x1, y1 = seg
        if horiz and abs(y0 - y1) < 1e-9 and abs(y0 - r["start"][1]) <= 1.0 and x0 <= min(r["start"][0], r["goal"][0]) and x1 >= max(r["start"][0], r["goal"][0]):
            found = True
        if not horiz and abs(x0 - x1) < 1e-9 and abs(x0 - r["start"][0]) <= 1.0 and y0 <= min(r["start"][1], r["goal"][1]) and y1 >= max(r["start"][1], r["goal"][1]):
            found = True
    assert found, name


# (f) -------------------------------------------------------------------------------------------------------------------------------
def _sdf_boxes(path):
    root = ET.parse(path).getroot()
    out = {}
    for md in root.iter("model"):
        nm = md.get("name")
        if not nm.startswith("scot_"):
            continue
        pose = [float(v) for v in md.find("pose").text.split()]
        box = [float(v) for v in md.find("link/collision/geometry/box/size").text.split()]
        vbox = [float(v) for v in md.find("link/visual/geometry/box/size").text.split()]
        assert box == vbox and md.find("static").text == "true"
        out[nm[len("scot_"):]] = (pose, box)
    return out


@pytest.mark.parametrize("name", NAMES)
def test_f_world_sdf_matches_structure(name):
    path = os.path.join(WORLDS, name, "worlds", name + ".world")
    root = ET.parse(path).getroot()
    assert root.tag == "sdf" and root.find("world") is not None
    gp = [md for md in root.iter("model") if md.get("name") == "ground_plane"]
    assert len(gp) == 1 and gp[0].find("pose") is None and gp[0].find("static").text == "true"   # ground plane at z = 0
    assert len(root.findall(".//light")) == 1 and root.find(".//light").get("type") == "directional"
    assert root.find("world/scene/ambient").text.strip() == "0.4 0.4 0.4 1"
    boxes = _sdf_boxes(path)
    s = structure(name)
    assert set(boxes) == {p["id"] for p in s["polygons"]}
    assert len(boxes) == len(s["polygons"])
    for p in s["polygons"]:
        pose, size = boxes[p["id"]]
        b = p["box"]
        assert pose[:2] == pytest.approx([b["cx"], b["cy"]], abs=1e-4) and pose[2] == pytest.approx(p["height"] / 2, abs=1e-4) and pose[3:] == [0, 0, 0]
        assert size == pytest.approx([b["sx"], b["sy"], p["height"]], abs=1e-4)
        assert p["kind"] in ("wall", "rack", "pillar") and p["occludes"] is True
    assert s["floor_z"] == 0.0


def test_f_make_world_variant_accepts_the_world(tmp_path):
    sys.path.insert(0, SCOT)
    import make_world_variant as V
    for n in NAMES:
        text = open(os.path.join(WORLDS, n, "worlds", n + ".world")).read()
        lit = V.patch(text, V.PRESETS["lit"])
        root = ET.fromstring(lit)
        assert len(root.findall(".//light")) == 1                        # no second sun is added
        assert V.scene_info(lit)["ambient"] == "0.4 0.4 0.4 1" and V.scene_info(lit)["shadows"] == "0"
        lit_sh = V.patch(text, V.PRESETS["lit_shadows"])
        assert V.scene_info(lit_sh)["shadows"] == "1" and "<cast_shadows>1</cast_shadows>" in lit_sh.split("<model")[0]
        ET.fromstring(V.patch(text, V.PRESETS["dark"]))


# install_worlds.sh -----------------------------------------------------------------------------------------------------------------
def test_install_worlds_idempotent(tmp_path):
    arena = tmp_path / "ws" / "simulation-setup" / "worlds"
    arena.mkdir(parents=True)
    (arena.parent / "gazebo_models").mkdir()
    (arena / "map_empty").mkdir()
    env = dict(os.environ, SCRIPTS=ARENA, ARENA_WORLDS=str(arena))
    for _ in range(2):
        r = subprocess.run(["bash", os.path.join(SCOT, "install_worlds.sh")], env=env, capture_output=True, text=True)
        assert r.returncode == 0, r.stderr
        assert "4 study world(s)" in r.stdout
    for n in NAMES:
        d = arena / n
        assert d.is_dir() and not d.is_symlink()
        assert (d / "scenarios").is_dir() and not (d / "scenarios").is_symlink() and os.access(d / "scenarios", os.W_OK)
        assert (d / "map" / "map.yaml").is_file() and (d / "worlds" / (n + ".world")).is_file()
        assert (d / "map").is_dir() and not (d / "map").is_symlink() and os.access(d / "map", os.W_OK)     # real, writable (Arena writes distance_map.png there)
        assert sorted(os.listdir(d / "map")) == ["map.png", "map.yaml"] and all((d / "map" / f).is_symlink() for f in ("map.png", "map.yaml"))
        assert os.readlink(d / "models") == "../../gazebo_models" and (d / "models").is_dir()
        assert MC.load(n, str(arena)).w > 0                              # map_check resolves <root>/<name>/map through the links
    assert sorted(os.listdir(arena)) == sorted(NAMES + ["map_empty"])    # nothing else touched
    # Arena's distance server writes distance_map.png into the map dir: allowed, and it survives a re-install, but not a newer map.png
    dm = arena / NAMES[2] / "map" / "distance_map.png"
    dm.write_bytes(b"x")
    os.utime(dm, (time.time() + 100, time.time() + 100))
    assert subprocess.run(["bash", os.path.join(SCOT, "install_worlds.sh")], env=env, capture_output=True).returncode == 0 and dm.is_file()
    os.utime(dm, (1, 1))                                                 # distance map older than map.png (a regenerated map): deleted
    assert subprocess.run(["bash", os.path.join(SCOT, "install_worlds.sh")], env=env, capture_output=True).returncode == 0 and not dm.exists()
    # the old layout (map = symlink to the read-only dir) is converted
    old = arena / NAMES[0] / "map"
    for f in list(old.iterdir()):
        f.unlink()
    old.rmdir()
    os.symlink(os.path.join(ARENA, "worlds", NAMES[0], "map"), old)
    assert subprocess.run(["bash", os.path.join(SCOT, "install_worlds.sh")], env=env, capture_output=True).returncode == 0
    assert old.is_dir() and not old.is_symlink() and (old / "map.yaml").is_file()
    # the source dir read-only (the container's /scripts): installing and the write into the installed dir still work
    ro = tmp_path / "ro_scripts"
    shutil.copytree(ARENA, ro, symlinks=True, ignore=shutil.ignore_patterns("__pycache__", "scenes", "scenarios", "analysis", "taskA", "frontends", "maps"))
    for root, dirs, files in os.walk(ro / "worlds"):
        for x in dirs + files:
            os.chmod(os.path.join(root, x), 0o555 if x in dirs else 0o444)
    os.chmod(ro / "worlds", 0o555)
    arena2 = tmp_path / "ws2" / "simulation-setup" / "worlds"
    arena2.mkdir(parents=True)
    (arena2.parent / "gazebo_models").mkdir()
    r = subprocess.run(["bash", os.path.join(SCOT, "install_worlds.sh")], env=dict(os.environ, SCRIPTS=str(ro), ARENA_WORLDS=str(arena2)), capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    for n in NAMES:
        (arena2 / n / "map" / "distance_map.png").write_bytes(b"ok")     # what Arena does; no OSError although the sources are read-only
    # a variant is made from the installed (symlinked) world
    r = subprocess.run([sys.executable, os.path.join(SCOT, "make_world_variant.py"), "--world", NAMES[2], "--lighting", "lit", "--root", str(arena), "--map", NAMES[2]],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    info = json.loads(r.stdout)
    assert info["variant"] and os.path.isfile(os.path.join(info["world_dir"], "worlds", info["world_file"] + ".world"))


# arena_scot_run.sh --start-mode / --dry-run -----------------------------------------------------------------------------------------
def _run_copy(tmp_path):
    """a copy of arena_scot_run.sh with the container paths (/scripts, the venv python, Arena's worlds dir) pointed at the laptop tree"""
    arena_ws = tmp_path / "ws" / "worlds"
    arena_ws.mkdir(parents=True)
    (arena_ws.parent / "gazebo_models").mkdir()
    txt = open(os.path.join(ARENA, "arena_scot_run.sh")).read()
    for old, new in (("SD=/scripts\n", "SD=%s\n" % ARENA), ("PY=/opt/arena_venv/bin/python3", "PY=%s" % sys.executable),
                     ("ARENA_WS=/ws/src/arena/simulation-setup/worlds\n", "ARENA_WS=%s\n" % arena_ws)):
        assert txt.count(old) == 1, old
        txt = txt.replace(old, new)
    p = tmp_path / "run_copy.sh"
    p.write_text(txt)
    return p, arena_ws


def _dry(tmp_path, scene, *flags):
    import yaml
    p, arena_ws = _run_copy(tmp_path) if not (tmp_path / "run_copy.sh").exists() else (tmp_path / "run_copy.sh", tmp_path / "ws" / "worlds")
    sf = tmp_path / ("scene_%s.yaml" % scene["scenario_id"])
    sf.write_text(yaml.safe_dump(scene))
    home = tmp_path / "home"
    home.mkdir(exist_ok=True)
    env = dict(os.environ, HOME=str(home), SF="/nonexistent", PYTHONUSERBASE=os.path.expanduser("~/.local"))
    out = tmp_path / "runs"
    r = subprocess.run(["bash", str(p), "--scene", str(sf), "--dry-run", "--out-root", str(out), *flags], env=env, capture_output=True, text=True)
    return r, out / scene["scenario_id"] / "scot_v2" / ("run_%s" % (flags[flags.index("--seed") + 1] if "--seed" in flags else "1"))


def test_start_mode_flag_scene_default_and_record(tmp_path):
    base = {"scenario_id": "t_m1", "arena": {"map": "scot_m1_corridor"}}
    r, d = _dry(tmp_path, base)                                                       # no flag, no study block: time (as before)
    assert r.returncode == 0, r.stderr
    assert (d / "start_mode.txt").read_text().split() == ["time", "source=default"]
    assert "_start_mode:=time" in (d / "scene_node_args.txt").read_text() and "_scenario:=" in (d / "scene_node_args.txt").read_text()
    assert "4 study world(s)" in (d / "install_worlds.log").read_text()
    r, d = _dry(tmp_path, dict(base, scenario_id="t_m1b"), "--start-mode", "progress", "--seed", "2")   # flag
    assert r.returncode == 0 and (d / "start_mode.txt").read_text().split() == ["progress", "source=flag"]
    r, d = _dry(tmp_path, dict(base, scenario_id="t_m1c", study={"start_mode": "progress"}), "--seed", "3")   # scene default
    assert r.returncode == 0 and (d / "start_mode.txt").read_text().split() == ["progress", "source=scene"]
    r, d = _dry(tmp_path, dict(base, scenario_id="t_m1d", study={"start_mode": "progress"}), "--start-mode", "time", "--seed", "4")   # flag wins
    assert (d / "start_mode.txt").read_text().split() == ["time", "source=flag"] and "_start_mode:=time" in (d / "scene_node_args.txt").read_text()
    r, d = _dry(tmp_path, dict(base, scenario_id="t_m1e"), "--start-mode", "bogus", "--seed", "5")
    assert r.returncode == 2 and "--start-mode must be time|progress" in r.stderr and not d.exists()
    r, d = _dry(tmp_path, dict(base, scenario_id="t_m1f", study={"start_mode": "weird"}), "--seed", "6")
    assert r.returncode == 2 and "start mode must be time|progress" in r.stderr


def test_run_script_wiring():
    txt = open(os.path.join(ARENA, "arena_scot_run.sh")).read()
    assert '"${SCENE_NODE_ARGS[@]}"' in txt and "/scot_arena/triggers" in txt
    assert txt.index("install_worlds.sh") < txt.index('unknown map $MAP')       # installed before the map existence check
    pr = open(os.path.join(ARENA, "process_run.sh")).read()
    assert "install_worlds.sh" in pr and 'pm["start_mode"]' in pr
    assert subprocess.run(["bash", "-n", os.path.join(ARENA, "arena_scot_run.sh")]).returncode == 0
    assert subprocess.run(["bash", "-n", os.path.join(ARENA, "process_run.sh")]).returncode == 0
