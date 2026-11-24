"""Scripted non-human agents (scene type I10): schema, trajectories, validator, occlusion rule, unchanged default serialisation."""
import copy
import glob
import json
import os

import numpy as np
import pytest
import yaml

from scot_bench.labeler import FovParams, ped_visibility
from scot_bench.scenario import (CAMERA_HEIGHT, ScenarioError, default_radius, load_scenario, make_crossing_scenario, scenario_from_dict)
from scot_bench.trajectory import build_trajectories
from scot_bench.validator import validate_scenario

HERE = os.path.dirname(os.path.abspath(__file__))
SCENES = os.path.join(HERE, "..", "..", "..", "harness", "arena", "scot", "scenes")


def mixed_scene():
    """Robot at the origin looking +x, one person walking along x and a 0.4 m box crossing the robot's path at 0.5 m/s (starts outside the FOV)."""
    return {
        "scenario_id": "i10_mixed", "world": "empty", "seed": 1, "duration": 20.0,
        "robot": {"start": [0.0, 0.0, 0.0], "goal": [10.0, 0.0]},
        "pedestrians": [
            {"id": 1, "skin": "arena_actor1", "radius": 0.25,
             "trajectory": {"type": "waypoints", "points": [[8.0, 9.0], [8.0, -9.0]], "speed": 1.0, "t_start": 0.0, "dwell": False}},
            {"id": 2, "skin": "", "kind": "box", "size": [0.4, 0.4, 0.3], "color": [0.8, 0.2, 0.2, 1.0],
             "trajectory": {"type": "waypoints", "points": [[5.0, 6.0], [5.0, -6.0]], "speed": 0.5, "t_start": 0.0, "dwell": False}},
        ],
    }


def test_mixed_round_trip():
    scn = scenario_from_dict(mixed_scene())
    p_person, p_box = scn.pedestrians
    assert p_person.is_person and p_person.radius == 0.25 and p_person.size is None
    assert p_box.kind == "box" and p_box.size == [0.4, 0.4, 0.3] and p_box.model is None
    assert p_box.radius == pytest.approx(0.5 * np.hypot(0.4, 0.4)) == pytest.approx(default_radius("box", [0.4, 0.4, 0.3]))
    d = scn.to_dict()
    assert set(d["pedestrians"][0]) == {"id", "skin", "radius", "trajectory"}          # person entry unchanged
    assert {"kind", "size", "color"} <= set(d["pedestrians"][1]) and "model" not in d["pedestrians"][1]
    assert json.dumps(scenario_from_dict(d).to_dict()) == json.dumps(d)                  # to_dict round trip (same key order, same values)
    assert scenario_from_dict(yaml.safe_load(yaml.safe_dump(d))).to_dict() == d           # and through yaml
    d2 = d
    assert d2["pedestrians"][1]["radius"] == pytest.approx(p_box.radius)


def test_radius_override_and_model_path():
    d = mixed_scene()
    d["pedestrians"][1].update(radius=0.4, model="/some/model.sdf", kind="robot")
    scn = scenario_from_dict(d)
    b = scn.pedestrians[1]
    assert b.radius == 0.4 and b.model == "/some/model.sdf" and b.kind == "robot"
    assert scenario_from_dict(scn.to_dict()).to_dict() == scn.to_dict()
    d["pedestrians"][1]["model"] = "prim"
    assert scenario_from_dict(d).pedestrians[1].model == "prim"


@pytest.mark.parametrize("mut", [
    lambda p: p.pop("size"),
    lambda p: p.update(size=[0.4, 0.4]),
    lambda p: p.update(size=[0.4, 0.0, 0.3]),
    lambda p: p.update(color=[1, 0, 0]),
    lambda p: p.update(kind="two words"),
    lambda p: p.update(kind=""),
])
def test_non_person_schema_errors(mut):
    d = mixed_scene()
    mut(d["pedestrians"][1])
    with pytest.raises(ScenarioError):
        scenario_from_dict(d)


def test_person_rejects_non_person_fields():
    for k, v in (("size", [0.4, 0.4, 0.3]), ("model", "prim"), ("color", [1, 0, 0, 1])):
        d = mixed_scene()
        d["pedestrians"][0][k] = v
        with pytest.raises(ScenarioError):
            scenario_from_dict(d)


def test_validator_accepts_slow_box_crossing():
    scn = scenario_from_dict(mixed_scene())
    trajs = build_trajectories(scn, with_pre_roll=True)
    sp = np.linalg.norm(trajs[2].velocity_samples(), axis=1)
    assert sp.max() == pytest.approx(0.5, abs=0.02)                    # no walking-speed assumption: the follower moves it at 0.5 m/s
    rep = validate_scenario(scn)
    assert rep.ok, str(rep)
    # slowest and fastest of the I10 range
    for v in (0.3, 1.0):
        d = mixed_scene()
        d["pedestrians"][1]["trajectory"]["speed"] = v
        assert validate_scenario(scenario_from_dict(d)).ok


def test_validator_uses_agent_radius_and_flags_overlap():
    d = mixed_scene()
    d["pedestrians"][1]["trajectory"]["points"] = [[8.0, 9.0], [8.0, -9.0]]     # box path on top of the person's path
    d["pedestrians"][1]["trajectory"]["speed"] = 1.0
    rep = validate_scenario(scenario_from_dict(d))
    assert "ped_overlap" in rep.kinds()


def test_validator_pre_go_visibility_uses_radius():
    d = mixed_scene()
    d["pedestrians"][1]["trajectory"]["points"] = [[3.0, 0.0], [3.0, -5.0]]      # waits in front of the robot, in view
    rep = validate_scenario(scenario_from_dict(d))
    assert "visible_before_motion" in rep.kinds()


def test_mixed_crossing_primitive():
    d = make_crossing_scenario().to_dict()
    p = d["pedestrians"][1]
    p.pop("radius")
    p.update(kind="cart", size=[0.9, 0.6, 0.9])
    scn = scenario_from_dict(d)
    assert scn.pedestrians[1].kind == "cart" and scn.pedestrians[1].radius == pytest.approx(0.5 * np.hypot(0.9, 0.6))
    assert scn.to_dict()["pedestrians"][0].keys() == {"id", "skin", "radius", "trajectory"}


def test_occludes_follows_height():
    d = mixed_scene()
    d["pedestrians"][1]["size"] = [0.4, 0.4, 0.3]
    scn = scenario_from_dict(d)
    assert scn.pedestrians[0].occludes and not scn.pedestrians[1].occludes
    d["pedestrians"][1]["size"] = [0.9, 0.6, 0.9]
    assert scenario_from_dict(d).pedestrians[1].occludes and CAMERA_HEIGHT == 0.55


def test_low_agent_does_not_occlude_ped_visibility():
    t = np.array([0.0, 1.0])
    gt = {1: (t, np.array([[6.0, 0.0], [6.0, 0.0]])),             # person behind
          2: (t, np.array([[3.0, 0.0], [3.0, 0.0]]))}             # agent in between on the camera ray
    fov = FovParams(87.0, 0.3, 8.0)
    args = (gt, t, np.zeros((2, 2)), np.zeros(2), [], fov, {1: 0.25, 2: 0.3})
    assert ped_visibility(*args)[1][1].all()                      # default: every agent occludes (unchanged behaviour)
    assert not ped_visibility(*args, occluding_ids={1})[1][1].any()   # agent 2 is lower than the camera: no occlusion
    assert ped_visibility(*args, occluding_ids={1, 2})[1][1].all()


def test_existing_scenes_serialise_without_new_keys():
    paths = sorted(glob.glob(os.path.join(SCENES, "*.yaml"))) + [os.path.join(HERE, "..", "config", "example_crossing_A.yaml")]
    assert paths
    n = 0
    for pth in paths:
        raw = yaml.safe_load(open(pth))
        if not raw.get("pedestrians"):
            continue
        try:
            scn = scenario_from_dict(raw)
        except ScenarioError:
            continue
        for p, q in zip(raw["pedestrians"], scn.to_dict()["pedestrians"]):
            assert list(q) == ["id", "skin", "radius", "trajectory"], pth
            assert q["radius"] == float(p.get("radius", 0.25))
            assert q["trajectory"].keys() >= {"type"}
            n += 1
    assert n > 0


# ---------------------------------------------------------------- scene node helpers (rospy stubbed: the node only imports rospy at module level)
def _scene_node_module():
    import importlib.util
    import sys
    import types
    for name in ("rospy", "std_msgs", "std_msgs.msg"):
        if name not in sys.modules:
            try:
                __import__(name)
            except ImportError:
                m = types.ModuleType(name)
                if name == "std_msgs.msg":
                    m.Empty = m.Float32 = object
                sys.modules[name] = m
    path = os.path.join(SCENES, "..", "arena_scene_node.py")
    spec = importlib.util.spec_from_file_location("arena_scene_node_under_test", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_scene_node_agent_sdf():
    import xml.etree.ElementTree as ET
    node = _scene_node_module()
    scn = scenario_from_dict(mixed_scene())
    xml, z0 = node.agent_model_sdf("ped2", scn.pedestrians[1])
    root = ET.fromstring(xml)
    model = root.find("model")
    assert model.get("name") == "ped2" and model.find("static").text == "false" and z0 == pytest.approx(0.15)
    assert model.find("link/collision") is None and model.find("link/gravity").text == "false"
    assert [float(v) for v in model.find("link/visual/geometry/box/size").text.split()] == [0.4, 0.4, 0.3]
    drop = ('<?xml version="1.0"?><sdf version="1.6"><model name="orig"><static>true</static><link name="a"><collision name="c"><geometry><box><size>1 1 1</size></box>'
            '</geometry></collision><visual name="v"><geometry><box><size>1 1 1</size></box></geometry></visual></link><link name="b"/></model></sdf>')
    d = mixed_scene()
    d["pedestrians"][1]["model"] = "/x.sdf"
    p = scenario_from_dict(d).pedestrians[1]
    xml, z0 = node.agent_model_sdf("ped2", p, sdf_text=drop)
    model = ET.fromstring(xml).find("model")
    assert model.get("name") == "ped2" and model.find("static").text == "false" and z0 == 0.0
    assert model.find("link/collision") is None and model.find("link/visual") is not None
    assert model.find("link[@name='a']/gravity").text == "false"


# ---------------------------------------------------------------- arena_metrics per-kind helpers (rosbag stubbed)
def _metrics_module():
    import importlib.util
    import sys
    import types
    if "rosbag" not in sys.modules:
        try:
            __import__("rosbag")
        except ImportError:
            sys.modules["rosbag"] = types.ModuleType("rosbag")
    path = os.path.join(SCENES, "..", "arena_metrics.py")
    spec = importlib.util.spec_from_file_location("arena_metrics_under_test", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_metrics_occluding_ids():
    am = _metrics_module()
    d = mixed_scene()
    assert am.occluding_ids(scenario_from_dict(d)) == {1}                    # the 0.3 m box does not occlude
    d["pedestrians"][1]["size"] = [0.9, 0.6, 0.9]
    assert am.occluding_ids(scenario_from_dict(d)) is None                   # everybody occludes: None = the old behaviour
    assert am.occluding_ids(make_crossing_scenario()) is None


def test_metrics_detection_rate_by_kind():
    from scot_bench.evaluation import EvalConfig, build_frames, evaluate
    from scot_bench.io_csv import TrackerFrames
    am = _metrics_module()
    t = np.arange(0.0, 2.0, 0.1)
    gt = {1: (t, np.stack([np.full_like(t, 3.0), np.zeros_like(t)], 1)),     # person at (3, 0)
          2: (t, np.stack([np.full_like(t, 3.0), np.full_like(t, 2.0)], 1))}  # box at (3, 2)
    trk = TrackerFrames()
    mode = lambda xy: [{"weight": 1.0, "x": np.array([xy[0], xy[1], 0.0, 0.0]), "P": np.eye(4) * 0.01}]
    for k, tk in enumerate(t):
        trk.times.append(float(tk))
        rows = [{"track_id": 7, "existence": 1.0, "modes": mode((3.0, 0.0))}]
        if k % 2 == 0:                                                         # the box is detected in half of the frames
            rows.append({"track_id": 8, "existence": 1.0, "modes": mode((3.0, 2.0))})
        trk.tracks.append(rows)
    cfg = EvalConfig()
    res = evaluate(gt, trk, cfg)
    out = am.detection_rate_by_kind(build_frames(gt, trk, cfg)[0], res.mot["matches"], {1: "person", 2: "box"})
    assert out["person"]["rate"] == 1.0 and out["person"]["n_gt_frames"] == len(t)
    assert out["box"]["n_gt_frames"] == len(t) and out["box"]["rate"] == pytest.approx(0.5)
