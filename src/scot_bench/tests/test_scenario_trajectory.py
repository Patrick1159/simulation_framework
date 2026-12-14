import copy

import numpy as np
import pytest
import yaml

from scot_bench import geometry as geo
from scot_bench.scenario import CAMERA_AHEAD, ScenarioError, load_scenario, scenario_from_dict
from scot_bench.trajectory import build_trajectories
from scot_bench.validator import pre_go_visibility, validate_scenario
from timed_scenes import crossing_scene, scene, walk


def test_geometry_basics():
    sq = geo.as_polygon([[0, 0], [2, 0], [2, 2], [0, 2]])
    d = geo.points_polygon_distance(np.array([[1, 1], [3, 1], [3, 3], [-1, 1]]), sq)
    assert np.allclose(d, [0, 1, np.sqrt(2), 1])
    A = np.array([[-1.0, 1.0], [-1.0, 5.0], [0.5, 0.5]])
    B = np.array([[3.0, 1.0], [3.0, 5.0], [1.5, 1.5]])
    assert np.allclose(geo.segments_polygon_distance(A, B, sq), [0, 3, 0])


@pytest.mark.parametrize("offset,rel_angle,speed", [(0.6, 180.0, 1.2), (0.8, 180.0, 1.0), (0.6, 135.0, 1.2), (0.7, 90.0, 1.1)])
def test_designed_pair_is_valid_and_its_gap_is_reported(offset, rel_angle, speed):
    scn = scenario_from_dict(crossing_scene(lateral_offset=offset, relative_angle_deg=rel_angle, speed=speed, robot_start=(30.0, 0.0, 0.0), robot_goal=(40.0, 0.0)))
    rep = validate_scenario(scn)
    assert rep.ok, str(rep)
    pair = rep.achieved["_pairs"][0]
    assert pair["ids"] == [101, 102] and pair["type"] == "cross"
    assert pair["gap_min_m"] == pytest.approx(offset - 0.5, abs=0.01)       # centre distance minus the two 0.25 m radii
    assert pair["t"] == pytest.approx(6.0, abs=0.06)


def test_scene_file_round_trip(tmp_path):
    d = crossing_scene()
    d["camera"] = {"h_fov_deg": 87.0, "min_range": 0.3, "max_range": 6.5}      # alias keys of min_depth / max_depth
    f = tmp_path / "scene.yaml"
    f.write_text(yaml.safe_dump(d))
    scn = load_scenario(str(f))
    assert (scn.camera.min_depth, scn.camera.max_depth, scn.camera.max_range) == (0.3, 6.5, 6.5)
    out = scn.to_dict()
    assert out["camera"]["max_depth"] == 6.5 and out["camera"]["max_range"] == 6.5      # both keys written
    assert scenario_from_dict(out).to_dict() == out
    assert [p["trajectory"]["xy"] for p in out["pedestrians"]] == [p["trajectory"]["xy"] for p in d["pedestrians"]]


def test_schema_errors():
    d = crossing_scene()

    def bad(mut):
        b = copy.deepcopy(d)
        mut(b)
        with pytest.raises(ScenarioError):
            scenario_from_dict(b)

    bad(lambda b: b["pedestrians"][1].update(id=101))                                    # duplicate id
    bad(lambda b: b["pedestrians"][0]["trajectory"].update(type="waypoints"))            # the one trajectory type is `timed`
    bad(lambda b: b["pedestrians"][0]["trajectory"].update(t0=-1.0))                     # a trajectory starts at GO
    bad(lambda b: b["pedestrians"][0]["trajectory"].update(xy=b["pedestrians"][0]["trajectory"]["xy"][:-5]))     # last sample not at the duration
    bad(lambda b: b["pedestrians"][0]["trajectory"].update(xy=[[0.0, 0.0]]))
    bad(lambda b: b.update(pairs=[{"type": "cross", "ids": [101, 999]}]))                # unknown pedestrian in a pair
    bad(lambda b: b["occluders"].append({"id": "w", "polygon": [[0, 0], [1, 1]]}))


def kinds(d, **kw):
    return validate_scenario(scenario_from_dict(d), **kw).kinds()


def test_validator_rejections():
    assert "speed" in kinds(crossing_scene(speed=2.5))
    # a pedestrian that reverses within one sample: acceleration above the limit
    d = crossing_scene()
    xy = np.array(d["pedestrians"][0]["trajectory"]["xy"])
    xy[200:] = xy[200] - (xy[200:] - xy[200])
    d["pedestrians"][0]["trajectory"]["xy"] = xy.tolist()
    assert "accel" in kinds(d)
    # closer than the sum of the radii
    assert "ped_overlap" in kinds(crossing_scene(lateral_offset=0.3))
    # a near miss that is not a designated pair
    assert "ped_proximity" in kinds(crossing_scene(designated=False))
    # a designated pair that does not realise its gap
    d = crossing_scene()
    d["pairs"][0]["gap_target_m"] = 0.4
    assert "pair_gap" in kinds(d)
    # static polygon in the path: the pedestrians pass x in [-7, 7] at y = +-0.3 and hit the wall
    wall = ("wall", [[-1, -0.5], [1, -0.5], [1, 0.5], [-1, 0.5]])
    assert "static_collision" in kinds(crossing_scene(occluders=[wall]))
    # robot start inside an occluder
    assert "robot_in_occluder" in kinds(crossing_scene(robot_start=(20.0, 0.0, 0.0), occluders=[("box", [[19, -1], [21, -1], [21, 1], [19, 1]])]))


def test_clearance_fn_and_robot_keep_out():
    d = crossing_scene()
    assert "off_free_space" in kinds(d, clearance_fn=lambda xy: np.full(len(xy), 0.1))
    assert "off_free_space" not in kinds(d, clearance_fn=lambda xy: np.full(len(xy), 1.0))
    # a pedestrian that passes the waiting robot within the keep-out distance during the first second
    d = scene([{"id": 1, "skin": "s", "trajectory": walk([0.8, 5.0], [0.0, 1.0], 10.0)}], duration=10.0, robot_start=(0.0, 5.5, 0.0), robot_goal=(9.0, 5.5))
    assert "robot_start_conflict" in kinds(d)


# ---------------------------------------------------------------- no pedestrian waits in view
def in_view_scene():
    """Robot at the origin looking +x; pedestrian 1 starts 4 m ahead and walks off to the side."""
    return scene([{"id": 1, "skin": "s", "trajectory": walk([4.0, 0.0], [0.0, 1.0], 10.0)}], duration=10.0, robot_start=(0.0, 0.0, 0.0), robot_goal=(9.0, 0.0))


def test_visible_pre_go_pose_is_rejected():
    scn = scenario_from_dict(in_view_scene())
    r = pre_go_visibility(scn)[1]
    assert r["visible"] and r["in_fov"] and r["axial_depth"] == pytest.approx(4.0 - CAMERA_AHEAD)
    assert "visible_before_motion" in validate_scenario(scn).kinds()


def test_pre_go_pose_hidden_by_an_occluder_is_accepted():
    d = in_view_scene()
    d["occluders"] = [{"id": "w", "polygon": [[1.9, -1.5], [2.1, -1.5], [2.1, 1.5], [1.9, 1.5]]}]      # a wall across the line of sight, 2 m ahead
    scn = scenario_from_dict(d)
    r = pre_go_visibility(scn)[1]
    assert not r["visible"] and r["blocked"] and "poly:w" in r["by"]
    assert "visible_before_motion" not in validate_scenario(scn).kinds()


def test_pre_go_pose_just_outside_the_fov_centre_but_with_the_body_inside_counts_as_visible():
    # centre 0.5 deg outside the half-FOV edge (43.5 deg) at 5 m axial depth: the 0.25 m body reaches into the image
    p = [CAMERA_AHEAD + 5.0, 5.0 * np.tan(np.radians(44.0))]
    d = scene([{"id": 7, "skin": "s", "trajectory": walk(p, [1.0, 0.0], 10.0)}], duration=10.0, robot_start=(0.0, 0.0, 0.0), robot_goal=(9.0, 0.0))
    r = pre_go_visibility(scenario_from_dict(d))[7]
    assert r["visible"]
    far = [CAMERA_AHEAD + 5.0, 5.0 * np.tan(np.radians(50.0))]
    d["pedestrians"][0]["trajectory"] = walk(far, [1.0, 0.0], 10.0)
    assert not pre_go_visibility(scenario_from_dict(d))[7]["visible"]


def test_held_onset():
    """A pedestrian that starts to move after GO is rejected unless the scene holds it at its (invisible) first pose."""
    d = scene([{"id": 1, "skin": "s", "trajectory": walk([4.0, 8.0], [0.0, -1.0], 10.0, t_start=2.0)}], duration=10.0, robot_start=(0.0, 0.0, 0.0), robot_goal=(9.0, 0.0))
    scn = scenario_from_dict(d)
    assert build_trajectories(scn)[1].onset == pytest.approx(2.0)
    assert "starts_after_go" in validate_scenario(scn).kinds()
    assert validate_scenario(scn, held_onset=True).ok


def test_vel_is_the_actual_velocity_zero_while_held():
    scn = scenario_from_dict(scene([{"id": 1, "skin": "s", "trajectory": walk([4.0, 8.0], [0.0, -1.2], 10.0, t_start=2.0)}], duration=10.0))
    tr = build_trajectories(scn)[1]
    assert np.allclose(tr.vel(-1.0), 0.0) and np.allclose(tr.vel(1.0), 0.0)
    assert np.linalg.norm(tr.vel(2.5)) == pytest.approx(1.2, abs=1e-9)
    for t in (0.7, 2.3, 4.2):                                           # derivative of the published pose
        e = 1e-4
        assert np.allclose((tr.pos(t + e) - tr.pos(t - e)) / (2 * e), tr.vel(t), atol=1e-6)


def test_pedestrian_keeps_walking_after_the_script_horizon():
    scn = scenario_from_dict(crossing_scene(duration=10.0))
    tr = build_trajectories(scn)[101]
    assert np.allclose(tr.pos_ext(12.0), tr.xy[-1] + 2.0 * tr.vel(10.0))
    assert np.linalg.norm(tr.vel(12.0)) == pytest.approx(1.2)
