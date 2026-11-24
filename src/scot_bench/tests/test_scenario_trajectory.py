import copy
import os

import numpy as np
import pytest

from scot_bench import geometry as geo
from scot_bench.scenario import (Occluder, ScenarioError, load_scenario, make_crossing_scenario, mirror_pair,
                                 scenario_from_dict)
from scot_bench.trajectory import Trajectory, build_trajectories, crossing_geometry, waypoint_trajectory
from scot_bench.validator import (PreRollInfeasible, pre_go_visibility, required_pre_rolls, validate_scenario,
                                  with_pre_rolls)

HERE = os.path.dirname(os.path.abspath(__file__))


def test_geometry_basics():
    sq = geo.as_polygon([[0, 0], [2, 0], [2, 2], [0, 2]])
    d = geo.points_polygon_distance(np.array([[1, 1], [3, 1], [3, 3], [-1, 1]]), sq)
    assert np.allclose(d, [0, 1, np.sqrt(2), 1])
    A = np.array([[-1.0, 1.0], [-1.0, 5.0], [0.5, 0.5]])
    B = np.array([[3.0, 1.0], [3.0, 5.0], [1.5, 1.5]])
    assert np.allclose(geo.segments_polygon_distance(A, B, sq), [0, 3, 0])


def test_example_yaml_loads_and_validates():
    scn = load_scenario(os.path.join(HERE, "..", "config", "example_crossing_A.yaml"))
    rep = validate_scenario(scn)
    assert rep.ok, str(rep)


def test_schema_errors():
    scn = make_crossing_scenario()
    d = scn.to_dict()
    bad = copy.deepcopy(d)
    bad["crossings"]["c1"]["variant"] = "C"
    with pytest.raises(ScenarioError):
        scenario_from_dict(bad)
    bad = copy.deepcopy(d)
    bad["pedestrians"][0]["trajectory"]["crossing"] = "nope"
    with pytest.raises(ScenarioError):
        scenario_from_dict(bad)
    bad = copy.deepcopy(d)
    bad["pedestrians"].pop()  # crossing without role 1
    with pytest.raises(ScenarioError):
        scenario_from_dict(bad)
    bad = copy.deepcopy(d)
    bad["pedestrians"][1]["id"] = bad["pedestrians"][0]["id"]
    with pytest.raises(ScenarioError):
        scenario_from_dict(bad)


def test_mirror_pair_differs_only_in_variant():
    a, b = mirror_pair(make_crossing_scenario())
    da, db = a.to_dict(), b.to_dict()
    assert da["crossings"]["c1"]["variant"] == "A_continue"
    assert db["crossings"]["c1"]["variant"] == "B_turn_back"
    for d in (da, db):
        d.pop("scenario_id")
        d["crossings"]["c1"].pop("variant")
    assert da == db


@pytest.mark.parametrize("offset,rel_angle,speed", [(0.6, 180.0, 1.2), (0.8, 180.0, 1.0), (0.6, 135.0, 1.2), (0.7, 90.0, 1.1)])
def test_crossing_pair_valid_and_mirrored(offset, rel_angle, speed):
    a, b = mirror_pair(make_crossing_scenario(lateral_offset=offset, relative_angle_deg=rel_angle, speed=speed,
                                              angle_deg=20.0, centre=(1.0, 0.5)))
    pre = required_pre_rolls(a)                      # the default robot start sees the pedestrians at t = 0: they need a pre-roll
    a, b = with_pre_rolls(a, pre), with_pre_rolls(b, pre)
    ta, tb = build_trajectories(a, with_pre_roll=True), build_trajectories(b, with_pre_roll=True)
    ra, rb = validate_scenario(a, trajs=ta), validate_scenario(b, trajs=tb)
    assert ra.ok, str(ra)
    assert rb.ok, str(rb)
    xa = ra.achieved["c1"]
    xb = rb.achieved["c1"]
    assert xa["lateral_offset"] == pytest.approx(offset, abs=0.01)
    assert xb["lateral_offset"] == pytest.approx(offset, abs=0.01)
    assert xa["t_event"] == pytest.approx(6.0, abs=0.06)
    assert xb["t_event"] == pytest.approx(6.0 + speed / (2 * 1.5), abs=0.06)
    # identical until the turn-back starts, different afterwards
    t = ta[101].t
    t_a = 6.0 - speed / 3.0
    pre = t < t_a - 1e-9
    assert np.allclose(ta[101].xy[pre], tb[101].xy[pre])
    assert not np.allclose(ta[101].xy[~pre], tb[101].xy[~pre])


def test_lateral_offset_makes_variants_distinguishable():
    """With matched kinematics and zero offset the occupied positions are the same set in A and B
    (only identity differs); with an offset they differ (n1_method_design 4.3 requires it)."""
    def occupancy_gap(offset):
        a, b = mirror_pair(make_crossing_scenario(lateral_offset=offset, match_kinematics=True))
        ta, tb = build_trajectories(a), build_trajectories(b)
        t = ta[101].t
        k = np.nonzero((t > 7.5) & (t < 11))[0]  # well after the encounter
        gaps = []
        for i in k:
            A = np.array([ta[101].xy[i], ta[102].xy[i]])
            B = np.array([tb[101].xy[i], tb[102].xy[i]])
            d = np.linalg.norm(A[:, None] - B[None], axis=2)
            gaps.append(max(d.min(axis=0).max(), d.min(axis=1).max()))  # Hausdorff distance of the 2-sets
        return max(gaps)

    assert occupancy_gap(0.0) < 1e-6
    assert occupancy_gap(0.6) > 0.55
    # matched pair is valid with the event at the stop time in both variants
    a, b = mirror_pair(make_crossing_scenario(match_kinematics=True))
    for s in (a, b):
        rep = validate_scenario(s)
        assert rep.ok, str(rep)
        assert rep.achieved["c1"]["t_event"] == pytest.approx(6.4, abs=0.06)


def test_validator_rejections():
    # speed above the limit
    scn = make_crossing_scenario(speed=2.5)
    assert "speed" in validate_scenario(scn).kinds()
    # deceleration above the limit
    scn = make_crossing_scenario(variant="B_turn_back", decel_limit=5.0)
    assert "accel" in validate_scenario(scn).kinds()
    # offset smaller than the sum of the radii
    scn = make_crossing_scenario(lateral_offset=0.3)
    assert "ped_overlap" in validate_scenario(scn).kinds()
    # static polygon in the path
    wall = Occluder("wall", [[-1, -0.5], [1, -0.5], [1, 0.5], [-1, 0.5]])
    # the pedestrians pass x in [-7, 7] at y = +-0.3: they hit the wall
    scn = make_crossing_scenario(occluders=[wall])
    assert "static_collision" in validate_scenario(scn).kinds()
    # crossing time outside the horizon
    scn = make_crossing_scenario(t_cross=20.0, duration=16.0)
    assert "crossing_out_of_horizon" in validate_scenario(scn).kinds()
    # tampered trajectory: achieved offset differs from the spec
    scn = make_crossing_scenario()
    trajs = build_trajectories(scn)
    t = trajs[102]
    trajs[102] = Trajectory(t.t, t.xy + np.array([0.0, 0.3]))
    kinds = validate_scenario(scn, trajs=trajs).kinds()
    assert "crossing_offset" in kinds


def test_t_cross_too_small_for_turn_back():
    with pytest.raises(ScenarioError):
        build_trajectories(make_crossing_scenario(variant="B_turn_back", t_cross=0.1))


def test_waypoint_trajectory_respects_limits_and_arrives():
    tr = waypoint_trajectory([[0, 0], [4, 0], [4, 4]], speed=1.2, duration=15.0, dt=0.05, a_max=1.5)
    assert np.linalg.norm(tr.xy[-1] - np.array([4, 4])) < 0.1
    assert np.linalg.norm(tr.acceleration_samples(), axis=1).max() <= 1.5 + 1e-6
    assert np.linalg.norm(tr.velocity_samples(), axis=1).max() <= 1.2 + 1e-6
    d = scenario_from_dict({
        "scenario_id": "w", "world": "w", "duration": 15.0,
        "pedestrians": [{"id": 5, "skin": "s", "trajectory": {"type": "waypoints", "points": [[0, 0], [4, 0], [4, 4]], "speed": 1.2}}]})
    assert validate_scenario(d).ok


# ---------------------------------------------------------------- pre-roll: no pedestrian waits in view (2026-11-08)
VIS = dict(lateral_offset=0.7, relative_angle_deg=90.0, speed=1.1, angle_deg=20.0, centre=(1.0, 0.5))   # one pedestrian starts in view of the robot at (-1,-6)
def test_visible_pre_go_pose_fails_and_pre_roll_fixes_it_without_changing_the_crossing():
    scn = make_crossing_scenario(**VIS)   # robot at (-1,-6) looking +y: ped 101 starts at (-5.05,-1.44), in view
    vis = pre_go_visibility(scn, build_trajectories(scn, with_pre_roll=True))
    assert any(r["visible"] for r in vis.values())
    rep = validate_scenario(scn)
    assert "visible_before_motion" in rep.kinds()
    pre = required_pre_rolls(scn)
    assert max(pre.values()) > 0
    fixed = with_pre_rolls(scn, pre)
    rep2 = validate_scenario(fixed)
    assert rep2.ok, str(rep2)
    assert not any(r["visible"] for r in pre_go_visibility(fixed).values())
    # the pedestrians start at their invisible point, hold it, and for t >= 0 follow exactly the designed path
    t0 = build_trajectories(scn)
    tp = build_trajectories(fixed, with_pre_roll=True)
    for pid in t0:
        sl = tp[pid].slice_from(0.0)
        assert np.allclose(sl.t, t0[pid].t) and np.allclose(sl.xy, t0[pid].xy)
        assert tp[pid].onset == pytest.approx(-pre[pid], abs=1e-9)
        assert tp[pid].t[0] == pytest.approx(-max(pre.values()), abs=1e-9)
        assert np.allclose(tp[pid].xy[0], tp[pid].xy[0])
    # crossing achieved offset / event time are those of the designed scene
    assert rep2.achieved["c1"]["t_event"] == pytest.approx(validate_scenario(scn).achieved["c1"]["t_event"], abs=1e-9)
    assert rep2.achieved["c1"]["lateral_offset"] == pytest.approx(validate_scenario(scn).achieved["c1"]["lateral_offset"], abs=1e-9)


def test_pre_go_pose_hidden_by_an_occluder_needs_no_pre_roll():
    scn = make_crossing_scenario(**VIS)
    assert max(required_pre_rolls(scn).values()) > 0
    vis = pre_go_visibility(scn)
    seen = [pid for pid, r in vis.items() if r["visible"]]
    pid = seen[0]
    x, y = vis[pid]["xy"]
    cam = np.array([-1.0, -6.0 + 0.18])
    d = (np.array([x, y]) - cam) / np.linalg.norm(np.array([x, y]) - cam)
    c = cam + 3.0 * d                           # a wall across the line of sight, 3 m from the camera
    n = np.array([-d[1], d[0]])
    wall = Occluder("w", [list(c - 0.1 * d - 1.5 * n), list(c + 0.1 * d - 1.5 * n), list(c + 0.1 * d + 1.5 * n), list(c - 0.1 * d + 1.5 * n)])
    scn2 = make_crossing_scenario(occluders=[wall], **VIS)
    assert not pre_go_visibility(scn2)[pid]["visible"]
    assert required_pre_rolls(scn2)[pid] == 0.0


def test_pre_roll_infeasible_when_the_backward_path_leaves_free_space():
    scn = make_crossing_scenario(**VIS)
    with pytest.raises(PreRollInfeasible):
        required_pre_rolls(scn, free_fn=lambda xy: np.zeros(len(xy), bool))
    required_pre_rolls(scn, free_fn=lambda xy: np.ones(len(xy), bool))


def test_vel_is_the_actual_velocity_zero_while_held():
    scn = with_pre_rolls(make_crossing_scenario(), {101: 2.0, 102: 1.0})
    tr = build_trajectories(scn, with_pre_roll=True)
    t101, t102 = tr[101], tr[102]
    assert np.allclose(t101.vel(-5.0), 0.0) and np.allclose(t101.vel(-2.5), 0.0)
    assert np.linalg.norm(t101.vel(-1.0)) == pytest.approx(1.2, abs=1e-9)
    assert np.allclose(t102.vel(-1.5), 0.0)           # 102 starts one second later than 101
    assert np.linalg.norm(t102.vel(-0.5)) == pytest.approx(1.2, abs=1e-9)
    # derivative of the published pose
    for t in (-0.7, 0.3, 4.2):
        e = 1e-4
        assert np.allclose((t101.pos(t + e) - t101.pos(t - e)) / (2 * e), t101.vel(t), atol=1e-6)


def test_pedestrian_keeps_walking_after_the_script_horizon():
    scn = make_crossing_scenario(duration=10.0)
    tr = build_trajectories(scn)[101]
    assert np.allclose(tr.pos_ext(12.0), tr.xy[-1] + 2.0 * tr.vel(10.0))
    assert np.linalg.norm(tr.vel(12.0)) == pytest.approx(1.2)


def test_waypoint_pedestrian_keeps_walking_unless_dwell():
    d = make_crossing_scenario().to_dict()
    d["crossings"] = {}
    d["pedestrians"] = [{"id": 7, "skin": "s", "trajectory": {"type": "waypoints", "points": [[0, 0], [3, 0]], "speed": 1.0}}]
    d["duration"] = 10.0
    walk = build_trajectories(scenario_from_dict(d))[7]
    assert np.linalg.norm(walk.velocity_samples()[-1]) == pytest.approx(1.0, abs=1e-6)
    d["pedestrians"][0]["trajectory"]["dwell"] = True
    stop = build_trajectories(scenario_from_dict(d))[7]
    assert np.linalg.norm(stop.velocity_samples()[-1]) < 1e-6
    assert stop.xy[-1][0] == pytest.approx(3.0, abs=0.06)
    d["pedestrians"][0]["trajectory"]["pre_roll"] = 1.0
    with pytest.raises(ScenarioError):
        scenario_from_dict(d)


def test_pre_go_pose_just_outside_the_fov_centre_but_with_the_body_inside_counts_as_visible():
    import math
    from scot_bench.scenario import CAMERA_AHEAD
    scn = make_crossing_scenario(**VIS)
    cam = np.array([-1.0, -6.0 + CAMERA_AHEAD])
    # centre 0.5 deg outside the half-FOV edge (43.5 deg) at 5 m axial depth: the 0.25 m body reaches into the image
    b = math.radians(44.0)
    p = cam + np.array([-5.0 * math.tan(b), 5.0])
    d = scn.to_dict()
    d["crossings"] = {}
    d["pedestrians"] = [{"id": 7, "skin": "s", "trajectory": {"type": "waypoints", "points": [list(p), list(p + [0, 1])], "speed": 1.0, "t_start": 5.0}}]
    s2 = scenario_from_dict(d)
    r = pre_go_visibility(s2)[7]
    assert r["visible"]
