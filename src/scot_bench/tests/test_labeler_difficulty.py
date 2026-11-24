import os

import numpy as np
import pytest

from scot_bench.difficulty import association_difficulty, survivability, survivability_at
from scot_bench.labeler import FovParams, find_crossing_events, label_run
from scot_bench.scenario import make_crossing_scenario, mirror_pair
from scot_bench.trajectory import build_trajectories, trajectories_to_gt

FOV = FovParams(h_fov_deg=90.0, min_depth=0.3, max_depth=8.0)


def _cam(t, start, vel, yaw):
    xy = np.array(start)[None, :] + t[:, None] * np.array(vel)[None, :]
    return xy, np.full(len(t), yaw)


def test_occlusion_by_wall_known_interval():
    """Camera at origin looking +y; pedestrian walks along y=2 from x=-4 at 1 m/s; a wall
    x in [-0.5,0.5], y in [1.0,1.1] blocks the centre ray while |x| <= 1.0 -> t in [3, 5]."""
    t = np.arange(0, 8.0001, 0.05)
    gt = {1: (t, np.stack([-4 + t, np.full_like(t, 2.0)], axis=1))}
    cxy, cyaw = _cam(t, [0, 0], [0, 0], np.pi / 2)
    wall = [("wall", np.array([[-0.5, 1.0], [0.5, 1.0], [0.5, 1.1], [-0.5, 1.1]]))]
    lab = label_run(gt, t, cxy, cyaw, wall, FOV, 0.25)
    assert len(lab.occlusions) == 1
    o = lab.occlusions[0]
    assert o.ped_id == 1
    assert o.t0 == pytest.approx(3.0, abs=0.06)
    assert o.duration == pytest.approx(2.0, abs=0.11)
    assert o.by == ["poly:wall"]
    # in FOV (90 deg): |bearing| <= 45 deg <=> |x| <= 2 -> t in [2, 6]
    assert len(lab.in_fov) == 1
    assert lab.in_fov[0].t0 == pytest.approx(2.0, abs=0.06)
    assert lab.in_fov[0].duration == pytest.approx(4.0, abs=0.11)


def test_occlusion_by_other_pedestrian_disc():
    t = np.arange(0, 4.0001, 0.05)
    n = len(t)
    gt = {1: (t, np.tile([0.0, 4.0], (n, 1))),                      # target straight ahead
          2: (t, np.stack([np.full(n, 0.0), 2.0 - 0.0 * t], axis=1))}  # blocker on the ray
    # blocker moves off the ray at x = 0.1 + 1.0*(t-2) after t=2
    gt[2][1][:, 0] = np.where(t > 2.0, 1.0 * (t - 2.0), 0.0)
    cxy, cyaw = _cam(t, [0, 0], [0, 0], np.pi / 2)
    lab = label_run(gt, t, cxy, cyaw, [], FOV, {1: 0.25, 2: 0.3})
    occ = [o for o in lab.occlusions if o.ped_id == 1]
    assert len(occ) == 1
    # blocker radius 0.3, ray x offset at blocker = its x (target on axis): blocked while x < 0.3 -> t < 2.3
    assert occ[0].t0 == pytest.approx(0.0, abs=0.06)
    assert occ[0].t1 == pytest.approx(2.3, abs=0.1)
    assert occ[0].by == ["ped:2"]


def _crossing_gt(variant, **kw):
    scn = make_crossing_scenario(variant=variant, **kw)
    return scn, trajectories_to_gt(build_trajectories(scn))


def test_crossing_event_labels_and_decision_relevance():
    scn, gt = _crossing_gt("A_continue", lateral_offset=0.6)
    t = np.arange(0, 16.0001, 0.05)
    # robot drives +y at 1 m/s from (-1,-6): at t=6 it is at (-1, 0), 1 m from the crossing point
    cxy, cyaw = _cam(t, [-1.0, -6.0], [0.0, 1.0], np.pi / 2)
    # make the FOV wide enough for the walkers at y ~ 0 to be seen from the robot
    fov = FovParams(h_fov_deg=170.0, min_range=0.3, max_range=10.0)
    lab = label_run(gt, t, cxy, cyaw, [], fov, 0.25, plan_horizon=4.0)
    assert len(lab.events) == 1
    e = lab.events[0]
    assert {e.ped_a, e.ped_b} == {101, 102}
    assert e.t == pytest.approx(6.0, abs=0.06)
    assert e.lateral_offset == pytest.approx(0.6, abs=0.01)
    assert e.angle_deg == pytest.approx(180.0, abs=0.5)
    assert e.t_separate is not None and e.t_separate > e.t
    assert e.robot_dist == pytest.approx(1.0, abs=0.1)
    assert e.min_ttr <= 4.0 and e.decision_relevant
    # a robot that stays 6 m away and does not move is not decision relevant
    sxy, syaw = _cam(t, [-1.0, -6.0], [0.0, 0.0], np.pi / 2)
    lab2 = label_run(gt, t, sxy, syaw, [], fov, 0.25, plan_horizon=4.0)
    assert not lab2.events[0].decision_relevant
    ad = association_difficulty(lab)
    assert ad["n_crossings"] == 1
    assert ad["crossings_per_min"] == pytest.approx(60.0 / 16.0, rel=0.02)
    assert ad["lateral_offset_m"]["median"] == pytest.approx(0.6, abs=0.01)


def test_event_in_turn_back_variant():
    scn, gt = _crossing_gt("B_turn_back", lateral_offset=0.6)
    ev = find_crossing_events(gt)
    assert len(ev) == 1
    assert ev[0].t == pytest.approx(6.0 + 1.2 / 3.0, abs=0.06)
    assert ev[0].lateral_offset == pytest.approx(0.6, abs=0.01)
    assert ev[0].angle_deg == pytest.approx(180.0, abs=1.0)  # approach velocities
    assert ev[0].t_separate is not None


def test_appearance_table_in_association_difficulty():
    scn, gt = _crossing_gt("A_continue")
    t = np.arange(0, 16.0001, 0.05)
    cxy, cyaw = _cam(t, [-1.0, -6.0], [0.0, 1.0], np.pi / 2)
    lab = label_run(gt, t, cxy, cyaw, [], FovParams(170.0, 0.3, 10.0), 0.25)
    skins = {101: "blue", 102: "blue_dE5"}
    ad = association_difficulty(lab, skins, {("blue", "blue_dE5"): 4.0}, "delta_e", similar_delta_e=10.0)
    assert ad["appearance"]["per_event"] == [4.0]
    assert ad["appearance"]["n_similar_events"] == 1
    ad = association_difficulty(lab, skins, {("blue_dE5", "blue"): 25.0}, "delta_e")
    assert ad["appearance"]["n_similar_events"] == 0


# --------------------------------------------------------------------- survivability
def test_survivability_paper_example():
    """Shi et al. Fig. 4c: two static robots, T_max = 3 s; one never hit, one hit after 2 s
    -> (3 + 2) / 2 = 2.5."""
    r_obs, r_rob = 0.4, 0.3
    t = np.arange(0.0, 6.0001, 0.5)
    # obstacle moves along y = 0 to the left from x = 2 + R at 1 m/s: reaches cell (0,0) after 2 s
    R = r_obs + r_rob
    x0 = 2.0 + R
    gt = {1: (t, np.stack([x0 - t, np.zeros(len(t))], axis=1))}
    res = survivability_at(np.array([[0.0, 0.0], [0.0, 3.0]]), gt, r_obs, r_rob, t_max=3.0)
    assert res.times[0] == pytest.approx(2.0, abs=1e-9)
    assert res.times[1] == pytest.approx(3.0)
    assert res.S == pytest.approx(2.5, abs=1e-9)


def test_survivability_grid_hand_computed():
    """Obstacle (r=0.5) moves along y=0 from x=-5 to 5 at 1 m/s, robot r=0.3 -> contact radius
    0.8. Grid cells x in {0,2,4} x y in {-2,0,2} (d_sample = 2 over [-1,5]x[-3,3]); only y=0 cells
    are hit: first contact at x_obs = x - 0.8 -> t = x + 4.2 = 4.2, 6.2, 8.2. T_max = 6:
    S = (4.2 + 6 + 6 + 6*6) / 9 = 5.8."""
    t = np.arange(0.0, 10.0001, 0.5)
    gt = {7: (t, np.stack([-5.0 + t, np.zeros(len(t))], axis=1))}
    res = survivability(gt, 0.5, 0.3, [-1.0, 5.0, -3.0, 3.0], d_sample=2.0, t_max=6.0)
    assert res.n_cells == 9
    assert res.S == pytest.approx(5.8, abs=1e-9)
    assert res.S_norm == pytest.approx(5.8 / 6.0)
    assert res.difficulty_0_10 == pytest.approx(10 * (1 - 5.8 / 6.0))


def test_survivability_free_space_only():
    """A polygon covering the cell (2, 0) (inflated by the robot radius) removes it from the
    sample, so S is the mean over the remaining 8 cells: (4.2 + 6 + 6*6) / 8 = 5.775."""
    t = np.arange(0.0, 10.0001, 0.5)
    gt = {7: (t, np.stack([-5.0 + t, np.zeros(len(t))], axis=1))}
    poly = np.array([[1.5, -0.5], [2.5, -0.5], [2.5, 0.5], [1.5, 0.5]])
    res = survivability(gt, 0.5, 0.3, [-1.0, 5.0, -3.0, 3.0], d_sample=2.0, t_max=6.0, polygons=[poly])
    assert res.n_grid == 9 and res.n_cells == 8
    assert res.S == pytest.approx((4.2 + 6.0 + 6 * 6.0) / 8.0, abs=1e-9)


def test_survivability_initial_overlap_and_absent_obstacle():
    t = np.array([0.0, 0.5, 1.0])
    gt = {1: (t, np.zeros((3, 2)))}
    res = survivability_at(np.array([[0.2, 0.0]]), gt, 0.5, 0.3, t_max=5.0)
    assert res.S == 0.0
    res = survivability_at(np.array([[3.0, 0.0]]), gt, 0.5, 0.3, t_max=5.0)
    assert res.S == 5.0


# --------------------------------------------------------------------- sensing range = axial depth
def test_fov_range_is_axial_depth_not_euclidean():
    from scot_bench.labeler import axial_depth, fov_mask
    fov = FovParams(87.0, 0.3, 7.0)
    yaw = 0.7
    cam = np.array([2.0, -1.0])
    fwd = np.array([np.cos(yaw), np.sin(yaw)])
    left = np.array([-np.sin(yaw), np.cos(yaw)])

    def pt(z, bearing_deg):
        return cam + fwd * z + left * z * np.tan(np.radians(bearing_deg))

    pts = np.array([pt(6.9, 40.0), pt(7.1, 0.0), pt(6.9, -40.0), pt(6.9, 44.0), pt(0.29, 0.0), pt(0.31, 5.0)])
    assert np.linalg.norm(pts[0] - cam) == pytest.approx(9.0, abs=0.02)     # Euclidean 9 m, yet in range
    assert axial_depth(cam, yaw, pts) == pytest.approx([6.9, 7.1, 6.9, 6.9, 0.29, 0.31])
    assert fov_mask(cam, yaw, pts, fov).tolist() == [True, False, True, False, False, True]


def test_fov_legacy_names_and_scene_keys(tmp_path):
    from scot_bench.scenario import load_scenario
    f = FovParams(h_fov_deg=170.0, min_range=0.3, max_range=10.0)          # legacy keywords
    assert (f.min_depth, f.max_depth, f.min_range, f.max_range) == (0.3, 10.0, 0.3, 10.0)
    assert f == FovParams(170.0, 0.3, 10.0)
    base = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "example_crossing_A.yaml")).read()
    assert "min_depth: 0.3, max_depth: 8.0}" in base
    old = tmp_path / "old.yaml"
    old.write_text(base.replace("min_depth: 0.3, max_depth: 8.0", "min_range: 0.3, max_range: 6.5"))
    assert load_scenario(str(old)).camera.max_depth == 6.5                      # old key still read
    new = tmp_path / "new.yaml"
    new.write_text(base.replace("min_depth: 0.3, max_depth: 8.0", "min_depth: 0.4, max_depth: 5.5"))
    scn = load_scenario(str(new))
    assert (scn.camera.min_depth, scn.camera.max_depth, scn.camera.max_range) == (0.4, 5.5, 5.5)
    d = scn.to_dict()["camera"]
    assert d["max_depth"] == 5.5 and d["max_range"] == 5.5                      # both keys written
