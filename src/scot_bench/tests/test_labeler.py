import numpy as np
import pytest

from scot_bench.labeler import FovParams, find_crossing_events, label_run
from scot_bench.scenario import scenario_from_dict
from scot_bench.trajectory import build_trajectories
from timed_scenes import crossing_scene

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


def _crossing_gt(**kw):
    return {pid: (tr.t, tr.xy) for pid, tr in build_trajectories(scenario_from_dict(crossing_scene(**kw))).items()}


def test_crossing_event_labels_and_decision_relevance():
    gt = _crossing_gt(lateral_offset=0.6)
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


def test_event_at_an_oblique_crossing():
    ev = find_crossing_events(_crossing_gt(lateral_offset=0.7, relative_angle_deg=90.0, speed=1.1))
    assert len(ev) == 1
    assert ev[0].t == pytest.approx(6.0, abs=0.06)
    assert ev[0].lateral_offset == pytest.approx(0.7, abs=0.01)
    assert ev[0].angle_deg == pytest.approx(90.0, abs=1.0)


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


def test_fov_alias_names():
    f = FovParams(h_fov_deg=170.0, min_range=0.3, max_range=10.0)          # alias keywords
    assert (f.min_depth, f.max_depth, f.min_range, f.max_range) == (0.3, 10.0, 0.3, 10.0)
    assert f == FovParams(170.0, 0.3, 10.0)
