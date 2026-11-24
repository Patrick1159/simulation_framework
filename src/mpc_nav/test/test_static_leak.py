"""static_leak.py (leak measurement) and the footprint rule of the static filter with the measured body half width. ROS-free."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import scot_static as ss  # noqa: E402
import static_leak as sl  # noqa: E402

HW = 0.32
R_PED = 0.25


def ring(centre, radius, n=16, z=1.0):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.stack([centre[0] + radius * np.cos(a), centre[1] + radius * np.sin(a), np.full(n, z)], 1)


def test_removal_radius_is_exported_radius_plus_body_half_width():
    r = ss.exclusion_radii([R_PED, 0.0, float("nan")], fallback=0.4, margin=HW)
    assert r == pytest.approx([R_PED + HW, 0.4, 0.4])


def test_body_points_between_the_old_and_the_new_radius_are_removed_now():
    # body surface points at 0.45 m from the GT centre (K: the actor is wider than r + 0.1 = 0.35)
    pts = ring((2.0, 0.0), 0.45)
    c = np.array([[2.0, 0.0]])
    old = ss.inside_footprints(pts[:, :2], c, R_PED + 0.10)
    new = ss.inside_footprints(pts[:, :2], c, R_PED + HW)
    assert not old.any() and new.all()


def test_time_alignment_moves_the_centre_to_the_cloud_stamp():
    # CV obstacle published at t = 10.0 with poses at now + dt, now + 2dt; v = (1, 0); the cloud was taken 0.2 s earlier
    dt, v, now = 0.2, np.array([1.0, 0.0]), 10.0
    p0 = np.array([5.0, 0.0]) + v * dt                  # pose at now + dt
    p1 = p0 + v * dt
    c = ss.mode_centers([(p0, p1)], now, now - 0.2, dt)
    assert c[0] == pytest.approx([4.8, 0.0])
    c = ss.mode_centers([(p0, p1)], now, now + 0.05, dt)
    assert c[0] == pytest.approx([5.05, 0.0])


def _leak(c_x):
    gt = np.array([[3.0, 0.0]])
    c = np.array([[c_x, 0.0]])
    pts = np.vstack([ring((3.0, 0.0), 0.45), np.array([[3.0, 2.0, 1.0], [6.0, 0.0, 1.0]])])    # 16 body points at 0.45 m + 2 far points
    xy = pts[:, :2]
    return sl.leak_counts(xy, ss.inside_footprints(xy, c, R_PED + HW), ss.inside_footprints(xy, c, R_PED + 0.10), gt, c, cam_xy=(0.0, 0.0), leak_radius=0.7)


def test_leak_aligned_centre_new_rule_removes_all_body_points_old_rule_none():
    out = _leak(3.0)
    assert out["n_in"] == 18 and out["n_in_near"] == 16
    assert out["n_leak"] == 0 and out["n_leak_old_rule"] == 16
    assert out["align_err_mean"] == pytest.approx(0.0, abs=1e-12) and out["leak_min_cam_dist"] == float("inf")


def test_leak_with_a_pose_error_of_0p2_m_the_far_side_of_the_body_still_leaks():
    out = _leak(3.2)                                   # exported pose 0.2 m from the GT pose: the far body points are at 0.65 m > 0.57 m
    assert 0 < out["n_leak"] < out["n_leak_old_rule"] <= 16
    assert out["align_err_mean"] == pytest.approx(0.2) and out["align_err_max"] == pytest.approx(0.2)
    assert out["leak_min_cam_dist"] > 2.0


def test_leak_counts_reports_leaking_points_and_their_camera_distance():
    gt = np.array([[3.0, 0.0]])
    xy = np.array([[2.6, 0.0], [3.0, 0.5], [9.0, 9.0]])
    out = sl.leak_counts(xy, np.zeros(3, bool), np.zeros(3, bool), gt, np.zeros((0, 2)), cam_xy=(0.0, 0.0))
    assert out["n_in_near"] == 2 and out["n_leak"] == 2 and out["n_leak_old_rule"] == 2
    assert out["leak_min_cam_dist"] == pytest.approx(2.6) and np.isnan(out["align_err_mean"])


def test_leak_counts_without_gt():
    out = sl.leak_counts(np.array([[1.0, 1.0]]), np.zeros(1, bool), np.zeros(1, bool), np.zeros((0, 2)), np.zeros((0, 2)), (0, 0))
    assert out["n_in_near"] == 0 and out["n_leak"] == 0


def test_gt_buffer_interpolates_and_rejects_outside():
    b = sl.GtBuffer()
    b.add(1.0, {1: (0.0, 0.0)})
    b.add(1.1, {1: (1.0, 2.0)})
    assert b.at(1.05)[1] == pytest.approx((0.5, 1.0))
    assert b.at(0.9) is None and b.at(1.5) is None
    b.add(1.05, {1: (9, 9)})                            # out of order: ignored
    assert b.at(1.1)[1] == pytest.approx((1.0, 2.0))


def test_known_static_points_are_not_counted_and_leak_is_split_by_export_state():
    gt = np.array([[3.0, 0.0], [6.0, 3.0]])
    c = np.array([[3.0, 0.0]])                           # only the first pedestrian is exported
    xy = np.array([[3.5, 0.0], [3.0, 0.65], [6.2, 3.0], [3.0, -0.6]])
    wall = np.array([False, False, False, True])         # the last point lies on a known wall
    z = np.zeros(4, bool)
    out = sl.leak_counts(xy, z, z, gt, c, (0.0, 0.0), known_static=wall)
    assert out["n_in_near_all"] == 4 and out["n_in_near"] == 3 and out["n_leak"] == 3
    assert out["n_leak_exported"] == 2 and out["n_leak_unexported"] == 1
