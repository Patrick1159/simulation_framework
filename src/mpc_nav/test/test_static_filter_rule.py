"""The footprint rule of the static points filter with the measured body half width, and the time alignment of its centres. ROS-free."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import scot_static as ss  # noqa: E402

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

