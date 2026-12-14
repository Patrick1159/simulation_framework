import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import scot_static as ss  # noqa: E402


def cam_to_odom_rotation():
    """Optical frame (x right, y down, z forward) of a camera looking along +x_odom: x_o = z_c, y_o = -x_c, z_o = -y_c."""
    return np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)


R = cam_to_odom_rotation()
T = (1.0, 2.0, 0.46)   # camera position in odom


def to_cam(p_odom):
    """odom point -> camera frame (inverse of p_o = R p_c + T)."""
    return R.T @ (np.asarray(p_odom, dtype=float) - np.asarray(T))


def test_rotation_from_quaternion():
    # 90 deg about z: x -> y
    s = np.sqrt(0.5)
    Rz = ss.quat_to_rot(0, 0, s, s)
    assert np.allclose(Rz @ [1, 0, 0], [0, 1, 0], atol=1e-12)
    assert np.allclose(ss.quat_to_rot(0, 0, 0, 1), np.eye(3))


def test_points_inside_exported_footprint_removed_others_kept():
    ped = np.array([4.0, 2.0])                       # exported pedestrian centre (odom, ground plane)
    box = np.array([5.0, 3.5])                       # static box, not exported
    pts_odom = [(4.0, 2.0, 1.0), (4.2, 2.1, 0.3), (3.7, 1.9, 1.5),    # pedestrian points at several heights
                (5.0, 3.5, 0.5), (5.1, 3.4, 0.9),                   # box
                (4.6, 2.0, 1.0)]                                    # 0.6 m from the pedestrian centre: outside r 0.4
    cam = np.array([to_cam(p) for p in pts_odom], dtype=np.float32)
    kept, n_removed = ss.filter_points(cam, R, T, np.array([ped]), 0.4)
    assert n_removed == 3 and kept.shape == (3, 3)
    kept_odom = ss.transform_points(kept.astype(float), R, T)
    assert np.allclose(sorted(map(tuple, np.round(kept_odom, 3))), sorted(map(tuple, np.round(np.array(pts_odom[3:]), 3))), atol=1e-3)
    # the output stays in the CAMERA frame (the costmap ray-traces from the sensor origin)
    assert np.allclose(kept[0], to_cam(pts_odom[3]), atol=1e-4) or np.allclose(kept[0], to_cam(pts_odom[4]), atol=1e-4) or np.allclose(kept[0], to_cam(pts_odom[5]), atol=1e-4)


def test_nothing_exported_nothing_removed():
    cam = np.array([to_cam((4.0, 2.0, 1.0))], dtype=np.float32)
    kept, n = ss.filter_points(cam, R, T, np.zeros((0, 2)), 0.4)
    assert n == 0 and kept.shape == (1, 3)
    kept, n = ss.filter_points(np.zeros((0, 3), dtype=np.float32), R, T, np.array([[4.0, 2.0]]), 0.4)
    assert n == 0 and kept.shape == (0, 3)


def test_every_mode_of_an_exported_track_removes_points():
    # two modes of one track (keep / swap) at different positions: both footprints are exported
    centers = ss.mode_centers([((4.0, 2.0), (4.0, 2.2)), ((6.0, 2.0), (6.0, 2.2))], t_msg=10.0, t_points=10.0, dt=0.2)
    # position at `now` = 2 p0 - p1
    assert np.allclose(centers, [[4.0, 1.8], [6.0, 1.8]])
    cam = np.array([to_cam((4.0, 1.8, 1.0)), to_cam((6.0, 1.85, 1.0)), to_cam((8.0, 1.8, 1.0))], dtype=np.float32)
    kept, n = ss.filter_points(cam, R, T, centers, 0.4)
    assert n == 2 and kept.shape[0] == 1


def test_latency_compensation_moves_footprint_back():
    # pedestrian moving +y at 1 m/s; cloud stamped 0.3 s before the message: footprint is 0.3 m behind the 'now' position
    modes = [((4.0, 2.2), (4.0, 2.4))]    # poses at now+0.2 and now+0.4 -> now position y = 2.0, v = 1 m/s
    c = ss.mode_centers(modes, t_msg=10.0, t_points=9.7, dt=0.2)
    assert np.allclose(c, [[4.0, 1.7]])
    # a point at the position of the cloud stamp is removed, one at the now position (0.3 m away < r) is also removed at r = 0.4
    c = ss.mode_centers(modes, t_msg=10.0, t_points=9.7, dt=0.2)
    assert ss.inside_footprints(np.array([[4.0, 1.7], [4.0, 2.3]]), c, 0.4).tolist() == [True, False]
    # a single-pose mode is a stationary footprint
    assert np.allclose(ss.mode_centers([((1.0, 1.0), None)], 10.0, 9.0, 0.2), [[1.0, 1.0]])


# ---- per-obstacle exclusion radius (r_i + 0.1; r_i <= 0 -> the fallback 0.3 + 0.1) --------

def test_exclusion_radii_own_radius_plus_margin_and_fallback():
    r = ss.exclusion_radii([0.25, 0.51, 0.0, -1.0, float("nan")], fallback=0.4, margin=0.1)
    assert np.allclose(r, [0.35, 0.61, 0.4, 0.4, 0.4])


def test_per_obstacle_radius_removes_a_cart_rim_that_the_fixed_radius_leaks():
    centers = np.array([[4.0, 0.0], [8.0, 0.0]])
    rim = np.array([to_cam((4.0, 0.55, 1.0)), to_cam((8.0, 0.55, 1.0))], dtype=np.float32)   # 0.55 m from each centre
    _, n_fixed = ss.filter_points(rim, R, T, centers, 0.4)
    assert n_fixed == 0                                                      # fixed 0.4: both rim points stay in the static cloud
    kept, n = ss.filter_points(rim, R, T, centers, ss.exclusion_radii([0.51, 0.25], 0.4))   # cart r 0.51 -> 0.61, person 0.25 -> 0.35
    assert n == 1 and kept.shape[0] == 1                                     # the cart's rim point goes, the person's (0.55 > 0.35) stays


def test_scalar_radius_unchanged():
    c = np.array([[4.0, 0.0]])
    assert ss.inside_footprints(np.array([[4.3, 0.0], [4.5, 0.0]]), c, 0.4).tolist() == [True, False]
