import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import gt_frontend as gt  # noqa: E402

FX, W = 337.2, 640          # scot_disc depth camera: 87 deg


def test_half_fov_is_43p5_degrees():
    assert math.degrees(gt.half_fov(FX, W)) == pytest.approx(43.5, abs=0.05)


def test_agent_ids():
    assert gt.agent_track_id("ped12") == 12 and gt.agent_track_id("ped0") == 0
    assert gt.agent_track_id("agent_3") is None and gt.agent_track_id("ped1a") is None and gt.agent_track_id("xped1") is None


def test_in_view_depth_limits():
    assert gt.in_view([0, 0, 0.3], FX, W) and gt.in_view([0, 0, 7.0], FX, W)
    assert not gt.in_view([0, 0, 0.29], FX, W) and not gt.in_view([0, 0, 7.01], FX, W)
    assert not gt.in_view([0, 0, -2.0], FX, W)           # behind the camera


def test_in_view_fov_edge():
    z = 3.0
    xe = z * math.tan(math.radians(43.5))
    assert gt.in_view([xe * 0.99, 0, z], FX, W) and gt.in_view([-xe * 0.99, 0, z], FX, W)
    assert not gt.in_view([xe * 1.02, 0, z], FX, W) and not gt.in_view([-xe * 1.02, 0, z], FX, W)
    assert not gt.in_view([5.0, 0, 0.5], FX, W)          # far to the side, near


def yaw_R_cw(yaw, cam_xy):
    """Camera optical frame for a camera at cam_xy heading yaw in odom (optical z = heading, x = right = -left, y = down):
    returns (R_cw, t_cw) of lookup_transform(optical, odom)."""
    c, s = math.cos(yaw), math.sin(yaw)
    # optical axes expressed in odom: z -> (c, s, 0), x -> (s, -c, 0) (right), y -> (0, 0, -1) (down)
    R_wc = np.array([[s, 0.0, c], [-c, 0.0, s], [0.0, -1.0, 0.0]])
    R_cw = R_wc.T
    t_cw = -R_cw @ np.array([cam_xy[0], cam_xy[1], 0.55])
    return R_cw, t_cw


def test_to_camera_axes():
    R, t = yaw_R_cw(math.pi / 2, (1.0, 2.0))             # camera looks along +y
    p = gt.to_camera([1.0, 5.0, 0.55], R, t)
    assert p == pytest.approx([0.0, 0.0, 3.0], abs=1e-9)
    p = gt.to_camera([2.0, 5.0, 0.55], R, t)              # to the +x side when looking along +y = right
    assert p[0] == pytest.approx(1.0) and p[2] == pytest.approx(3.0)


def test_visible_tracks_pose_gating():
    R, t = yaw_R_cw(0.0, (0.0, 0.0))                     # looks along +x
    states = {1: (3.0, 0.0, 0.0, 1.0),                    # ahead
              2: (3.0, 2.0, 0.5, 0.0),                    # 33.7 deg left: inside
              3: (3.0, 3.0, 0.0, 0.0),                    # 45 deg: outside (> 43.5)
              4: (-2.0, 0.0, 0.0, 0.0),                   # behind
              5: (7.5, 0.0, 0.0, 0.0),                    # too far
              6: (0.2, 0.0, 0.0, 0.0)}                    # too close
    vis = gt.visible_tracks(states, R, t, FX, W)
    assert [v[0] for v in vis] == [1, 2]
    assert vis[1][1:] == (3.0, 2.0, 0.5, 0.0)


def test_state_at_interpolates_between_samples():
    s = [(1.00, {1: (0.0, 0.0, 1.0, 0.0)}), (1.02, {1: (0.02, 0.0, 1.0, 0.0)})]
    st = gt.state_at(s, 1.01)
    assert st[1] == pytest.approx((0.01, 0.0, 1.0, 0.0))
    assert gt.state_at(s, 0.9) is None                    # before the first sample


def test_state_at_extrapolates_and_goes_stale():
    s = [(1.00, {1: (0.0, 0.0, 1.0, -2.0)})]
    st = gt.state_at(s, 1.1)
    assert st[1] == pytest.approx((0.1, -0.2, 1.0, -2.0))
    assert gt.state_at(s, 1.5) is None                    # older than max_extrapolation


def test_state_at_drops_agents_missing_in_a_bracket():
    s = [(1.0, {1: (0, 0, 0, 0), 2: (1, 1, 0, 0)}), (1.02, {1: (0, 0, 0, 0)})]
    assert set(gt.state_at(s, 1.01)) == {1}


def test_agent_radii_person_default_and_explicit():
    scene = {"pedestrians": [{"id": 1, "radius": 0.25}, {"id": 2}, {"id": 3, "kind": "person", "radius": 0.3}]}
    assert gt.agent_radii(scene) == {1: 0.25, 2: 0.25, 3: 0.3}


def test_agent_radii_non_person_is_the_enclosing_circle_of_the_footprint():
    scene = {"pedestrians": [{"id": 1, "radius": 0.25},
                             {"id": 2, "kind": "box", "size": [0.4, 0.4, 0.3], "radius": 0.2828},
                             {"id": 3, "kind": "cart", "size": [0.9, 0.5, 1.0], "radius": 0.45}]}   # yaml radius ignored
    r = gt.agent_radii(scene)
    assert r[1] == 0.25
    assert r[2] == pytest.approx(0.5 * math.hypot(0.4, 0.4))
    assert r[3] == pytest.approx(0.5 * math.hypot(0.9, 0.5)) and r[3] == pytest.approx(0.5148, abs=1e-4)


def test_agent_radii_non_person_without_size_falls_back_to_radius():
    assert gt.agent_radii({"pedestrians": [{"id": 4, "kind": "cart", "radius": 0.4}]}) == {4: 0.4}
    assert gt.agent_radii({}) == {} and gt.agent_radii(None) == {}


def test_agent_radii_on_the_i10_scene_yaml():
    import yaml
    p = os.path.join(os.path.dirname(__file__), "..", "..", "..", "harness", "arena", "scot", "scenes", "i10_test",
                     "arena_i10_test_map_empty.yaml")
    if not os.path.exists(p):
        pytest.skip("scene yaml not in this tree")
    r = gt.agent_radii(yaml.safe_load(open(p)))
    assert r[1] == 0.25 and r[2] == pytest.approx(0.2828, abs=1e-3)
