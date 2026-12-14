"""Oracle (camera-limited) front end: visibility of a disc, occlusion by the static world and by other pedestrians, coasting, velocity at the frame
stamp. Synthetic geometry only (ROS-free)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import gt_frontend as gt  # noqa: E402

FX, W = 337.2, 640
HF = math.degrees(gt.half_fov(FX, W))          # 43.5 deg
CAM = np.array([0.0, 0.0])
FWD = np.array([1.0, 0.0])
RIGHT = np.array([0.0, -1.0])                  # optical x = right = -y_odom for a camera looking along +x


class Box:
    """Static raster stub: occupied inside the axis-aligned rectangles [(x0, y0, x1, y1)]."""
    def __init__(self, *rects):
        self.rects = rects

    def lookup(self, xs, ys):
        xs, ys = np.asarray(xs, float), np.asarray(ys, float)
        out = np.zeros(np.broadcast(xs, ys).shape, bool)
        for (x0, y0, x1, y1) in self.rects:
            out |= (xs >= x0) & (xs <= x1) & (ys >= y0) & (ys <= y1)
        return out


def at_bearing(deg, d):
    """Point at distance d, `deg` degrees to the LEFT of the optical axis (positive = left)."""
    a = math.radians(deg)
    return (d * math.cos(a), d * math.sin(a))


def vis(centre, r=0.25, occ=None, others=()):
    return gt.oracle_visibility(CAM, FWD, RIGHT, centre, r, FX, W, occ, others)


# ---------------------------------------------------------------- FOV: the disc, not the centre
def test_centre_inside_fov_is_visible():
    v, reason, n, c = vis((3.0, 0.0))
    assert v and reason == "visible" and n == gt.N_RAYS and c == n


def test_centre_outside_but_body_inside_fov_is_visible():
    # centre 45 deg (> 43.5 half FOV) at 3 m: the disc subtends +-4.8 deg, so its edge reaches 40.2 deg. The old centre gate dropped it.
    p = at_bearing(45.0, 3.0)
    assert not gt.in_view(gt.to_camera([p[0], p[1], 0.0], *yaw_R_cw(0.0, (0, 0))), FX, W)       # old rule: not in view
    v, reason, _, _ = vis(p)
    assert v and reason == "visible"


def test_body_completely_outside_fov():
    v, reason, n, c = vis(at_bearing(50.0, 3.0))
    assert not v and reason == "fov" and n == 0 and c == 0
    v, reason, _, _ = vis(at_bearing(-50.0, 3.0))
    assert not v and reason == "fov"
    v, reason, _, _ = vis((-3.0, 0.0))                  # behind the camera
    assert not v and reason == "fov"


def test_fov_edge_is_exact():
    # centre at bearing b, d = 4: tangent bearing offset asin(0.25 / 4) = 3.58 deg. Just inside / just outside the half FOV 43.5 deg.
    beta = math.degrees(math.asin(0.25 / 4.0))
    assert vis(at_bearing(HF + beta - 0.2, 4.0))[0]
    r = vis(at_bearing(HF + beta + 0.2, 4.0))
    assert not r[0] and r[1] == "fov"


# ---------------------------------------------------------------- depth range of the hit points
def test_depth_limits_use_the_body_not_the_centre():
    assert vis((7.2, 0.0))[0]                           # centre beyond 7 m, front of the disc at 6.95 m: visible
    v, reason, _, _ = vis((7.4, 0.0))                   # nearest point 7.15 m: nothing returns
    assert not v and reason == "depth"
    assert vis((0.5, 0.0))[0]                           # front at 0.25 m on the axis, but the flanks return > 0.3 m
    v, reason, _, _ = vis((0.4, 0.0))                   # every sample hit is nearer than 0.3 m axial depth
    assert not v and reason == "depth"
    v, reason, _, _ = vis((0.1, 0.0))                   # camera inside the disc
    assert not v and reason == "depth"


# ---------------------------------------------------------------- occlusion by the static world
def test_wall_in_front_occludes():
    wall = Box((2.0, -1.0, 2.2, 1.0))
    v, reason, n, c = vis((4.0, 0.0), occ=wall)
    assert not v and reason == "occluded" and n == gt.N_RAYS and c == 0


def test_wall_covering_only_part_of_the_body_leaves_it_visible():
    # a pillar of width 0.1 on the axis at 2 m hides only the centre rays of a pedestrian at 4 m (subtends +-3.6 deg, pillar +-1.4 deg)
    pillar = Box((2.0, -0.05, 2.1, 0.05))
    v, reason, n, c = vis((4.0, 0.0), occ=pillar)
    assert v and reason == "visible" and 0 < c < n


def test_pedestrian_beyond_the_wall_end_is_visible_behind_it_is_not():
    wall = Box((2.0, 0.0, 2.2, 3.0))                    # wall on the left side only
    assert vis(at_bearing(-10.0, 4.0), occ=wall)[0]     # to the right of the wall end
    v, reason, _, _ = vis(at_bearing(15.0, 4.0), occ=wall)
    assert not v and reason == "occluded"


def test_wall_touching_the_pedestrian_does_not_hide_it():
    # the wall starts right at the near side of the disc (x = 3.75): the end gap keeps the ray from stopping in the wall cell it ends on
    wall = Box((3.76, -2.0, 4.0, 2.0))
    assert vis((4.0, 0.0), occ=wall)[0]


def test_no_static_map_means_no_static_occlusion():
    assert vis((4.0, 0.0), occ=None)[0]


# ---------------------------------------------------------------- occlusion by other pedestrians
def test_pedestrian_behind_a_pedestrian_is_occluded():
    near = ((3.0, 0.0), 0.25)
    v, reason, _, c = vis((5.0, 0.0), others=[near])
    assert not v and reason == "occluded" and c == 0


def test_pedestrian_partly_behind_another_is_visible():
    near = ((3.0, 0.0), 0.25)
    far = (5.0, 0.55)                                   # bearing 6.3 deg, +-2.9 deg; near subtends +-4.8 deg
    v, reason, n, c = vis(far, others=[near])
    assert v and 0 < c < n


def test_nearer_pedestrian_off_the_ray_does_not_occlude():
    assert vis((5.0, 0.0), others=[((3.0, 1.5), 0.25)])[0]


def test_pedestrian_behind_the_camera_side_does_not_occlude():
    assert vis((3.0, 0.0), others=[((5.0, 0.0), 0.25)])[0]


# ---------------------------------------------------------------- camera pose helper, Oracle state machine, coasting
def yaw_R_cw(yaw, cam_xy):
    c, s = math.cos(yaw), math.sin(yaw)
    R_wc = np.array([[s, 0.0, c], [-c, 0.0, s], [0.0, -1.0, 0.0]])
    R_cw = R_wc.T
    return R_cw, -R_cw @ np.array([cam_xy[0], cam_xy[1], 0.55])


def test_camera_plane_axes():
    R, t = yaw_R_cw(math.pi / 2, (1.0, 2.0))            # looks along +y
    c, f, r, z = gt.camera_plane(R, t)
    assert c == pytest.approx([1.0, 2.0]) and f == pytest.approx([0.0, 1.0]) and r == pytest.approx([1.0, 0.0]) and z == pytest.approx(0.55)


def make(occ=None, **kw):
    return gt.Oracle(FX, W, occ=occ, **kw)


def frame(o, t, states, radii=None, yaw=0.0, cam=(0.0, 0.0)):
    R, tc = yaw_R_cw(yaw, cam)
    return o.update(t, states, radii or {}, R, tc)


def test_visible_pedestrian_is_exported_confirmed_with_exact_state():
    o = make()
    tracks, rows = frame(o, 1.0, {7: (3.0, 0.2, 0.5, -0.1)}, {7: 0.3})
    assert tracks == [dict(id=7, x=3.0, y=0.2, vx=0.5, vy=-0.1, status=gt.STATUS_CONFIRMED, radius=0.3, last_update=1.0)]
    r = rows[0]
    assert r["visible"] == 1 and r["reason"] == "visible" and r["exported"] == 1 and r["status"] == "confirmed"


def test_default_radius_for_agents_missing_from_the_scene():
    o = make(default_radius=0.25)
    tracks, _ = frame(o, 0.0, {9: (3.0, 0.0, 0.0, 0.0)}, {})
    assert tracks[0]["radius"] == 0.25


def test_never_visible_pedestrian_is_never_exported():
    o = make()
    for k in range(5):
        tracks, rows = frame(o, 0.1 * k, {1: (-3.0, 0.0, 1.0, 0.0)})
        assert tracks == [] and rows[0]["reason"] == "fov" and rows[0]["exported"] == 0


def test_coasting_cv_extrapolation_then_drop_at_the_timeout():
    wall = Box((2.0, -2.0, 2.2, 2.0))
    o = make(occ=wall)
    # visible at t = 0 (x = 1.0 in front of the wall), moving in +x at 1 m/s and then behind the wall
    tr, _ = frame(o, 0.0, {1: (1.0, 0.0, 1.0, 0.3)})
    assert tr[0]["status"] == gt.STATUS_CONFIRMED
    # t = 0.2: pedestrian is at x = 3.0 behind the wall (GT), occluded -> exported at the CV extrapolation of the LAST VISIBLE state, not the GT
    tr, rows = frame(o, 0.2, {1: (3.0, 0.06, 1.0, 0.3)})
    assert len(tr) == 1 and tr[0]["status"] == gt.STATUS_COASTING
    assert (tr[0]["x"], tr[0]["y"], tr[0]["vx"], tr[0]["vy"]) == pytest.approx((1.2, 0.06, 1.0, 0.3))
    assert tr[0]["last_update"] == 0.0
    assert rows[0]["visible"] == 0 and rows[0]["reason"] == "coasting" and rows[0]["geom_reason"] == "occluded" and rows[0]["exported"] == 1
    assert rows[0]["t_since_visible"] == pytest.approx(0.2)
    tr, _ = frame(o, 0.5, {1: (4.0, 0.15, 1.0, 0.3)})           # age exactly 0.5 s: still exported
    assert len(tr) == 1 and tr[0]["x"] == pytest.approx(1.5)
    tr, rows = frame(o, 0.51, {1: (4.0, 0.15, 1.0, 0.3)})       # older than UNMATCHED_PUBLISH_TIMEOUT: dropped
    assert tr == [] and rows[0]["reason"] == "occluded" and rows[0]["exported"] == 0
    tr, rows = frame(o, 0.7, {1: (4.5, 0.2, 1.0, 0.3)})
    assert tr == []


def test_coasting_timeout_constant_is_the_scot_value():
    assert gt.UNMATCHED_PUBLISH_TIMEOUT == 0.5 and gt.ORACLE_NAME == "oracle (camera-limited)"


def test_reentering_view_is_confirmed_again_and_resets_the_clock():
    wall = Box((2.0, -2.0, 2.2, 2.0))
    o = make(occ=wall)
    frame(o, 0.0, {1: (1.0, 0.0, 1.0, 0.0)})
    tr, _ = frame(o, 0.3, {1: (3.0, 0.0, 1.0, 0.0)})
    assert tr[0]["status"] == gt.STATUS_COASTING
    tr, rows = frame(o, 0.4, {1: (1.2, 0.0, 0.0, 0.0)})         # in front of the wall again
    assert tr[0]["status"] == gt.STATUS_CONFIRMED and tr[0]["x"] == 1.2 and rows[0]["reason"] == "visible"
    tr, _ = frame(o, 0.8, {1: (3.0, 0.0, 0.0, 0.0)})            # lost again at 0.4: age 0.4 -> coasting from the new last state
    assert tr[0]["status"] == gt.STATUS_COASTING and tr[0]["x"] == pytest.approx(1.2)


def test_pedestrian_leaving_the_fov_coasts_with_reason_fov_in_geom():
    o = make()
    frame(o, 0.0, {1: (3.0, 2.5, 0.0, 1.0)})                    # 39.8 deg left: visible
    tr, rows = frame(o, 0.2, {1: (3.0, 3.5, 0.0, 1.0)})         # 49 deg: out
    assert tr[0]["status"] == gt.STATUS_COASTING and rows[0]["geom_reason"] == "fov"
    assert tr[0]["y"] == pytest.approx(2.7)


def test_pedestrian_absent_from_the_agent_message_keeps_coasting_then_drops():
    o = make()
    frame(o, 0.0, {1: (3.0, 0.0, 1.0, 0.0), 2: (4.0, 0.5, 0.0, 0.0)})
    tr, rows = frame(o, 0.3, {2: (4.0, 0.5, 0.0, 0.0)})
    assert [d["id"] for d in tr] == [1, 2] and tr[0]["status"] == gt.STATUS_COASTING and tr[0]["x"] == pytest.approx(3.3)
    assert any(r["id"] == 1 and r["geom_reason"] == "absent" for r in rows)
    tr, _ = frame(o, 0.6, {2: (4.0, 0.5, 0.0, 0.0)})
    assert [d["id"] for d in tr] == [2]


def test_nonvisible_pedestrian_still_occludes_others():
    # pedestrian 1 stands behind the camera's FOV edge but another one hides behind pedestrian 2: ids sorted, occlusion uses every disc in `states`
    o = make()
    tr, rows = frame(o, 0.0, {1: (3.0, 0.0, 0.0, 0.0), 2: (6.0, 0.0, 0.0, 0.0)})
    assert [d["id"] for d in tr] == [1]
    assert {r["id"]: r["reason"] for r in rows} == {1: "visible", 2: "occluded"}


def test_camera_heading_is_used():
    o = make()
    tr, _ = frame(o, 0.0, {1: (3.0, 0.0, 0.0, 0.0)}, yaw=math.pi)        # looking along -x: the pedestrian is behind
    assert tr == []
    tr, _ = frame(o, 0.1, {1: (0.0, 3.0, 0.0, 0.0)}, yaw=math.pi / 2)    # looking along +y: ahead
    assert len(tr) == 1


# ---------------------------------------------------------------- velocity at the frame stamp
def test_state_at_velocity_is_the_value_at_the_frame_stamp():
    s = [(1.00, {1: (0.0, 0.0, 0.0, 0.0)}), (1.10, {1: (0.05, 0.0, 1.0, 0.0)})]
    st = gt.state_at(s, 1.05)
    assert st[1] == pytest.approx((0.025, 0.0, 0.5, 0.0))
    st = gt.state_at(s, 1.10)
    assert st[1][2] == pytest.approx(1.0)                                # not the preceding sample's 0.0


# ---------------------------------------------------------------- known static source: occluding clutter only (flag) or all (KnownStatic)
def _write_map(tmp_path):
    from PIL import Image
    img = np.full((200, 200), 254, np.uint8)
    img[:, :4] = 0                                                       # a wall at x < 0.2 m (resolution 0.05, origin 0)
    Image.fromarray(img).save(tmp_path / "map.png")
    (tmp_path / "map.yaml").write_text("image: map.png\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    (tmp_path / "clutter.csv").write_text(
        "id,cls,shape,role,x,y,yaw_rad,sx_m,sy_m,r_m,h_m,occludes,polygon_xy\n"
        "tall1,tall,box,layout,5,5,0,1,1,None,2.0,1,4.5 4.5;5.5 4.5;5.5 5.5;4.5 5.5\n"
        "low1,low,box,layout,8,5,0,1,1,None,0.3,0,7.5 4.5;8.5 4.5;8.5 5.5;7.5 5.5\n")
    return str(tmp_path), str(tmp_path / "clutter.csv")


def test_known_static_flag_keeps_only_occluding_clutter(tmp_path):
    d, csv_ = _write_map(tmp_path)
    a = gt.load_known_static(d, csv_, clutter_occludes="flag")
    b = gt.load_known_static(d, csv_, clutter_occludes="all")
    assert a.lookup([5.0], [5.0])[0] and b.lookup([5.0], [5.0])[0]       # tall: both
    assert not a.lookup([8.0], [5.0])[0] and b.lookup([8.0], [5.0])[0]   # low: only `all`
    assert a.lookup([0.05], [5.0])[0] and not a.lookup([3.0], [3.0])[0]       # the map wall is in both, free space is free
    assert a.n_polys == 1 and b.n_polys == 2
    assert gt.load_known_static("", csv_) is None


def test_ray_through_a_low_clutter_is_clear_but_blocked_by_a_tall_one(tmp_path):
    d, csv_ = _write_map(tmp_path)
    a = gt.load_known_static(d, csv_, clutter_occludes="flag")
    b = gt.load_known_static(d, csv_, clutter_occludes="all")
    along_low = (np.array([7.0, 5.0]), np.array([9.5, 5.0]))              # crosses the low box (7.5..8.5 x 4.5..5.5)
    assert not gt.ray_blocked(*along_low, a, []) and gt.ray_blocked(*along_low, b, [])
    along_tall = (np.array([4.0, 5.0]), np.array([6.5, 5.0]))             # crosses the tall box (4.5..5.5)
    assert gt.ray_blocked(*along_tall, a, []) and gt.ray_blocked(*along_tall, b, [])
    assert gt.ray_blocked(np.array([1.0, 5.0]), np.array([0.3, 5.0]), a, []) is False     # stops 0.05 m short of the end; wall is x < 0.2
    assert gt.ray_blocked(np.array([1.0, 5.0]), np.array([-0.5, 5.0]), a, [])             # through the wall
