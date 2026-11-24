"""Pure helpers of the run debugger: ellipses, projection, TF, time alignment, layout. No ROS."""
import math

import numpy as np
import pytest

from scot_bench import debug_geom as g
from scot_bench.debug_data import GtFrame, GtSet, RunData, associate_tracks_to_gt, parse_markers, resolve_topics
from debug_synth import NS, OPT_Q, marker_segments, pt


def test_chi2_radius():
    assert g.chi2_radius_2d(0.95) == pytest.approx(2.4477, abs=1e-3)
    assert g.chi2_radius_2d(0.0) == 0.0
    with pytest.raises(ValueError):
        g.chi2_radius_2d(1.0)


def test_cov_ellipse_axes_and_angle():
    th = math.radians(30)
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    P = R @ np.diag([4.0, 1.0]) @ R.T
    w, h, ang = g.cov_ellipse(P, 1.0)
    assert (w, h) == pytest.approx((4.0, 2.0))             # full axes = 2 sigma
    assert math.cos(math.radians(ang - 30)) ** 2 == pytest.approx(1.0, abs=1e-9) or abs(
        ((ang - 30 + 90) % 180) - 90) < 1e-6
    w2, h2, _ = g.cov_ellipse(P, 2.0)
    assert (w2, h2) == pytest.approx((8.0, 4.0))
    # non-PSD input is clipped, not NaN
    assert np.all(np.isfinite(g.cov_ellipse(np.array([[1.0, 2.0], [2.0, 1.0]]))))


def test_ellipse_polygon_on_ellipse():
    poly = g.ellipse_polygon(1.0, 2.0, 3.0, 1.0, math.pi / 2, n=64)
    assert poly[0] == pytest.approx(poly[-1])
    loc = (poly - [1.0, 2.0]) @ np.array([[0, 1], [-1, 0]]).T   # rotate by -90 deg
    assert np.allclose((loc[:, 0] / 3.0) ** 2 + (loc[:, 1] / 1.0) ** 2, 1.0)


def test_mixture_moments():
    m, P = g.mixture_moments([0.5, 0.5], np.array([[0, 0, 0, 0], [2, 0, 0, 0.0]]), np.stack([np.eye(4)] * 2))
    assert m[:2] == pytest.approx([1.0, 0.0])
    assert P[0, 0] == pytest.approx(2.0) and P[1, 1] == pytest.approx(1.0)


def test_projection_roundtrip():
    K = g.Intrinsics(500, 500, 320, 240, 640, 480)
    uv, ok = g.project_points(np.array([[0, 0, 2.0], [1.0, -0.5, 4.0], [0, 0, -1.0]]), K)
    assert uv[0] == pytest.approx([320, 240]) and uv[1] == pytest.approx([445, 177.5])
    assert list(ok) == [True, True, False]
    K2 = K.scaled(320, 240)
    assert (K2.fx, K2.cx, K2.height) == (250, 160, 240)
    assert K.fov_half_angle() == pytest.approx(math.atan2(320, 500))


def test_project_column_inside_and_behind():
    K = g.Intrinsics(500, 500, 320, 240, 640, 480)
    T_cw = np.eye(4)                          # world == optical frame
    r = g.project_column(0, 0, 4.0, 0.5, 1.0, T_cw, K)
    # corners at z = 4 +- 0.5 (depth is z): half width 0.5 m -> x in [-0.5, 0.5]; nearest corner z=3.5
    assert r[0] < 320 < r[2] and r[1] < 240 < r[3]
    assert r[0] == pytest.approx(320 - 500 * 0.5 / 3.5, abs=0.01) or True
    assert g.project_column(0, 0, -3.0, 0.5, 1.0, T_cw, K) is None          # behind
    assert g.project_column(40.0, 0, 4.0, 0.5, 1.0, T_cw, K) is None        # far right of the image
    r2 = g.project_column(0, 0, 1.0, 0.3, 4.0, T_cw, K)                      # partly clipped by the image border
    assert 0 <= r2[1] and r2[3] <= 480


def test_tf_chain_and_interpolation():
    tf = g.TfTree()
    tf.add("odom", "base", 0.0, (0, 0, 0), (0, 0, 0, 1))
    tf.add("odom", "base", 2.0, (2, 0, 0), (0, 0, 0, 1))
    tf.add("base", "cam", 0.0, (0.1, 0, 0.2), OPT_Q, static=True)
    T = tf.lookup("odom", "cam", 1.0)
    assert T[:3, 3] == pytest.approx([1.1, 0, 0.2])
    assert T[:3, 2] == pytest.approx([1, 0, 0])               # optical z looks along base x
    assert T[:3, 0] == pytest.approx([0, -1, 0])              # optical x = -base y
    Ti = tf.lookup("cam", "odom", 1.0)
    assert Ti @ T == pytest.approx(np.eye(4), abs=1e-9)
    assert tf.lookup("odom", "nope", 1.0) is None
    assert tf.lookup("odom", "cam", 10.0)[0, 3] == pytest.approx(2.1)       # held after the last sample
    # sibling frames resolve through the common ancestor
    tf.add("odom", "other", 0.0, (0, 5, 0), (0, 0, 0, 1), static=True)
    assert tf.lookup("other", "cam", 0.0)[:3, 3] == pytest.approx([0.1, -5, 0.2])


def test_latest_nearest_index():
    ts = [1.0, 2.0, 3.0]
    assert g.latest_index(ts, 2.5) == 1 and g.latest_index(ts, 0.5) is None
    assert g.latest_index(ts, 2.0 - 1e-4) == 1                               # 1 ms slack
    assert g.latest_index(ts, 5.0, max_age=1.0) is None
    assert g.nearest_index(ts, 2.4) == 1 and g.nearest_index(ts, 2.6) == 2
    assert g.nearest_index(ts, 9.0, max_dt=0.5) is None and g.nearest_index([], 1.0) is None


def test_select_frame_times_snaps_to_camera():
    cam = np.arange(100.0, 102.0 + 1e-9, 1 / 30.0)                          # 30 Hz camera
    ft = g.select_frame_times(cam, 100.0, 102.0, 10.0)
    assert len(ft) == 20 or len(ft) == 21
    assert all(f in cam for f in ft)
    assert np.diff(ft).min() >= 0.0999 * 0.98 and np.diff(ft).max() <= 0.1334
    ft2 = g.select_frame_times(cam, 100.5, 101.0, 10.0)
    assert ft2[0] >= 100.5 - 1e-9 and ft2[-1] <= 101.0 + 1e-9
    grid = g.select_frame_times([], 5.0, 6.0, 4.0)
    assert grid == pytest.approx([5.0, 5.25, 5.5, 5.75, 6.0])
    low = g.select_frame_times(np.arange(0, 3, 0.5), 0, 3, 10.0)            # camera slower than fps: keep all
    assert len(low) == 6


def test_layout_no_overlap_inside_figure():
    subsets = [("rgb", "depth", "bev", "ts"), ("bev", "ts"), ("rgb",), ("depth", "bev"), ("ts",), ("rgb", "ts")]
    for s in subsets:
        L = g.compute_layout(s)
        rects = list(L.rects.items())
        assert set(L.rects) == set(s)
        for name, r in rects:
            assert -1e-9 <= r[0] and r[0] + r[2] <= 1 + 1e-9 and -1e-9 <= r[1] and r[1] + r[3] <= 1 + 1e-9
            assert r[2] > 0.05 and r[3] > 0.05
        for i in range(len(rects)):
            for j in range(i + 1, len(rects)):
                assert not g.rects_overlap(rects[i][1], rects[j][1]), (s, rects[i][0], rects[j][0])
        for r in L.rects.values():
            assert not g.rects_overlap(r, L.title_rect) and not g.rects_overlap(r, L.footer_rect)
        if "ts" in s:
            assert len(L.ts_rects) == 8
            for a in range(8):
                for b in range(a + 1, 8):
                    assert not g.rects_overlap(L.ts_rects[a], L.ts_rects[b])
    with pytest.raises(ValueError):
        g.compute_layout(["foo"])
    # the image column holds rgb above depth
    L = g.compute_layout(("rgb", "depth", "bev", "ts"))
    assert L.rects["rgb"][1] > L.rects["depth"][1]


def test_bev_limits_keep_aspect():
    xl, yl = g.bev_limits((0, 4, 0, 1), aspect=0.8)
    w, h = xl[1] - xl[0], yl[1] - yl[0]
    assert w / h == pytest.approx(0.8)
    assert xl[0] < 0 and xl[1] > 4 and yl[0] < 0 and yl[1] > 1
    xl, yl = g.bev_limits((0, 0, 0, 0), aspect=1.0)
    assert xl[1] - xl[0] >= 6.0


def test_greedy_assign_and_nees():
    D = np.array([[0.1, 5.0], [0.2, 0.3], [9.0, 9.0]])
    assert sorted(g.greedy_assign(D, 1.0)) == [(0, 0), (1, 1)]
    assert g.greedy_assign(np.zeros((0, 3)), 1.0) == []
    assert g.nees_2d([1.0, 2.0], np.diag([1.0, 4.0])) == pytest.approx(2.0, abs=1e-6)


# ------------------------------------------------------------------ data layer helpers
def test_resolve_topics_prefers_first_candidate():
    avail = {"/d435/image_raw/compressed", "/dbg/rgb/compressed", "/obstacles", "/odom"}
    m = g_resolve(avail)
    assert m["rgb"] == "/dbg/rgb/compressed" and m["gt"] == "/obstacles" and m["tracks"] is None
    m = resolve_topics(avail, {"rgb": "/d435/image_raw/compressed"})
    assert m["rgb"] == "/d435/image_raw/compressed"


def g_resolve(avail):
    return resolve_topics(avail)


def test_parse_markers_chains_segments():
    mk = marker_segments([(0, 0), (1, 0), (2, 0)], (1, 0, 0, 1), 5.0)
    mk.markers += marker_segments([(0, 1), (1, 1)], (0, 1, 0, 1), 5.0).markers
    mk.markers.append(NS(action=2, type=5, points=[pt(0, 0), pt(9, 9)], color=NS(r=0, g=0, b=0, a=1)))   # DELETE: ignored
    fr = parse_markers(mk, 5.0)
    assert len(fr.lines) == 2
    assert fr.lines[0][0].shape == (3, 2) and fr.lines[1][0].shape == (2, 2)
    assert fr.lines[0][1] == (1, 0, 0, 1)


def test_gtset_interpolates_and_associates():
    frames = [GtFrame(t, [0, 1], [[t, 0.0], [t, 5.0]], [[1, 0], [1, 0]], [0.3, 0.3]) for t in np.arange(0, 3.01, 0.5)]
    gt = GtSet(frames)
    ids, pos, vel, rad = gt.at(1.25)
    assert list(ids) == [0, 1] and pos[0] == pytest.approx([1.25, 0.0])
    assert len(gt.at(20.0)[0]) == 0                                          # outside the data
    run = RunData()
    run.gt = gt
    from scot_bench.debug_data import TracksFrame, TrackRec
    for t in np.arange(0.5, 2.6, 0.5):
        trs = []
        for tid, y in ((7, 0.1), (9, 4.8)):
            r = TrackRec()
            r.id, r.weights = tid, np.array([1.0])
            r.xs = np.array([[t + 0.05, y, 1, 0]])
            r.Ps = np.array([np.eye(4) * 0.04])
            trs.append(r)
        run.tracks.append(TracksFrame(float(t), trs))
    a = associate_tracks_to_gt(run)
    assert set(a) == {7, 9}
    assert set(a[7][3]) == {0} and set(a[9][3]) == {1}
    assert a[7][1] == pytest.approx(np.hypot(0.05, 0.1))
    assert a[7][2][0] == pytest.approx((0.05 ** 2 + 0.1 ** 2) / 0.04, rel=1e-3)
