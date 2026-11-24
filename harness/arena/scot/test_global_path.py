"""ROS-free tests of the resampling / hold-last-path logic of arena_global_path.py (python3 -m pytest -q test_global_path.py)."""
import importlib.util
import math
import os

spec = importlib.util.spec_from_file_location("gp", os.path.join(os.path.dirname(os.path.abspath(__file__)), "arena_global_path.py"))
gp = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gp)


def dense_line(a, b, step=0.05):
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    n = int(L / step)
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)]


def test_straight_equals_old_trigger_points():
    pts, L, n_real = gp.straight_path(0, 0, 4, 3, 0.5, 1.0)       # L = 5
    assert abs(L - 5.0) < 1e-12 and len(pts) == 13               # ceil(6/0.5)+1
    assert pts[0] == (0.0, 0.0) and abs(pts[-1][0] - 4.8) < 1e-9 and abs(pts[-1][1] - 3.6) < 1e-9
    assert n_real == 11                                           # s = 0 .. 5.0 at 0.5 spacing


def test_resample_line_matches_straight_path():
    pts, L, n_real = gp.resample(dense_line((0, 0), (4, 3)), 0.5, 1.0)
    ref, Lr, nr = gp.straight_path(0, 0, 4, 3, 0.5, 1.0)
    assert abs(L - Lr) < 1e-9 and n_real == nr and len(pts) == len(ref)
    assert max(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(pts, ref)) < 1e-9


def test_resample_spacing_and_extension_on_L_shape():
    dense = dense_line((0, 0), (3, 0)) + dense_line((3, 0), (3, 2))[1:]
    pts, L, n_real = gp.resample(dense, 0.5, 1.0)
    assert abs(L - 5.0) < 1e-6
    steps = [math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1)]
    assert max(steps) <= 0.5 + 1e-9 and min(steps) >= 0.125 - 1e-9     # strictly increasing arc length for the T-MPC spline
    assert abs(pts[-1][0] - 3.0) < 1e-6 and abs(pts[-1][1] - 3.0) < 1e-6   # +1 m along the last leg (tangent of the last 0.5 m)
    assert n_real == 11


def test_resample_drops_tiny_last_gap_and_rejects_degenerate():
    pts, L, n_real = gp.resample(dense_line((0, 0), (2.02, 0)), 0.5, 1.0)   # total 3.02: last gap 0.02 -> dropped
    steps = [pts[i + 1][0] - pts[i][0] for i in range(len(pts) - 1)]
    assert min(steps) >= 0.125 - 1e-9
    assert gp.resample([(1, 1), (1, 1)], 0.5, 1.0) is None
    assert gp.resample([(1, 1)], 0.5, 1.0) is None


def mk(points):
    r = gp.resample(points, 0.5, 1.0)
    return r


def test_holder_first_and_straight_replaced_by_first_valid():
    h = gp.Holder(0.2, 1.0, 0.1)
    h.set_straight(gp.straight_path(0, 0, 6, 0, 0.5, 1.0), (6, 0))
    assert h.is_straight and h.n_published == 1 and h.n_valid_published == 0
    pub, why = h.update(mk(dense_line((0, 0), (6, 0))), (0, 0), (6, 0))
    assert pub and why == "first_valid" and not h.is_straight and h.n_replans == 0 and h.n_published == 2
    h2 = gp.Holder()
    pub, why = h2.update(mk(dense_line((0, 0), (6, 0))), (0, 0), (6, 0))
    assert pub and why == "first" and h2.n_replans == 0


def test_holder_ignores_small_changes_and_progress():
    h = gp.Holder(0.2, 1.0, 0.1)
    h.update(mk(dense_line((0, 0), (6, 0))), (0, 0), (6, 0))
    # robot moved 2 m; the new plan starts at the robot, 0.1 m wobble in the middle: same route -> hold
    wob = [(x, 0.1 * math.sin(x)) if 2.0 < x < 5.0 else (x, 0.0) for x, _ in dense_line((2, 0), (6, 0))]
    pub, why = h.update(mk(wob), (2, 0), (6, 0))
    assert not pub and why == "hold" and h.n_replans == 0 and h.n_published == 1


def test_holder_publishes_on_material_deviation_either_way():
    h = gp.Holder(0.2, 1.0, 0.1)
    h.update(mk(dense_line((0, 0), (6, 0))), (0, 0), (6, 0))
    detour = dense_line((0, 0), (3, 0.8)) + dense_line((3, 0.8), (6, 0))[1:]      # an obstacle appeared on the line
    pub, why = h.update(mk(detour), (0, 0), (6, 0))
    assert pub and why == "deviation" and h.n_replans == 1
    # the obstacle disappeared: the straight plan deviates from the held detour by 0.8 m -> publish again
    pub, why = h.update(mk(dense_line((0, 0), (6, 0))), (0.5, 0.1), (6, 0))
    assert pub and why == "deviation" and h.n_replans == 2
    # held-path points BEYOND the robot count; points behind the robot do not: robot at x=4 on the straight, a stale detour behind it is irrelevant
    h3 = gp.Holder(0.2, 1.0, 0.1)
    h3.update(mk(detour), (0, 0), (6, 0))
    pub, why = h3.update(mk(dense_line((4, 0.5), (6, 0))), (4, 0.5), (6, 0))
    assert not pub, why


def test_holder_goal_change_and_off_path():
    h = gp.Holder(0.2, 1.0, 0.1)
    h.update(mk(dense_line((0, 0), (6, 0))), (0, 0), (6, 0))
    pub, why = h.update(mk(dense_line((0, 0), (6, 0.3))), (0, 0), (6, 0.3))
    assert pub and why == "goal"
    h = gp.Holder(0.2, 1.0, 0.1)
    h.update(mk(dense_line((0, 0), (6, 0))), (0, 0), (6, 0))
    pub, why = h.update(mk(dense_line((3, 1.5), (6, 0))), (3, 1.5), (6, 0))
    assert pub and why == "off_path"


def test_deviation_helpers():
    assert abs(gp.dist_to_polyline((1, 1), [(0, 0), (2, 0)]) - 1.0) < 1e-12
    assert abs(gp.dist_to_polyline((3, 0), [(0, 0), (2, 0)]) - 1.0) < 1e-12
    assert gp.nearest_index([(0, 0), (1, 0), (2, 0)], (1.2, 0.1)) == 1


# ------------------------------------------------------------------ bend / side flips / attribution / clear-wait (2026-11-22)
import numpy as np


def test_lateral_extreme_signs_and_along():
    a, b = (0.0, 0.0), (10.0, 0.0)
    lat, along = gp.lateral_extreme([(0, 0), (4, 0.5), (5, 1.2), (6, 0.4), (10, 0)], a, b)
    assert abs(lat - 1.2) < 1e-9 and abs(along - 5.0) < 1e-9          # left of +x is +y
    lat, _ = gp.lateral_extreme([(2, -0.9), (5, 0.3)], a, b)
    assert abs(lat + 0.9) < 1e-9
    lat, _ = gp.lateral_extreme([(0, 0), (5, 0), (10, 0)], a, b)
    assert lat == 0.0
    # a rotated line: the same geometry
    lat, along = gp.lateral_extreme([(0, 5.0)], (0, 0), (0, 10))      # +y direction: left is -x
    assert abs(lat) < 1e-9 and abs(along - 5.0) < 1e-9
    lat, _ = gp.lateral_extreme([(-1.0, 5.0)], (0, 0), (0, 10))
    assert abs(lat - 1.0) < 1e-9
    q = gp.line_point(a, b, 3.5)
    assert q == (3.5, 0.0)


def test_side_tracker_flips():
    t = gp.SideTracker(0.3)
    assert t.update(0.1) == (0, False)                                  # below the threshold: no side
    assert t.update(0.8) == (1, False)                                  # first side, not a flip
    assert t.update(0.7) == (1, False)
    assert t.update(-0.5) == (-1, True) and t.flips == 1                # opposite side
    assert t.update(0.0) == (0, False)                                  # straight in between does not reset the last side
    assert t.update(-0.6) == (-1, False) and t.flips == 1
    assert t.update(0.4) == (1, True) and t.flips == 2


def _grid(shape, res, origin, cells=()):
    d = np.zeros(shape, dtype=np.int16)
    for (x, y, v) in cells:
        d[int((y - origin[1]) / res), int((x - origin[0]) / res)] = v
    return {"data": d, "res": res, "origin": origin}


def _fill(d, x0, x1, y0, y1, res, origin, v):
    d["data"][round((y0 - origin[1]) / res):round((y1 - origin[1]) / res), round((x0 - origin[0]) / res):round((x1 - origin[0]) / res)] = v


def test_attribute_bend_causes():
    res, org = 0.05, (0.0, 0.0)
    q = (5.0, 5.0)
    # nothing lethal near q
    cost, mp = _grid((200, 200), res, org), _grid((200, 200), res, org)
    assert gp.attribute_bend(q, cost, mp, [], 1.0, 0.5) == ("none", 0, 0)
    # a wall that is in the prior map: lethal cells in the costmap AND occupied in the map
    _fill(cost, 5.3, 5.4, 4.5, 5.5, res, org, 100)
    _fill(mp, 5.3, 5.4, 4.5, 5.5, res, org, 100)
    cause, nl, npc = gp.attribute_bend(q, cost, mp, [(5.35, 5.0)], 1.0, 0.5)
    assert cause == "static" and nl > 0 and npc == 0                    # a ped standing at the wall does not turn a prior-map cell into a "ped" cause
    # a perceived object (lethal only in the costmap) 0.4 m from a GT ped -> ped
    cost2, mp2 = _grid((200, 200), res, org), _grid((200, 200), res, org)
    _fill(cost2, 5.0, 5.2, 5.0, 5.2, res, org, 100)
    assert gp.attribute_bend(q, cost2, mp2, [(5.4, 5.1)], 1.0, 0.5)[0] == "ped"
    # same object, the ped is 2 m away -> other
    assert gp.attribute_bend(q, cost2, mp2, [(7.5, 5.1)], 1.0, 0.5)[0] == "other"
    # same object, no pedestrians at all -> other
    assert gp.attribute_bend(q, cost2, mp2, [], 1.0, 0.5)[0] == "other"
    # prior wall cell shifted by one cell in the cloud (marked next to the map wall): still static (2-cell tolerance); 3 cells away: perceived
    cost3, mp3 = _grid((200, 200), res, org), _grid((200, 200), res, org)
    _fill(mp3, 5.5, 5.55, 4.5, 5.5, res, org, 100)
    _fill(cost3, 5.55, 5.6, 4.5, 5.5, res, org, 100)
    assert gp.attribute_bend(q, cost3, mp3, [], 1.0, 0.5)[0] == "static"
    cost4 = _grid((200, 200), res, org)
    _fill(cost4, 5.7, 5.75, 4.5, 5.5, res, org, 100)
    assert gp.attribute_bend(q, cost4, mp3, [], 1.0, 0.5)[0] == "other"
    # lethal cells farther than the radius are ignored
    cost5 = _grid((200, 200), res, org)
    _fill(cost5, 8.0, 8.2, 8.0, 8.2, res, org, 100)
    assert gp.attribute_bend(q, cost5, mp2, [], 1.0, 0.5)[0] == "none"
    # inflation values (99, 50) are not obstacles
    cost6 = _grid((200, 200), res, org)
    _fill(cost6, 5.0, 5.3, 5.0, 5.3, res, org, 99)
    assert gp.attribute_bend(q, cost6, mp2, [], 1.0, 0.5)[0] == "none"


def test_wait_fresh_needs_new_cloud_and_settle():
    st = {"t": 0.0, "n": 5, "w": 0.0}
    sim = lambda: st["t"]          # noqa: E731
    wall = lambda: st["w"]         # noqa: E731

    def sleep(dt):                  # time passes; a new cloud arrives at sim t >= 0.2
        st["t"] += dt
        st["w"] += dt
        if st["t"] >= 0.2:
            st["n"] = 6

    ok, waited = gp.wait_fresh(lambda: st["n"], 5, sim, 0.0, 0.35, 2.0, sleep, wall)
    assert ok and 0.34 <= st["t"] <= 0.40                               # waited for the settle time, not only for the cloud
    # no cloud ever: times out
    st.update(t=0.0, n=5, w=0.0)
    ok, waited = gp.wait_fresh(lambda: st["n"], 5, sim, 0.0, 0.35, 1.0, lambda dt: st.update(t=st["t"] + dt, w=st["w"] + dt), wall)
    assert not ok and waited >= 1.0
