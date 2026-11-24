"""Static layer (scot_bench.static_layout), start clocks (harness arena_scene_node.StartClocks), and the scene-matrix functions of arena_metrics.
ROS-free: arena_scene_node and arena_metrics import rospy / rosbag lazily."""
import glob
import importlib
import math
import os
import sys

import numpy as np
import pytest
import yaml

from scot_bench import static_layout as sl
from scot_bench import survivability as sv

HARNESS = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "harness", "arena", "scot"))
if HARNESS not in sys.path:
    sys.path.insert(0, HARNESS)
node = importlib.import_module("arena_scene_node")
am = importlib.import_module("arena_metrics")


# ----------------------------------------------------------------------------------------------- schema / polygons
def old_rect(cx, cy, sx, sy, yaw):      # the list-form parser that metrics / survivability / node used before 2026-11-21
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)]
    return np.array([[cx + c * x - s * y, cy + s * x + c * y] for x, y in pts])


@pytest.mark.parametrize("path", sorted(glob.glob(os.path.join(HARNESS, "scenes", "lowobs_probe", "*.yaml"))))
def test_list_form_regression_identical_polygons(path):
    arena = yaml.safe_load(open(path))["arena"]
    assert arena.get("clutter")
    off = np.array(arena.get("offset", [0.0, 0.0]), float)
    new = sl.clutter_polygons(arena, off)
    old = [("clutter_%d" % i, old_rect(c[0] + off[0], c[1] + off[1], c[2], c[3], c[5])) for i, c in enumerate(arena["clutter"])]
    assert [n for n, _ in new] == [n for n, _ in old]
    for (_, a), (_, b) in zip(new, old):
        assert np.array_equal(a, b)                       # bit-identical, not just close
    assert [sl.spawn_name(e) for e in sl.clutter_entries(arena)] == [n for n, _ in old]


def test_library_scenes_without_clutter_unchanged():
    for p in glob.glob(os.path.join(HARNESS, "scenes", "library_g1", "*.yaml"))[:5] + glob.glob(os.path.join(HARNESS, "scenes", "i10_test", "*.yaml")):
        assert sl.clutter_polygons(yaml.safe_load(open(p)).get("arena", {})) == []


def test_dict_form_cylinder_classes_occludes():
    arena = {"clutter": [[1.0, 2.0, 0.5, 0.4, 0.4, 0.3],
                         {"id": "a", "shape": "box", "x": 3, "y": 4, "yaw": 0.5, "sx": 1.0, "sy": 0.8, "h": 1.0},
                         {"id": "b", "shape": "cyl", "x": 5, "y": 6, "r": 0.25, "h": 2.0},
                         {"id": "p", "shape": "cyl", "x": 7, "y": 8, "r": 0.06, "h": 2.0, "role": "near_route"},
                         {"id": "bin", "shape": "cyl", "x": 9, "y": 1, "r": 0.2, "h": 0.4, "occludes": True}]}
    es = sl.clutter_entries(arena)
    assert [e["cls"] for e in es] == ["low", "mid", "tall", "pole", "low"]
    assert [e["occludes"] for e in es] == [False, False, True, True, True]
    assert [sl.spawn_name(e) for e in es] == ["clutter_0", "clutter_a", "clutter_b", "clutter_p", "clutter_bin"]
    assert [i for i, _ in sl.occluder_entries(arena)] == ["b", "p", "bin"]
    cyl = es[2]
    poly = sl.entry_polygon(cyl, (1.0, -1.0))
    assert len(poly) == sl.CYL_SIDES
    # circumscribed: the polygon edge midpoints sit at distance r from the centre, so the polygon contains the cylinder
    mid = 0.5 * (poly + np.roll(poly, -1, axis=0))
    assert np.allclose(np.hypot(mid[:, 0] - 6.0, mid[:, 1] - 5.0), 0.25)
    assert sl.class_counts(es) == {"low": 2, "mid": 1, "tall": 1, "pole": 1}
    # yaml round trip keeps the schema
    again = sl.clutter_entries({"clutter": [sl.entry_to_yaml(e) for e in es[1:]]})
    for a, b in zip(es[1:], again):
        assert sl.entry_to_yaml(a) == sl.entry_to_yaml(b)


@pytest.mark.parametrize("bad", [{"shape": "box", "x": 0, "y": 0, "h": 1.0, "sx": 1.0}, {"shape": "cyl", "x": 0, "y": 0, "h": 1.0},
                                 {"shape": "tri", "x": 0, "y": 0, "h": 1.0}, {"shape": "box", "x": 0, "y": 0, "h": -1, "sx": 1, "sy": 1},
                                 {"shape": "box", "x": 0, "y": 0, "h": 1, "sx": 1, "sy": 1, "cls": "huge"},
                                 {"shape": "box", "x": 0, "y": 0, "h": 1, "sx": 1, "sy": 1, "role": "x"}, [1, 2, 3]])
def test_bad_entries_raise(bad):
    with pytest.raises(ValueError):
        sl.clutter_entries({"clutter": [bad]})


def test_duplicate_ids_raise():
    e = {"id": "a", "shape": "cyl", "x": 0, "y": 0, "r": 0.1, "h": 1.0}
    with pytest.raises(ValueError):
        sl.clutter_entries({"clutter": [e, dict(e)]})


def test_survivability_uses_the_same_polygons_for_list_and_dict_form():
    base = {"scenario_id": "s", "world": "map_empty", "seed": 1, "duration": 12.0, "robot": {"start": [0, 0, 0], "goal": [10, 0]},
            "pedestrians": [{"id": 1, "skin": "x", "radius": 0.25, "trajectory": {"type": "waypoints", "points": [[5, 6], [5, -6]], "speed": 1.0}}]}
    a = dict(base, arena={"clutter": [[5.0, 1.0, 0.8, 0.6, 0.4, 0.3]]})
    b = dict(base, arena={"clutter": [{"shape": "box", "x": 5.0, "y": 1.0, "sx": 0.8, "sy": 0.6, "h": 0.4, "yaw": 0.3}]})
    c = dict(base, arena={})
    ra, rb, rc = (sv.score_scenario(x, t_max=8.0) for x in (a, b, c))
    assert ra.S == rb.S and ra.n_cells == rb.n_cells
    assert rc.n_cells != ra.n_cells or rc.S != ra.S          # the clutter does enter the score


# ----------------------------------------------------------------------------------------------- layout sampler and statistics
def hall_clear(p):
    p = np.asarray(p, float)
    return np.minimum.reduce([p[:, 0], 20.0 - p[:, 0], p[:, 1], 20.0 - p[:, 1]])


class HallMap:
    def signed_clearance(self, p):
        return hall_clear(p)

    def bounds(self):
        return (0.0, 20.0, 0.0, 20.0)


ROUTE = [[10.0, 2.0], [10.0, 18.0]]


def run_layout(seed=3, **kw):
    rng = sl.layout_rng(7, "M2_I2_low_S1", seed)
    return sl.sample_layout(rng, ROUTE, kw.pop("counts", sl.S1_COUNTS), map_clear=hall_clear, **kw)


def test_layout_reproducible_counts_and_constraints():
    ents, log = run_layout(near_route={"low": 1, "pole": 1}, reach=[[3.0, 3.0]], half_width=4.0)
    ents2, _ = run_layout(near_route={"low": 1, "pole": 1}, reach=[[3.0, 3.0]], half_width=4.0)
    assert ents == ents2                                                   # same stream, same layout
    assert sl.class_counts(ents) == sl.S1_COUNTS
    assert sorted(e["role"] for e in ents).count("near_route") == 2
    route = np.array(ROUTE)
    polys = [sl.entry_polygon(e) for e in ents]
    for e, p in zip(ents, polys):
        d = sl.polyline_polygon_distance(route, p)
        assert (0.3 <= d <= 0.6) if e["role"] == "near_route" else d >= 0.9 - 1e-9
        assert hall_clear(sl._boundary_samples(p)).min() >= 0.02
    for i in range(len(polys)):
        for j in range(i + 1, len(polys)):
            assert sl.poly_distance(polys[i], polys[j]) >= 0.6 - 1e-9
    other, _ = run_layout(seed=4)
    assert other != ents                                                   # a different seed gives a different layout


def test_layout_keepout_and_ped_path():
    keep = np.array([[8.0, 4.0], [12.0, 4.0], [12.0, 14.0], [8.0, 14.0]])      # swallows the central strip
    path = np.array([[13.0, 2.0], [13.0, 18.0]])
    ents, _ = run_layout(keepouts=[keep], avoid_paths=[path], half_width=5.0)
    for e in ents:
        p = sl.entry_polygon(e)
        assert sl.poly_distance(p, keep) >= 0.05 - 1e-9
        assert sl.polyline_polygon_distance(path, p) >= 0.45 - 1e-9


def test_layout_connectivity_failure_is_loud_and_never_fewer():
    wall = np.array([[0.0, 9.9], [20.0, 9.9], [20.0, 10.1], [0.0, 10.1]])      # blocks the hall: start and goal are separated
    with pytest.raises(sl.LayoutError):
        run_layout(fixed_polys=[wall], counts={"low": 1}, max_layout_attempts=3)
    with pytest.raises(sl.LayoutError):                                          # impossible count: refuses instead of placing fewer
        run_layout(counts={"tall": 400}, tries_per_object=30, max_layout_attempts=2)


def test_s2_extension_doubles_counts_and_keeps_s1():
    s1, _ = run_layout(half_width=4.0)
    rng = sl.layout_rng(7, "M2_I2_low_S2", 3)
    extra, log = sl.sample_layout(rng, ROUTE, sl.class_counts(s1), map_clear=hall_clear, preplaced=s1, id_prefix="S2x", half_width=4.0,
                                  accept=lambda cand: len(cand) <= 100)
    allents = s1 + extra
    assert sl.class_counts(allents) == {c: 2 * n for c, n in sl.S1_COUNTS.items()}
    assert [e["id"] for e in allents[:len(s1)]] == [e["id"] for e in s1] and all(e["id"].startswith("S2x") for e in extra)
    polys = [sl.entry_polygon(e) for e in allents]
    assert min(sl.poly_distance(polys[i], polys[j]) for i in range(len(polys)) for j in range(i + 1, len(polys))) >= 0.6 - 1e-9
    # accept callback can veto every extra object
    with pytest.raises(sl.LayoutError):
        sl.sample_layout(sl.layout_rng(1, "x", 1), ROUTE, {"low": 1}, map_clear=hall_clear, accept=lambda c: False, max_layout_attempts=1,
                         tries_per_object=5)


def test_layout_stats():
    ents, _ = run_layout(half_width=4.0)
    arena = {"clutter": [sl.entry_to_yaml(e) for e in ents]}
    st = sl.layout_stats(arena, (0.0, 0.0), HallMap(), ROUTE, half_width=4.0)
    assert st["counts"] == sl.S1_COUNTS and st["n_objects"] == 13
    assert st["min_gap_objects_m"] >= 0.6 - 1e-9 and st["min_gap_wall_m"] >= 0.0
    assert 0.0 < st["coverage_region"] < 0.2 and 0.0 < st["coverage_map"] < st["coverage_region"] + 1e-9
    assert st["route_min_clearance_m"] >= 0.9 - 0.25 - 1e-9 or st["counts_by_role"]["near_route"] > 0
    assert st["region_free_area_m2"] == pytest.approx(8.0 * 16.0, rel=0.03)
    # exact coverage of one 1 x 1 box inside a 20 x 20 hall
    one = sl.layout_stats({"clutter": [[10.0, 10.0, 1.0, 1.0, 1.0, 0.0]]}, (0, 0), HallMap())
    assert one["coverage_map"] == pytest.approx(1.0 / 400.0, rel=0.02)


# ----------------------------------------------------------------------------------------------- start clocks (no ROS)
V_REF, T_LAG, START, GOAL = 1.2, 0.75, (0.0, 0.0), (12.0, 0.0)
GROUPS = {"g1": {"s_trigger_m": 4.0, "tau_trigger_s": T_LAG + 4.0 / V_REF, "agents": [1, 2]},
          "g2": {"s_trigger_m": 8.0, "tau_trigger_s": T_LAG + 8.0 / V_REF, "agents": [3]}}


def odom_profile(delay=0.0, stop_at=None, rate=50.0, T=20.0):
    """nominal robot s(t) = V_REF (t - T_LAG - delay) from t_go = 100 s, stops at s = stop_at if given; returns the samples (t, (x, y))."""
    t = 100.0 + np.arange(0.0, T, 1.0 / rate)
    s = np.maximum(0.0, V_REF * (t - 100.0 - T_LAG - delay))
    if stop_at is not None:
        s = np.minimum(s, stop_at)
    return t, np.stack([s, np.zeros_like(s)], 1)


def run_clock(mode, odom, t_go=100.0):
    ck = node.StartClocks(mode, START, GOAL, GROUPS)
    ck.set_go(t_go)
    taus = []
    for t, xy in zip(*odom):
        ck.on_odom(float(t), xy)
        taus.append((float(t), ck.tau(float(t), "g1"), ck.tau(float(t), "g2")))
    return ck, np.array(taus)


def test_clock_nominal_odometry_identical_tau_in_both_modes():
    od = odom_profile()
    ck_p, tau_p = run_clock("progress", od)
    ck_t, tau_t = run_clock("time", od)
    assert set(ck_p.fired) == {"g1", "g2"} and ck_t.fired == {}
    for g in GROUPS:
        assert ck_p.fired[g]["T_f"] - 100.0 == pytest.approx(GROUPS[g]["tau_trigger_s"], abs=1e-9)     # interpolated crossing: exact for a linear ramp
    # from the moment g1 fires, progress tau == time tau (every agent of the group sees the same trajectory in both modes)
    after = tau_p[:, 0] >= ck_p.fired["g1"]["T_f"]
    assert after.sum() > 100
    assert np.allclose(tau_p[after, 1], tau_t[after, 1], atol=1e-9)
    after2 = tau_p[:, 0] >= ck_p.fired["g2"]["T_f"]
    assert np.allclose(tau_p[after2, 2], tau_t[after2, 2], atol=1e-9)
    # before the trigger the agent is held (script time very negative: trajectory first sample, velocity zero)
    assert (tau_p[~after, 1] == node.HELD).all()


def test_clock_late_robot_shifts_tau():
    delay = 1.5
    od = odom_profile(delay=delay)
    ck, tau = run_clock("progress", od)
    for g in GROUPS:
        assert ck.fired[g]["T_f"] - 100.0 - GROUPS[g]["tau_trigger_s"] == pytest.approx(delay, abs=1e-9)     # robot lateness at the trigger
    m = tau[:, 0] >= ck.fired["g1"]["T_f"]
    time_tau = tau[:, 0] - 100.0
    assert np.allclose(time_tau[m] - tau[m, 1], delay, atol=1e-9)                 # progress clock lags the GO clock by exactly the robot's lateness
    lags = am.trigger_lags(GROUPS, ck.fired, 100.0)
    assert lags["g1"]["trigger_lag_s"] == pytest.approx(delay, abs=1e-9) and lags["g2"]["fired"]


def test_clock_never_reached_trigger_stays_held_no_timeout():
    od = odom_profile(stop_at=6.0)                                                 # reaches g1 (4 m) but never g2 (8 m)
    ck, tau = run_clock("progress", od)
    assert "g1" in ck.fired and "g2" not in ck.fired
    assert (tau[:, 2] == node.HELD).all()
    assert ck.tau(100.0 + 3600.0, "g2") == node.HELD and ck.tau(1e9, "g2") == node.HELD        # no time-out fallback, however late
    stuck = node.StartClocks("progress", START, GOAL, GROUPS)
    stuck.set_go(100.0)
    for k in range(500):
        stuck.on_odom(100.0 + 0.02 * k, (0.0, 0.0))
    assert stuck.fired == {} and stuck.tau(1e6, "g1") == node.HELD
    ck.on_odom(130.0, (6.0, 0.0))
    assert "g2" not in ck.fired


def test_clock_progress_is_monotone_and_ignores_pre_go_and_lateral_motion():
    ck = node.StartClocks("progress", START, GOAL, GROUPS)
    assert ck.on_odom(50.0, (5.0, 0.0)) == []                                      # GO not yet: no firing
    ck.set_go(100.0)
    assert ck.on_odom(99.0, (5.0, 0.0)) == []                                      # sample before GO
    ck.on_odom(101.0, (3.0, 5.0))                                                  # lateral deviation does not count as progress
    assert ck.s == pytest.approx(3.0)
    ck.on_odom(102.0, (2.0, 0.0))                                                  # backing up does not reduce progress
    assert ck.s == pytest.approx(3.0) and ck.fired == {}
    assert ck.on_odom(103.0, (4.5, 0.0)) == ["g1"]
    assert 102.0 < ck.fired["g1"]["T_f"] < 103.0
    assert node.route_progress((30.0, 1.0), START, GOAL) == pytest.approx(12.0)    # clipped to the segment
    with pytest.raises(ValueError):
        node.StartClocks("progress", START, GOAL, {"g": {"s_trigger_m": 0.0, "tau_trigger_s": 1.0, "agents": [1]}})
    with pytest.raises(ValueError):
        node.StartClocks("sometimes", START, GOAL, GROUPS)


def test_time_mode_is_the_old_clock():
    ck = node.StartClocks("time", START, GOAL, GROUPS)
    assert ck.tau(5.0, "g1") == node.HELD                                          # no GO yet
    ck.set_go(100.0)
    assert ck.tau(103.25, "g1") == pytest.approx(3.25) and node.time_clock(103.25, 100.0) == pytest.approx(3.25)
    assert ck.on_odom(110.0, (5.0, 0.0)) == [] and ck.fired == {}


def test_agent_groups_and_progress_requirements():
    raw = {"pedestrians": [{"id": 1, "start": {"sync_group": "g1", "s_trigger_m": 4.0, "tau_trigger_s": 4.0}},
                           {"id": 2, "start": {"sync_group": "g1", "s_trigger_m": 4.0, "tau_trigger_s": 4.0}},
                           {"id": 3}]}
    of, groups = node.agent_groups(raw, None)
    assert of == {1: "g1", 2: "g1"} and groups["g1"]["agents"] == [1, 2]

    class Tr:
        def __init__(self, onset):
            self.onset = onset
    assert node.check_progress_scene([1, 2, 3], of, groups, {1: Tr(5.0), 2: Tr(3.0), 3: Tr(9.0)}) == [
        "agent 2: onset 3.000 s < tau_trigger_s 4.000 s (it would already move when its group is released)", "agent 3 has no start block"]
    assert node.check_progress_scene([1, 2], of, groups, {1: Tr(5.0), 2: Tr(4.0)}) == []
    raw["pedestrians"][1]["start"]["tau_trigger_s"] = 5.0
    with pytest.raises(ValueError):
        node.agent_groups(raw, None)
    with pytest.raises(ValueError):
        node.agent_groups({"pedestrians": [{"id": 1, "start": {"sync_group": "g"}}]}, None)


def test_clutter_sdf_box_and_cylinder():
    es = sl.clutter_entries({"clutter": [{"id": "c", "shape": "cyl", "x": 1, "y": 2, "r": 0.06, "h": 2.0, "color": [1, 0, 0, 1]},
                                         [0, 0, 1, 2, 0.5, 0.0]]})
    nm, xml, z = node.clutter_sdf(es[0])
    assert nm == "clutter_c" and z == 1.0 and "<cylinder><radius>0.060000</radius><length>2.000000</length>" in xml and "<collision" in xml
    nm, xml, z = node.clutter_sdf(es[1])
    assert nm == "clutter_1" and z == 0.25 and "<box><size>1.000000 2.000000 0.500000</size>" in xml
    import xml.dom.minidom as md
    md.parseString(node.clutter_sdf(es[0])[1])


# ----------------------------------------------------------------------------------------------- metrics: static per class, events, encounter
def test_static_class_metrics_synthetic_dict_clutter():
    arena = {"clutter": [{"id": "l1", "shape": "box", "x": 5.0, "y": 0.0, "sx": 0.4, "sy": 0.4, "h": 0.4},
                         {"id": "p1", "shape": "cyl", "x": 8.0, "y": 0.7, "r": 0.05, "h": 2.0},
                         {"id": "t1", "shape": "box", "x": 8.0, "y": 5.0, "sx": 1.0, "sy": 1.0, "h": 2.0}]}
    ents = sl.clutter_entries(arena)
    ot = np.linspace(0, 20, 401)
    oxy = np.stack([np.linspace(0, 12, 401), np.zeros(401)], 1)          # straight through the low box centre line (x = 5), 0.7 m from the pole
    out = am.static_class_metrics(ot, oxy, ents, np.zeros(2), 0.25)
    assert out["static_count_by_class"] == {"low": 1, "mid": 0, "tall": 1, "pole": 1}
    assert out["min_clearance_static_by_class_m"]["low"] < 0.0 and out["collision_events_static_by_class"]["low"] == 1      # drives into the box
    assert out["min_clearance_static_by_class_m"]["pole"] == pytest.approx(0.7 - 0.05 / math.cos(math.pi / 16) * 1.0 - 0.25, abs=2e-3)
    assert out["collision_events_static_by_class"]["pole"] == 0 and out["collision_events_static_by_class"]["tall"] == 0
    assert "mid" not in out["min_clearance_static_by_class_m"]


def test_view_count_and_peak_sustained():
    from scot_bench.labeler import FovParams
    t = np.arange(0.0, 10.01, 0.05)
    gt = {1: (t, np.stack([np.full_like(t, 5.0), np.zeros_like(t)], 1)),                # in front of the camera, 5 m
          2: (t, np.stack([np.full_like(t, 5.0), np.full_like(t, 3.0)], 1)),            # bearing 31 deg: in view
          3: (t, np.stack([np.full_like(t, -5.0), np.zeros_like(t)], 1)),               # behind
          4: (t, np.stack([np.full_like(t, 9.0), np.zeros_like(t)], 1))}                # beyond 7 m
    cam_t, cam_xy, cam_yaw = np.array([0.0, 10.0]), np.zeros((2, 2)), np.zeros(2)
    fov = FovParams(87.0, 0.3, 7.0)
    tt, n = am.view_count_series(gt, [1, 2, 3, 4], cam_t, cam_xy, cam_yaw, [], 0.0, 10.0, fov)
    assert (n == 2).all()
    wall = [("w", np.array([[3.0, -0.5], [3.2, -0.5], [3.2, 0.5], [3.0, 0.5]]))]        # hides agent 1 only; agent-agent occlusion is ignored
    tt, n = am.view_count_series(gt, [1, 2, 3, 4], cam_t, cam_xy, cam_yaw, wall, 0.0, 10.0, fov)
    assert (n == 1).all()
    seq = np.array([1, 1, 3, 3, 3, 3, 1, 1])
    assert am.peak_sustained(seq, dt=0.5, window_s=1.0) == 3 and am.peak_sustained(seq, dt=0.5, window_s=2.5) == 1
    assert am.peak_sustained(np.array([]), dt=0.05) == 0


def test_event_time_conversion_both_modes():
    of, groups = {1: "g"}, {"g": {"s_trigger_m": 4.0, "tau_trigger_s": 5.0, "agents": [1]}}
    evs = [{"t": 8.0, "kind": "crossing", "ids": [1], "params": {}}, {"t": 2.0, "kind": "x", "ids": [99], "params": {}}]
    t = am.convert_events(evs, of, groups, {"g": {"T_f": 107.0}}, "progress", 100.0)
    assert t[0]["t_sim"] == pytest.approx(107.0 + 3.0) and t[0]["sync_group"] == "g" and t[1]["t_sim"] is None
    t = am.convert_events(evs, of, groups, {}, "progress", 100.0)
    assert t[0]["t_sim"] is None                                                       # the group never started: the event never happened
    t = am.convert_events(evs, of, groups, {}, "time", 100.0)
    assert t[0]["t_sim"] == pytest.approx(108.0) and t[1]["t_sim"] == pytest.approx(102.0)
    posthoc = am.posthoc_triggers(*odom_profile(delay=0.5), 100.0, START, GOAL, GROUPS)
    assert posthoc["g1"]["T_f"] - 100.0 - GROUPS["g1"]["tau_trigger_s"] == pytest.approx(0.5, abs=1e-9)


def test_pattern_vbv():
    dt = 0.05
    t = np.arange(0, 6, dt)
    s = np.zeros(len(t), int)
    s[(t >= 1.0) & (t < 2.0)] = 1
    s[(t >= 2.0) & (t < 3.5)] = 2
    s[(t >= 3.5) & (t < 4.0)] = 1
    p = am.pattern_vbv(s, t, dt, 0.3)
    assert p["found"] and p["blocked_s"] == pytest.approx(1.5, abs=1e-9)
    s2 = s.copy()
    s2[(t >= 3.5) & (t < 3.6)] = 1
    s2[(t >= 3.6)] = 0
    assert not am.pattern_vbv(s2, t, dt, 0.3)["found"]                                  # visible again for only 0.1 s
    s3 = s.copy()
    s3[(t >= 3.5)] = 0                                                                   # never visible again
    assert not am.pattern_vbv(s3, t, dt, 0.3)["found"]


def straight(ts, a, b, t0, t1):
    f = np.clip((ts - t0) / (t1 - t0), 0, 1)[:, None]
    return np.array(a, float) * (1 - f) + np.array(b, float) * f


def test_encounter_flags_head_on_and_trigger():
    t = np.arange(100.0, 120.0, 0.02)
    ot, oxy = t, straight(t, (0, 0), (12, 0), 100.0, 110.0)
    gt = {1: (t, straight(t, (12, 0.3), (0, 0.3), 100.0, 110.0)), 2: (t, np.tile([5.0, 4.0], (len(t), 1)))}
    cam = (t, oxy, np.zeros(len(t)))
    vis_all = lambda pid, tq, blk=False: np.zeros(len(tq), bool) if blk else np.ones(len(tq), bool)
    it = [{"name": "A", "type": "I1", "ids": [1], "designed_min_dist_m": 0.3}]
    ok, det = am.encounter_flags(it, "time", {}, {}, {}, [], 100.0, ot, oxy, gt, vis_all, cam, 0)
    assert ok is True and det["A"]["criteria"]["min_center_distance_m"]["value"] == pytest.approx(0.3, abs=0.05)
    vis_never = lambda pid, tq, blk=False: np.zeros(len(tq), bool)
    ok, det = am.encounter_flags(it, "time", {}, {}, {}, [], 100.0, ot, oxy, gt, vis_never, cam, 0)
    assert ok is False and det["A"]["criteria"]["in_view_before_pass_s"]["ok"] is False
    # a pedestrian that stays at the far end (never released): distance criterion fails even if it were visible
    gt_far = {1: (t, np.tile([12.0, 6.0], (len(t), 1)))}
    ok, det = am.encounter_flags(it, "time", {}, {}, {}, [], 100.0, ot, oxy, gt_far, vis_all, cam, 0)
    assert ok is False and det["A"]["criteria"]["min_center_distance_m"]["ok"] is False
    # progress mode: an unfired group decides the flag
    of, groups = {1: "g"}, {"g": {"s_trigger_m": 4.0, "tau_trigger_s": 4.0, "agents": [1]}}
    ok, det = am.encounter_flags(it, "progress", groups, of, {}, [], 100.0, ot, oxy, gt, vis_all, cam, 0)
    assert ok is False and det["A"]["criteria"]["trigger_fired"]["ok"] is False
    ok, det = am.encounter_flags(it, "progress", groups, of, {"g": {"T_f": 104.0}}, [], 100.0, ot, oxy, gt, vis_all, cam, 0)
    assert ok is True
    # missing designed distance: criterion skipped and reported, others decide
    ok, det = am.encounter_flags([{"type": "I1", "ids": [1]}], "time", {}, {}, {}, [], 100.0, ot, oxy, gt, vis_all, cam, 0)
    assert ok is True and det["I1"]["skipped"] == ["min_center_distance_m"]
    # no interactions in the scene: no flag
    assert am.encounter_flags([], "time", {}, {}, {}, [], 100.0, ot, oxy, gt, vis_all, cam, 0)[0] is None
    # I2, I3, I6, I9, I5
    gt2 = {1: (t, straight(t, (6, -3), (6, 3), 100.0, 110.0)), 2: (t, straight(t, (6, 3), (6, -3), 100.0, 110.0))}
    ok, det = am.encounter_flags([{"name": "X", "type": "I2", "ids": [1, 2]}, {"name": "G", "type": "I3", "ids": [1, 2]}], "time", {}, {}, {}, [], 100.0,
                                 ot, oxy, gt2, vis_all, cam, 0)
    assert ok is True and det["X"]["criteria"]["crossing_axial_depth_m"]["ok"]
    ok, det = am.encounter_flags([{"name": "S", "type": "I6", "ids": [1], "band_lo": 4}], "time", {}, {}, {}, [], 100.0, ot, oxy, gt2, vis_all, cam, 3)
    assert ok is False
    ok, det = am.encounter_flags([{"name": "S", "type": "I6", "ids": [1], "band_lo": 4}], "time", {}, {}, {}, [], 100.0, ot, oxy, gt2, vis_all, cam, 5)
    assert ok is True
    vis_late = lambda pid, tq, blk=False: np.zeros(len(tq), bool) if blk else (tq > 106.0)
    ok, det = am.encounter_flags([{"name": "J", "type": "I9", "ids": [1], "junction_xy": [6.0, 0.0]}], "time", {}, {}, {}, [], 100.0, ot, oxy, gt2, vis_late, cam, 0)
    assert ok is True and det["J"]["extra"]["emergence_t_rel_go"] == pytest.approx(6.0, abs=0.06)
    ev = [{"kind": "stop_start", "ids": [1], "t_sim": 104.0}]
    ok, det = am.encounter_flags([{"name": "I", "type": "I5", "ids": [1], "designed_min_dist_m": 0.3}], "time", {}, {}, {}, ev, 100.0, ot, oxy, gt, vis_all, cam, 0)
    assert ok is True and det["I"]["criteria"]["stop_or_turn_back_in_view"]["ok"] is True
    ok, det = am.encounter_flags([{"name": "I", "type": "I5", "ids": [1], "designed_min_dist_m": 0.3}], "time", {}, {}, {}, [], 100.0, ot, oxy, gt, vis_all, cam, 0)
    assert ok is False


def test_encounter_i4_pattern():
    t = np.arange(100.0, 120.0, 0.02)
    ot, oxy = t, straight(t, (0, 0), (12, 0), 100.0, 110.0)
    gt = {1: (t, np.tile([5.0, 1.0], (len(t), 1)))}
    cam = (t, oxy, np.zeros(len(t)))

    def vis(pid, tq, blk=False):
        b = (tq >= 103.0) & (tq < 104.2)
        return b if blk else (tq < 108.0) & ~b
    ok, det = am.encounter_flags([{"name": "O", "type": "I4", "ids": [1]}], "time", {}, {}, {}, [], 100.0, ot, oxy, gt, vis, cam, 0)
    assert ok is True and det["O"]["extra"]["occlusion_realised_s"] == pytest.approx(1.2, abs=0.05)


def test_static_detection_by_class():
    from scot_bench.labeler import FovParams
    arena = {"clutter": [{"id": "lo", "shape": "box", "x": 4.0, "y": 0.0, "sx": 0.4, "sy": 0.4, "h": 0.4},
                         {"id": "pl", "shape": "cyl", "x": 5.0, "y": 1.0, "r": 0.05, "h": 2.0},
                         {"id": "bh", "shape": "box", "x": -4.0, "y": 0.0, "sx": 1.0, "sy": 1.0, "h": 2.0}]}
    ents = sl.clutter_entries(arena)
    # costmap sees the low box in 2 of 3 frames, never the pole; the third object is behind the camera
    grids = [(1.0, np.array([[4.0, 0.0], [4.1, 0.1]]), 0.05), (1.3, np.array([[4.0, 0.0]]), 0.05), (1.6, np.array([[9.0, 9.0]]), 0.05)]
    sdet, per = am.static_detection_by_class(ents, np.zeros(2), grids, np.array([0.0, 5.0]), np.zeros((2, 2)), np.zeros(2), [], FovParams(87.0, 0.3, 7.0), 0.0)
    assert sdet["low"] == {"n_obj": 1, "n_frames_in_view": 3, "n_detected": 2, "rate": pytest.approx(2 / 3)}
    assert sdet["pole"]["n_detected"] == 0 and sdet["pole"]["n_frames_in_view"] == 3
    assert sdet["tall"]["n_frames_in_view"] == 0 and sdet["tall"]["rate"] is None
    # an occluder in front of the low box hides it (own id excluded from the occluders)
    wall = [("w", np.array([[2.0, -1.0], [2.2, -1.0], [2.2, 1.0], [2.0, 1.0]]))]
    sdet, _ = am.static_detection_by_class(ents, np.zeros(2), grids, np.array([0.0, 5.0]), np.zeros((2, 2)), np.zeros(2), wall, FovParams(87.0, 0.3, 7.0), 0.0)
    assert sdet["low"]["n_frames_in_view"] == 0
    # OccupancyGrid conversion: 3 x 2 grid, origin (10, 20), 0.5 m cells, lethal at (col 2, row 0) and (col 0, row 1)
    xy = am.lethal_xy([0, 0, 100, 254, 0, 0], 3, (10.0, 20.0), 0.5)
    assert np.allclose(xy, [[11.25, 20.25], [10.25, 20.75]])
