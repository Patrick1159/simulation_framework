"""Motion library: generators (geometry, speed limits, turn rate, dwell), composition (C1, bounded acceleration), interpenetration, pre-roll for
every primitive, backward compatibility, collision attribution, episode sampler."""
import glob
import math
import os

import numpy as np
import pytest
import yaml

from scot_bench import motion as mo
from scot_bench import motion_library as ml
from scot_bench.collision_attribution import V_REST, attribute_collisions
from scot_bench.motion_episode import PROFILES, _ped_entry, _scene_dict, sample_episode
from scot_bench.scenario import make_crossing_scenario, scenario_from_dict
from scot_bench.survivability import static_clearance_fn
from scot_bench.trajectory import build_trajectories
from scot_bench.validator import pre_go_visibility, validate_scenario
from scot_bench.waypoint_graph import CLEAR, WaypointGraph, segment_min_clearance

DT = 0.05
A_MAX = 2.0


def _room(w=24.0, h=16.0, wall=True):
    """Walls as polygons around [0,w]x[0,h] (+ an inner wall) -> clearance function and graph."""
    polys = [np.array(p, float) for p in ([[-2, -2], [w + 2, -2], [w + 2, 0], [-2, 0]], [[-2, h], [w + 2, h], [w + 2, h + 2], [-2, h + 2]],
                                          [[-2, 0], [0, 0], [0, h], [-2, h]], [[w, 0], [w + 2, 0], [w + 2, h], [w, h]])]
    if wall:
        polys.append(np.array([[11.5, 0], [12.5, 0], [12.5, 10], [11.5, 10]], float))
    cf = static_clearance_fn(None, polys)
    return cf, WaypointGraph.build(cf, (0.0, w, 0.0, h))


def _ctx(seed=1, duration=30.0, start=(3.0, 3.0, 0.0), goal=(10.0, 3.0), wall=True):
    cf, g = _room(wall=wall)
    return ml.Ctx(np.random.default_rng(seed), g, start, goal, 1.2, 0.75, duration, polys=[]), cf


def _grid(path, prog, t_start, T):
    return mo.sample_on_grid(path, prog, t_start, T, DT)


# ------------------------------------------------------------------------------------------------ speed program / path
def test_speed_accel_limits_and_continuity():
    path = mo.build_path([[0, 0], [8, 0], [8, 8], [16, 8]])
    prog = mo.speed_program(path, 1.3)
    t, xy, sp = _grid(path, prog, 0.0, prog.total_time - 0.5)
    assert sp.max() <= 1.3 + 1e-6
    v = np.gradient(xy, DT, axis=0)
    acc = np.linalg.norm(np.diff(v, axis=0) / DT, axis=1)
    assert acc.max() <= A_MAX              # bounded acceleration (ramps 1 m/s^2 tangential + <= 1 m/s^2 centripetal)
    assert np.abs(np.diff(v, axis=0)).max() < A_MAX * DT        # velocity continuous, position C1
    assert np.linalg.norm(np.diff(xy, axis=0), axis=1).max() <= 1.3 * DT + 1e-6      # no jump


def test_turn_arc_radius_slowdown_and_rate():
    path = mo.build_path([[0, 0], [10, 0], [10, 10]])
    (turn,) = path.turns
    assert not turn["inplace"] and mo.R_MIN <= turn["R"] <= mo.R_MAX and abs(turn["angle_deg"] - 90) < 1e-6
    prog = mo.speed_program(path, 1.4)
    t, xy, sp = _grid(path, prog, 0.0, 12.0)
    a0, a1 = [p for p in path.pieces if math.isfinite(p[2])][0][:2]
    s_t = prog.s_at(t)
    on_arc = (s_t > a0 + 1e-3) & (s_t < a1 - 1e-3)
    cap = math.sqrt(mo.A_LAT * turn["R"])
    assert on_arc.any() and sp[on_arc].max() <= cap + 1e-3            # turn slowdown cap
    assert sp[on_arc].max() / turn["R"] <= mo.OMEGA                   # heading rate below the in-place rate of Brown 2021
    head = np.unwrap(np.arctan2(*np.gradient(xy, DT, axis=0).T[::-1]))
    assert np.abs(np.gradient(head, DT))[(sp > 0.3)].max() <= mo.OMEGA + 1e-6


def test_inplace_turn_when_arc_does_not_fit_and_dwell():
    path = mo.build_path([[0, 0], [3, 0], [3, 1.0], [8, 1.0]])         # 90 deg corners with 1 m segment: R_fit < 1 m
    assert any(tn["inplace"] for tn in path.turns)
    with pytest.raises(mo.PathInfeasible):
        mo.build_path([[0, 0], [3, 0], [3, 1.0], [8, 1.0]], allow_inplace=False)
    prog = mo.speed_program(path, 1.2)
    for a, b, kind in prog.dwells:
        assert kind == "turn" and b - a >= math.radians(90) / mo.OMEGA - 1e-9
    # designed dwell: stands exactly dwell seconds (speed 0), positions fixed
    path = mo.build_path([[0, 0], [6, 0], [12, 0]], dwell={1: 3.0})
    prog = mo.speed_program(path, 1.2)
    (a, b, kind), = prog.dwells
    assert kind == "dwell" and abs((b - a) - 3.0) < 1e-9
    t, xy, sp = _grid(path, prog, 0.0, prog.total_time - 0.1)
    inside = (t > a + 0.3) & (t < b - 0.3)
    assert sp[inside].max() < 1e-6 and np.ptp(xy[inside][:, 0]) < 1e-9
    assert abs(xy[np.argmin(np.abs(t - (a + b) / 2))][0] - 6.0) < 1e-6


# ------------------------------------------------------------------------------------------------ graph
def test_waypoint_graph_free_connected_deterministic():
    cf, g = _room()
    cf2, g2 = _room()
    assert np.array_equal(g.nodes, g2.nodes)                           # deterministic
    assert (g.clearance >= CLEAR - 1e-9).all() and g.n > 20
    i, j = 0, g.n - 1
    r = g.route(i, j)
    for a, b in zip(r[:-1], r[1:]):
        assert segment_min_clearance(cf, a, b) >= CLEAR - 1e-9         # routes on free space
    assert set(g.kind) <= {"door", "wall", "open", "end", "junction", "corridor"}


# ------------------------------------------------------------------------------------------------ primitives
@pytest.mark.parametrize("prim", ["P1", "P2", "P3", "P4", "P5", "P6", "P7"])
def test_primitive_valid_preroll_and_moves(prim):
    ctx, cf = _ctx(seed=3)
    kinds = []
    for _ in range(20):          # the sampler keeps a candidate only if the validator accepts it (e.g. not passing the waiting robot)
        rz = ml.make_single(ctx, prim)
        assert rz.t0 <= 0 and abs(rz.t0 / DT - round(rz.t0 / DT)) < 1e-9
        assert abs(rz.t0 + DT * (len(rz.xy) - 1) - ctx.duration) < 1e-9
        d = _scene_dict("x", "room", 0, ctx.duration, ctx.start, ctx.goal, [], [_ped_entry(101, "s", rz)], [], {})
        scn = scenario_from_dict(d)
        rep = validate_scenario(scn, clearance_fn=cf)
        if rep.ok:
            break
        kinds += rep.kinds()
    assert rep.ok, str(rep)
    assert set(kinds) <= {"robot_start_conflict"}          # the only rejection a single pedestrian may meet in this room
    assert not pre_go_visibility(scn)[101]["visible"]                    # held at an invisible point
    tr = build_trajectories(scn, with_pre_roll=True)[101]
    sp = np.linalg.norm(tr.velocity_samples(), axis=1)
    dw = rz.meta["dwells"]
    moving = np.ones(len(sp), bool)
    for a, b, _ in dw:
        moving &= ~((tr.t[:-1] >= a - 0.3) & (tr.t[:-1] <= b + 0.3))
    k0 = tr.onset_index + 8
    assert (sp[k0:][moving[k0:]] > 0.05).all()                           # in motion for the whole episode except the designed dwells
    assert sp[-1] > 0.05
    if prim == "P3":
        assert any(k == "reverse" for _, _, k in dw)
    if prim in ("P6", "P7"):
        des = rz.meta["design"]
        t_arr = des["t_arrive"]
        x = ctx.p0 + ctx.e * des["s_x"] + (ctx.n * des["lateral_m"] if prim == "P6" else 0.0)
        assert np.linalg.norm(tr.pos(t_arr) - x) < 0.15                   # passes the designed point at the designed absolute time


def test_visible_start_is_rejected_and_lead_in_fixes_it():
    ctx, cf = _ctx(seed=2, wall=False)
    in_view = ctx.p0 + 4.0 * ctx.e
    ctx.graph.clearance_fn = lambda p: np.full(len(np.atleast_2d(p)), 5.0)     # the test routes leave the room: free space everywhere
    plan = ml.Plan([in_view, in_view + np.array([0.0, 6.0]), in_view + np.array([0.0, 60.0])], 1.2, ["P1"], t_start=0.0)
    with pytest.raises(ml.NeedLeadIn):
        ml.realize(ctx, plan)                                            # route start visible, no lead-in allowed
    for seed in range(5):
        ctx.rng = np.random.default_rng(seed)
        p7 = ml.p7_cross(ctx, beta=90.0, side=1)
        try:
            rz = ml.realize_loop(ctx, p7)
        except (ml.NeedLeadIn, mo.PathInfeasible):
            continue
        assert ctx.invisible_at_go(rz.xy[0])
        return
    pytest.fail("no P7 realised")


def test_pairs_follow_group_cross():
    for name in ("follow", "group", "cross"):
        for seed in range(12):      # the narrow rules of a pair (wide arcs, designed gap) are met by some seeds only
            ctx, cf = _ctx(seed=seed, wall=False)
            try:
                a, b, desc = ml.PAIRS[name](ctx)
                break
            except ml.NeedLeadIn:
                continue
        else:
            pytest.fail("no %s pair in 12 seeds" % name)
        d = _scene_dict("x", "room", 0, ctx.duration, ctx.start, ctx.goal, [], [_ped_entry(101, "s", a), _ped_entry(102, "s", b)],
                        [dict(desc, ids=[101, 102])], {})
        scn = scenario_from_dict(d)
        rep = validate_scenario(scn, clearance_fn=cf)
        assert rep.ok, "%s: %s" % (name, rep)
        tr = build_trajectories(scn, with_pre_roll=True)
        dist = np.linalg.norm(tr[101].xy - tr[102].xy, axis=1)
        if name == "group":
            assert abs(dist.mean() - desc["lateral_m"]) < 1e-3 and dist.min() >= 0.6 - 1e-3
        if name == "follow":
            assert 1.0 <= desc["lag_s"] <= 3.0 + 1e-9
        if name == "cross":
            gap = dist.min() - 0.5
            assert gap > 0 and abs(gap - desc["gap_target_m"]) <= 0.1       # near miss: designed gap between the disc boundaries, never an overlap


# ------------------------------------------------------------------------------------------------ validator
def _two_timed(p1, p2, pairs=None, t=np.arange(-1.0, 10.0 + 1e-9, DT)):
    peds = []
    for i, (a, b) in enumerate((p1, p2)):
        xy = np.array(a)[None, :] + (t[:, None] - t[0]) * np.array(b)[None, :]
        peds.append({"id": 101 + i, "skin": "s", "radius": 0.25,
                     "trajectory": {"type": "timed", "t0": float(t[0]), "dt": DT, "xy": xy.tolist(), "meta": {"dwells": []}}})
    d = {"scenario_id": "p", "world": "w", "duration": 10.0, "robot": {"start": [-30.0, -30.0, 0.0], "goal": [-20.0, -30.0]}, "pedestrians": peds}
    if pairs:
        d["pairs"] = pairs
    return scenario_from_dict(d)


def test_interpenetration_and_designated_near_miss():
    # head-on on the same line: overlap
    scn = _two_timed(([-8.0, 20.0], [1.2, 0.0]), ([8.0, 20.0], [-1.2, 0.0]))
    assert "ped_overlap" in validate_scenario(scn).kinds()
    # parallel passing with a gap of 0.1 m between the disc boundaries: not an overlap but an undesignated near pass
    scn = _two_timed(([-8.0, 20.0], [1.2, 0.0]), ([8.0, 20.6], [-1.2, 0.0]))
    k = validate_scenario(scn).kinds()
    assert "ped_overlap" not in k and "ped_proximity" in k
    # the same pair designated as a near miss with the designed gap 0.1 m
    scn = _two_timed(([-8.0, 20.0], [1.2, 0.0]), ([8.0, 20.6], [-1.2, 0.0]),
                     pairs=[{"type": "cross", "ids": [101, 102], "gap_target_m": 0.1}])
    k = validate_scenario(scn).kinds()
    assert "ped_overlap" not in k and "ped_proximity" not in k and "pair_gap" not in k


def test_validator_rules_standing_and_late_start():
    t = np.arange(-1.0, 10.0 + 1e-9, DT)
    xy = np.stack([20 + np.clip(t, 2.0, 5.0) * 1.0, 20 + 0 * t], 1)       # walks, stands from t=2? (moves until 2 -> clip) : stands t in [-1,2] and [5,10]
    d = {"scenario_id": "p", "world": "w", "duration": 10.0, "robot": {"start": [-30.0, -30.0, 0.0], "goal": [-20.0, -30.0]},
         "pedestrians": [{"id": 101, "skin": "s", "trajectory": {"type": "timed", "t0": -1.0, "dt": DT, "xy": xy.tolist(), "meta": {"dwells": []}}}]}
    k = validate_scenario(scenario_from_dict(d)).kinds()
    assert "stands_still" in k and "starts_after_go" in k               # onset after GO + undesignated standing
    d["pedestrians"][0]["trajectory"]["meta"]["dwells"] = [[5.0, 10.0, "dwell"]]
    assert "stands_still" in validate_scenario(scenario_from_dict(d)).kinds()      # still stands at the end of the scene


def test_robot_keep_out_and_visible_timed_start():
    t = np.arange(-1.0, 10.0 + 1e-9, DT)
    xy = np.stack([4.0 + 0.0 * t, 0.2 * 0 + 1.2 * t], 1)                  # starts 4 m ahead of the robot in view, passes near the robot start? no
    d = {"scenario_id": "p", "world": "w", "duration": 10.0, "robot": {"start": [0.0, 0.0, 0.0], "goal": [10.0, 0.0]},
         "pedestrians": [{"id": 101, "skin": "s", "trajectory": {"type": "timed", "t0": -1.0, "dt": DT, "xy": xy.tolist(), "meta": {"dwells": []}}}]}
    assert "visible_before_motion" in validate_scenario(scenario_from_dict(d)).kinds()
    xy2 = np.stack([-0.3 + 0 * t, 1.0 * t], 1)                            # passes the waiting robot at 0.3 m at t = 0
    d["pedestrians"][0]["trajectory"]["xy"] = xy2.tolist()
    assert "robot_start_conflict" in validate_scenario(scenario_from_dict(d)).kinds()


# ------------------------------------------------------------------------------------------------ backward compatibility
def test_backward_compatibility_existing_scenes_and_serialisation():
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.normpath(os.path.join(here, "..", "..", "..", "harness", "arena", "scot", "scenes"))
    files = sorted(glob.glob(os.path.join(root, "*.yaml")) + glob.glob(os.path.join(root, "sampled", "*.yaml")))
    if not files:
        pytest.skip("scene directory not found")
    for f in files:
        raw = yaml.safe_load(open(f))
        scn = scenario_from_dict(raw)                                      # loads
        d = scn.to_dict()
        assert "pairs" not in d                                            # unchanged serialisation for scenes without pairs
        assert all(p["trajectory"]["type"] in ("crossing", "waypoints") for p in d["pedestrians"])
        build_trajectories(scn, with_pre_roll=True)
    scn = make_crossing_scenario(duration=16.0)
    assert validate_scenario(scn).kinds() in ([], ["visible_before_motion"])


# ------------------------------------------------------------------------------------------------ collision attribution
def _coll(robot_v, cmd_v, ped_v, noise=0.0):
    t = np.arange(0.0, 6.0 + 1e-9, 0.02)
    # robot on the x axis; pedestrian crosses the robot position at t = 3
    rx = 5.0 + robot_v * t + noise * np.sin(50 * t)
    oxy = np.stack([rx, np.zeros_like(t)], 1)
    gt = {7: (t, np.stack([np.full_like(t, 5.0 + robot_v * 3.0), -ped_v * (3.0 - t)], 1))}
    cmd = np.stack([t, np.full_like(t, cmd_v), np.zeros_like(t)], 1)
    ov = np.full_like(t, robot_v)
    return attribute_collisions(t, oxy, gt, 0.25, 0.25, ov=ov, cmd=cmd)


def test_collision_attribution_synthetic():
    r = _coll(0.0, 0.0, 1.2)                                               # standing robot, commanded zero, pedestrian walks in
    assert (r["collisions_ped_induced"], r["collisions_robot_moving"], r["collisions_ped_total"]) == (1, 0, 1)
    (e,) = r["collision_events_ped_detail"]
    assert abs(e["closing_speed_mps"] - 1.2) < 0.05 and e["robot_speed_mps"] < V_REST and e["commanded_zero"]
    r = _coll(1.0, 1.0, 1.2)                                               # moving robot
    assert (r["collisions_ped_induced"], r["collisions_robot_moving"]) == (0, 1)
    r = _coll(0.0, 0.5, 1.2)                                               # physically at rest but commanded to move (stuck): not "commanded zero"
    assert (r["collisions_ped_induced"], r["collisions_robot_moving"]) == (0, 1)
    r = _coll(0.002, 0.0, 1.0)                                             # speed below the measured odometry noise level, commanded zero: at rest
    assert r["collisions_ped_induced"] == 1
    r = _coll(0.05, 0.0, 1.0)                                              # rolling out (0.05 m/s) after a stop command: still moving
    assert r["collisions_robot_moving"] == 1


# ------------------------------------------------------------------------------------------------ episode sampler
def _write_room_map(root, name="test_room", w=24.0, h=16.0):
    from PIL import Image
    d = os.path.join(root, name, "map")
    os.makedirs(d)
    res = 0.1
    img = np.zeros((int((h + 4) / res), int((w + 4) / res)), np.uint8)       # 0 = occupied
    r0, r1 = int(2 / res), int((h + 2) / res)
    c0, c1 = int(2 / res), int((w + 2) / res)
    img[r0:r1, c0:c1] = 254
    Image.fromarray(img).save(os.path.join(d, "map.pgm"))
    yaml.safe_dump({"image": "map.pgm", "resolution": res, "origin": [-2.0, -2.0, 0.0], "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.196},
                   open(os.path.join(d, "map.yaml"), "w"))
    return root


def test_episode_sampler(tmp_path):
    root = _write_room_map(str(tmp_path))
    PROFILES["test_room"] = dict(n=(4, 6), boxes=(1, 2), rr=("P6", "P7"))
    ep = sample_episode("test_room", 5, root)
    ep2 = sample_episode("test_room", 5, root)
    assert ep.scene == ep2.scene                                            # deterministic from (map, seed)
    scn = scenario_from_dict(yaml.safe_load(yaml.safe_dump(ep.scene)))      # the yaml replays
    assert validate_scenario(scn).ok
    lab = ep.labels
    assert lab["encounters_robot"] >= 1                                     # a robot-relevant P6 / P7 on the nominal path
    prims = [p.trajectory["meta"]["tags"][0].split("-")[0] for p in scn.pedestrians]
    assert prims.count("P6") + prims.count("P7") >= 1
    assert lab["tracker_loading_peds"] >= 1
    for k in ("francis", "euro_ncap", "turns_ge45", "stops", "pairs", "occlusion_fraction"):
        assert k in lab
    sv = ep.survivability
    assert 0.0 <= sv["difficulty_0_10"] <= 10.0 and sv["n_cells"] > 0
    assert ep.scene["arena"]["map"] == "test_room" and ep.scene["arena"]["offset"] == [0.0, 0.0]
    other = sample_episode("test_room", 6, root)
    assert other.scene["pedestrians"] != ep.scene["pedestrians"]
    # stratification hook: an impossible range is reported, not silently ignored
    with pytest.raises(RuntimeError):
        sample_episode("test_room", 5, root, max_attempts=2, s_range=(11.0, 12.0))
