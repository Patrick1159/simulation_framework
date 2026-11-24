import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import scot_bridge as sb  # noqa: E402

SIGMA_A = 1.0


def mode(w, x, P=None):
    return sb.Mode(w, np.array(x, dtype=float),
                   np.diag([0.04, 0.04, 0.09, 0.09]) if P is None else np.array(P, dtype=float))


# ---- stage margin -----------------------------------------------------------

def test_chord_margin():
    # R = 0.5 m, v_c = 1.5 + 1.4 m/s, dt = 0.2 s: chord half-length 0.29 m, depth 0.5 - sqrt(0.25 - 0.0841) = 0.0927 m
    d = sb.chord_margin(0.5, 2.9, 0.2)
    assert d == pytest.approx(0.5 - math.sqrt(0.25 - 0.29 ** 2), abs=1e-12)
    assert d == pytest.approx(0.0927, abs=1e-4)
    # the continuous-time minimum of a worst-case chord between two nodes at distance R equals R - delta
    assert math.sqrt(0.5 ** 2 - 0.29 ** 2) == pytest.approx(0.5 - d)
    assert sb.chord_margin(0.5, 0.0, 0.2) == 0.0
    with pytest.raises(ValueError):
        sb.chord_margin(0.5, 6.0, 0.2)


# ---- propagation ----------------------------------------------------------

def test_propagation_closed_form():
    P0 = np.array([[0.1, 0.0, 0.02, 0.0],
                   [0.0, 0.2, 0.0, -0.01],
                   [0.02, 0.0, 0.3, 0.0],
                   [0.0, -0.01, 0.0, 0.4]])
    x0 = np.array([1.0, 2.0, 0.5, -0.3])
    dt = 0.7
    x, P = sb.propagate(x0, P0, dt, SIGMA_A)
    assert np.allclose(x, [1.0 + 0.5 * dt, 2.0 - 0.3 * dt, 0.5, -0.3])
    q = SIGMA_A ** 2
    assert P[0, 0] == pytest.approx(0.1 + dt ** 2 * 0.3 + 2 * dt * 0.02 + q * dt ** 3 / 3)
    assert P[1, 1] == pytest.approx(0.2 + dt ** 2 * 0.4 + 2 * dt * (-0.01) + q * dt ** 3 / 3)
    assert P[0, 2] == pytest.approx(0.02 + dt * 0.3 + q * dt ** 2 / 2)
    assert P[2, 2] == pytest.approx(0.3 + q * dt)
    assert np.allclose(P, P.T)


def test_propagation_composes_exactly():
    P0 = np.diag([0.1, 0.1, 0.2, 0.2])
    x0 = np.array([0.0, 0.0, 1.0, 0.0])
    x1, P1 = sb.propagate(x0, P0, 0.4, SIGMA_A)
    x2, P2 = sb.propagate(x1, P1, 0.6, SIGMA_A)
    xd, Pd = sb.propagate(x0, P0, 1.0, SIGMA_A)
    assert np.allclose(x2, xd) and np.allclose(P2, Pd)


def test_no_backward_or_nan_propagation():
    P0 = np.eye(4)
    x0 = np.array([1.0, 1.0, 1.0, 1.0])
    for dt in (0.0, -1.0, float("nan")):
        x, P = sb.propagate(x0, P0, dt, SIGMA_A)
        assert np.array_equal(x, x0) and np.array_equal(P, P0)


def test_velocity_error_grows_linearly_in_position_std():
    # sigma_a = 0: pure velocity uncertainty -> position std ~ k, not sqrt(k)
    P0 = np.diag([0.0, 0.0, 0.25, 0.25])
    s = [math.sqrt(sb.propagate(np.zeros(4), P0, t, 0.0)[1][0, 0]) for t in (1.0, 2.0)]
    assert s[1] == pytest.approx(2 * s[0])


# ---- ellipse --------------------------------------------------------------

def test_ellipse_known_covariance():
    th = 0.6
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    P2 = R @ np.diag([4.0, 0.25]) @ R.T
    major, minor, yaw = sb.position_ellipse(P2)
    assert major == pytest.approx(2.0) and minor == pytest.approx(0.5)
    assert yaw == pytest.approx(th)


def test_ellipse_yaw_in_half_plane_and_axis_aligned():
    major, minor, yaw = sb.position_ellipse(np.diag([1.0, 9.0]))
    assert major == pytest.approx(3.0) and minor == pytest.approx(1.0)
    assert yaw == pytest.approx(math.pi / 2)
    # direction reported modulo pi: 2.5 rad -> -0.64 rad
    th = 2.5
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    _, _, yaw = sb.position_ellipse(R @ np.diag([4.0, 1.0]) @ R.T)
    assert yaw == pytest.approx(th - math.pi)


def test_ellipse_floor_and_isotropic():
    major, minor, _ = sb.position_ellipse(np.zeros((2, 2)), min_axis=0.01)
    assert major == minor == 0.01
    major, minor, _ = sb.position_ellipse(0.04 * np.eye(2))
    assert major == pytest.approx(0.2) and minor == pytest.approx(0.2)


# ---- moment matching ------------------------------------------------------

def test_moment_match_mean_and_total_covariance():
    a = mode(0.3, [0, 0, 1, 0])
    b = mode(0.7, [2, 1, 0, 1], np.diag([0.1, 0.2, 0.3, 0.4]))
    mm = sb.moment_match([a, b])
    mu = 0.3 * a.x + 0.7 * b.x
    assert np.allclose(mm.x, mu)
    P = np.zeros((4, 4))
    for m in (a, b):
        d = (m.x - mu).reshape(4, 1)
        P += m.w * (m.P + d @ d.T)
    assert np.allclose(mm.P, P)
    assert mm.w == pytest.approx(1.0)
    # total covariance dominates the weighted within-mode covariance
    assert np.all(np.linalg.eigvalsh(mm.P - (0.3 * a.P + 0.7 * b.P)) >= -1e-12)


def test_moment_match_single_mode_identity():
    a = mode(0.5, [1, 2, 3, 4])
    mm = sb.moment_match([a])
    assert np.allclose(mm.x, a.x) and np.allclose(mm.P, a.P)


# ---- merge criterion ------------------------------------------------------

TAUS = sb.horizon_times(0.0, 0.0, 30, 0.2)


def test_merge_close_modes_far_modes_kept():
    thr = 2 * (0.3 + 0.18)
    close = [mode(0.6, [0, 0, 1, 0]), mode(0.4, [0.3, 0, 1, 0])]
    out = sb.merge_decision_relevant(close, TAUS, thr)
    assert len(out) == 1 and out[0].w == pytest.approx(1.0)
    far = [mode(0.6, [0, 0, 1, 0]), mode(0.4, [0, 2.0, 1, 0])]
    assert len(sb.merge_decision_relevant(far, TAUS, thr)) == 2


def test_merge_uses_max_distance_over_horizon():
    thr = 2 * (0.3 + 0.18)
    # close now, diverging later (velocities differ): not merged
    div = [mode(0.5, [0, 0, 1, 0.0]), mode(0.5, [0.1, 0, 1, 0.5])]
    assert len(sb.merge_decision_relevant(div, TAUS, thr)) == 2
    # far now, converge later is still far at k=0: not merged
    conv = [mode(0.5, [0, 3, 1, -0.5]), mode(0.5, [0, -3, 1, 0.5])]
    assert len(sb.merge_decision_relevant(conv, TAUS, thr)) == 2


def test_merge_chain_is_repeated():
    thr = 1.0
    ms = [mode(1 / 3, [0, 0, 0, 0]), mode(1 / 3, [0.4, 0, 0, 0]), mode(1 / 3, [0.8, 0, 0, 0])]
    out = sb.merge_decision_relevant(ms, TAUS, thr)
    assert len(out) <= 2  # at least the closest pair merged, possibly all
    assert sum(m.w for m in out) == pytest.approx(1.0)


# ---- export levels --------------------------------------------------------

def three_modes():
    return [mode(0.5, [0, 0, 1, 0]), mode(0.3, [0, 3, 1, 0]), mode(0.2, [0, -3, 1, 0])]


def test_levels_basic():
    ms, r = three_modes(), 0.8
    thr = 0.96
    o = sb.export_modes(ms, "0a", r, TAUS, thr)
    assert len(o) == 1 and o[0].w == pytest.approx(r) and np.allclose(o[0].x, ms[0].x)
    o = sb.export_modes(ms, "1b", r, TAUS, thr, kappa=2.5)
    assert len(o) == 1 and np.allclose(o[0].P, 2.5 * ms[0].P)
    o = sb.export_modes(ms, "1a", r, TAUS, thr)
    assert len(o) == 1 and o[0].w == pytest.approx(r)
    assert np.allclose(o[0].x, 0.5 * ms[0].x + 0.3 * ms[1].x + 0.2 * ms[2].x)
    o = sb.export_modes(ms, "2b", r, TAUS, thr)
    assert [m.w for m in o] == pytest.approx([0.4, 0.24, 0.16])
    o = sb.export_modes(ms, "2a", r, TAUS, thr)
    assert len(o) == 3 and sum(m.w for m in o) == pytest.approx(r)
    o = sb.export_modes(ms, "2c", r, TAUS, thr)
    assert [m.w for m in o] == pytest.approx([r / 3] * 3)


def test_weights_normalised_then_existence():
    ms = [mode(2.0, [0, 0, 0, 0]), mode(2.0, [0, 5, 0, 0])]
    o = sb.export_modes(ms, "2b", 0.5, TAUS, 1.0)
    assert [m.w for m in o] == pytest.approx([0.25, 0.25])


def test_2c_equal_weights_after_merge():
    ms = [mode(0.45, [0, 0, 0, 0]), mode(0.45, [0.2, 0, 0, 0]), mode(0.1, [0, 5, 0, 0])]
    o = sb.export_modes(ms, "2c", 1.0, TAUS, 1.0)
    assert len(o) == 2 and [m.w for m in o] == pytest.approx([0.5, 0.5])


def test_bad_level_and_nonfinite_modes():
    with pytest.raises(ValueError):
        sb.export_modes(three_modes(), "3x", 1.0, TAUS, 1.0)
    bad = mode(0.5, [float("nan"), 0, 0, 0])
    o = sb.export_modes([bad, mode(0.5, [1, 1, 0, 0])], "2b", 1.0, TAUS, 1.0)
    assert len(o) == 1 and o[0].w == pytest.approx(1.0)
    assert sb.export_modes([bad], "0a", 1.0, TAUS, 1.0) == []


# ---- risk allocation ------------------------------------------------------

def test_risk_single_mode_prob_one_is_eps():
    assert sb.allocate_risk([1.0], 0.05) == [0.05]
    assert sb.kept_modes([1.0], 0.05) == [(0, 0.05)]


def test_risk_equal_contribution():
    eps = 0.05
    p = [0.5, 0.3, 0.2]
    e = sb.allocate_risk(p, eps)
    for pi, ei in zip(p, e):
        assert ei == pytest.approx(eps / (3 * pi))
        assert pi * ei == pytest.approx(eps / 3)  # equal contribution


def test_risk_tiny_weight_dropped_and_rest_reallocated():
    eps = 0.05
    p = [0.60, 0.395, 0.005]   # eps/(3*0.005) = 3.33 >= 1 -> dropped
    kept = sb.kept_modes(p, eps)
    assert [h for h, _ in kept] == [0, 1]
    assert kept[0][1] == pytest.approx(eps / (2 * 0.60))
    assert kept[1][1] == pytest.approx(eps / (2 * 0.395))
    assert sb.allocate_risk(p, eps)[2] >= 1.0


def test_risk_edge_cases():
    # existence below eps: single mode p < eps is dropped entirely
    assert sb.kept_modes([0.04], 0.05) == []
    # zero / negative probabilities never kept
    k = sb.kept_modes([0.0, 1.0], 0.05)
    assert [h for h, _ in k] == [1]
    assert sb.kept_modes([], 0.05) == []
    # M_kept computed once with M = received modes: borderline mode
    # p=0.0125: eps/(2*0.0125)=2.0 -> not counted; M_kept=1, p0=0.9875 -> eps_0=0.0506
    e = sb.allocate_risk([0.9875, 0.0125], 0.05)
    assert e[0] == pytest.approx(0.05 / 0.9875) and e[1] >= 1.0
    # second pass can push a counted mode over 1 -> still skipped by the caller
    kept = sb.kept_modes([0.03, 0.03, 0.03], 0.05)  # eps/(3*0.03)=0.555 counted; eps_h=0.555
    assert len(kept) == 3 and all(e < 1.0 for _, e in kept)


def test_chi_matches_cpp_rule():
    assert sb.chi_from_risk(0.05) == pytest.approx(-2 * math.log(0.05))
    assert sb.chi_from_risk(0.01) == pytest.approx(9.2103, abs=1e-3)


# ---- N poses, latency compensation ---------------------------------------

CFG = dict(export_level="2a", N=30, dt=0.2, sigma_a=SIGMA_A, kappa=1.0,
           r_robot=0.18, min_axis=0.01)


def make_track(**kw):
    d = dict(id=3, existence=0.9, radius=0.3, z=0.9, t_state=10.0,
             modes=[mode(1.0, [1.0, 2.0, 0.5, 0.0])])
    d.update(kw)
    return sb.TrackIn(**d)


def test_n_poses_not_n_minus_one():
    spec = sb.track_to_spec(make_track(), 10.0, CFG)
    for m in spec["modes"]:
        assert len(m["steps"]) == CFG["N"] == 30
    spec = sb.track_to_spec(make_track(), 10.0, dict(CFG, N=7))
    assert len(spec["modes"][0]["steps"]) == 7


def test_latency_compensation_and_step_spacing():
    spec = sb.track_to_spec(make_track(), 10.3, CFG)
    steps = spec["modes"][0]["steps"]
    # state is 0.3 s old; step k is at now + (k+1)*dt (solver stage k+1)
    assert steps[0][0] == pytest.approx(1.0 + 0.5 * (0.3 + 0.2))
    assert steps[5][0] == pytest.approx(1.0 + 0.5 * (0.3 + 6 * 0.2))
    # obstacle pose = first exported mode at 'now' (0.3 s old state)
    assert spec["pos"][0] == pytest.approx(1.0 + 0.5 * 0.3)
    assert spec["heading"] == pytest.approx(0.0)
    # covariance grows with the age of the state: k=0 at age 0.3 s > at age 0
    s0 = sb.track_to_spec(make_track(), 10.0, CFG)["modes"][0]["steps"][0]
    assert steps[0][3] > s0[3]
    # semi-axes are non-decreasing along the horizon for a CV model with P0 > 0
    maj = [s[3] for s in steps]
    assert all(b >= a - 1e-12 for a, b in zip(maj, maj[1:]))
    assert spec["modes"][0]["prob"] == pytest.approx(0.9)


def test_state_in_future_is_not_propagated_backwards():
    spec = sb.track_to_spec(make_track(), 9.0, CFG)  # now < t_state
    assert spec["modes"][0]["steps"][0][0] == pytest.approx(1.0)


def test_multimode_spec_probabilities_and_unusable_track():
    tr = make_track(modes=[mode(0.7, [0, 0, 1, 0]), mode(0.3, [0, 3, 1, 0])])
    spec = sb.track_to_spec(tr, 10.0, dict(CFG, export_level="2b"))
    assert [m["prob"] for m in spec["modes"]] == pytest.approx([0.63, 0.27])
    assert sb.track_to_spec(make_track(modes=[]), 10.0, CFG) is None


def test_yaw_is_major_axis_direction_in_steps():
    P = np.diag([0.01, 0.01, 0.01, 0.01])
    P[0, 0] = 0.5   # elongated along x at k=0
    tr = make_track(modes=[mode(1.0, [0, 0, 0, 0], P)])
    s = sb.track_to_spec(tr, 10.0, CFG)["modes"][0]["steps"][0]
    assert s[3] > s[4] and s[2] == pytest.approx(0.0)


# ---- tentative tracks: existence goes to the planner's risk rule -----------

EPS = 0.05


def spec_for(existence, modes=None, tid=1, **cfg):
    kw = dict(id=tid, existence=existence)
    if modes is not None:
        kw["modes"] = modes
    return sb.track_to_spec(make_track(**kw), 10.0, dict(CFG, export_level=cfg.get("level", "0a")))


def planner_chi(spec):
    """chi of every pseudo-obstacle the planner builds from one spec (ros1_jackalsimulator obstacleCallback)."""
    probs = [m["prob"] for m in spec["modes"]]
    return [sb.chi_from_risk(e) for _, e in sb.kept_modes(probs, EPS)]


def test_tentative_existence_is_the_mode_probability():
    # the tracker exports r (e.g. r_birth 0.3) unchanged; no gate in the adapter
    spec = spec_for(0.3)
    assert spec["modes"][0]["prob"] == pytest.approx(0.3)
    assert sb.kept_modes([0.3], EPS)[0][1] == pytest.approx(EPS / 0.3)


def test_tentative_gets_a_smaller_ellipsoid_than_a_certain_track():
    chi_tent = planner_chi(spec_for(0.3))[0]
    chi_sure = planner_chi(spec_for(1.0))[0]
    assert chi_sure == pytest.approx(-2 * math.log(EPS))
    assert 0.0 < chi_tent < chi_sure


def test_chi_is_continuous_at_the_avoidance_cut_off():
    # single mode: avoided iff r > eps, and chi -> 0 as r -> eps+ (no cliff)
    assert planner_chi(spec_for(EPS)) == []                    # p = eps -> eps_h = 1 -> not avoided
    assert planner_chi(spec_for(0.04)) == []
    chi = [planner_chi(spec_for(r))[0] for r in (0.0501, 0.06, 0.1, 0.3, 0.8, 1.0)]
    assert chi[0] < 0.01
    assert all(b > a for a, b in zip(chi, chi[1:]))             # monotone in existence


def test_tentative_two_modes_cut_off_is_higher():
    # M = 2 equal modes: both avoided iff eps / (2 * r/2) < 1, i.e. again r > eps; but a weak second
    # mode (w = 0.02) with r = 0.5 has p = 0.01 and is dropped while the strong one is kept
    spec = spec_for(0.5, modes=[mode(0.98, [0, 0, 1, 0]), mode(0.02, [0, 3, 1, 0])], level="2b")
    kept = sb.kept_modes([m["prob"] for m in spec["modes"]], EPS)
    assert [h for h, _ in kept] == [0]
    assert kept[0][1] == pytest.approx(EPS / (1 * 0.49))


# ---- slot budget (max_obstacles) -----------------------------------------------

R_SUM = 0.48


def spec_at(x, y, existence=1.0, tid=1, vx=0.0, vy=0.0, modes=None):
    m = modes if modes is not None else [mode(1.0, [x, y, vx, vy])]
    return spec_for(existence, modes=m, tid=tid, level="2b")


def select(specs, budget, robot=(0.0, 0.0), v_max=1.5):
    return sb.select_by_risk(specs, EPS, budget, robot, v_max, 0.2, R_SUM)


def test_selection_keeps_everything_that_fits_without_a_robot_position():
    specs = [spec_at(1, 0, tid=1), spec_at(2, 0, tid=2)]
    kept, dropped, total = sb.select_by_risk(specs, EPS, 12, None, 1.5, 0.2, R_SUM)
    assert [s["id"] for s in kept] == [1, 2] and dropped == 0 and total == 2


def test_selection_counts_pseudo_obstacles_not_tracks():
    two = spec_at(0, 0, tid=1, modes=[mode(0.5, [3, 0, 0, 0]), mode(0.5, [3, 2, 0, 0])])
    assert sb.n_pseudo_obstacles(two, EPS) == 2
    one_dead = spec_at(0, 0, tid=2, existence=0.04)           # r < eps: no slot needed
    assert sb.n_pseudo_obstacles(one_dead, EPS) == 0
    kept, dropped, total = select([two, one_dead, spec_at(5, 5, tid=3)], budget=3)
    assert total == 3 and dropped == 0 and len(kept) == 3


def test_selection_prefers_reachable_over_unreachable_even_if_less_certain():
    # horizon 6 s, v_max 1.5: reach <= 9.5 m. A ped 30 m away cannot be hit even if r = 1;
    # a tentative ped (r = 0.1) at 2 m can.
    far_sure = spec_at(30, 0, existence=1.0, tid=1)
    near_tentative = spec_at(2, 0, existence=0.1, tid=2)
    kept, dropped, total = select([far_sure, near_tentative], budget=1)
    assert [s["id"] for s in kept] == [2] and dropped == 1 and total == 2


def test_selection_weighs_existence_inside_the_reachable_class():
    close_ghost = spec_at(1.0, 0, existence=0.08, tid=1)       # very close but very unlikely
    farther_sure = spec_at(2.5, 0, existence=1.0, tid=2)
    kept, _, _ = select([close_ghost, farther_sure], budget=1)
    assert [s["id"] for s in kept] == [2]
    certain_close = spec_at(1.0, 0, existence=0.9, tid=3)
    kept, _, _ = select([farther_sure, certain_close], budget=1)
    assert [s["id"] for s in kept] == [3]


def test_selection_uses_time_of_approach_not_only_distance():
    # A is 4 m away but walks towards the robot (reaches it at t = 1.6 s); B is 3 m away and walks away
    approaching = spec_at(4.0, 0, tid=1, vx=-2.5)
    receding = spec_at(3.0, 0, tid=2, vx=+1.0)
    kept, _, _ = select([approaching, receding], budget=1)
    assert [s["id"] for s in kept] == [1]


def test_selection_is_deterministic_and_never_splits_a_track():
    a = spec_at(3, 0, tid=5)
    b = spec_at(0, 3, tid=4)        # same distance, same key: lower id wins
    kept, _, _ = select([a, b], budget=1)
    assert [s["id"] for s in kept] == [4]
    two = spec_at(0, 0, tid=1, modes=[mode(0.5, [1, 0, 0, 0]), mode(0.5, [1, 1, 0, 0])])
    single = spec_at(5, 0, tid=2)
    kept, dropped, _ = select([two, single], budget=2)      # `two` (more urgent) takes both slots
    assert [s["id"] for s in kept] == [1] and dropped == 1
    kept, dropped, _ = select([single, two], budget=1)      # `two` does not fit, the single track is taken
    assert [s["id"] for s in kept] == [2] and dropped == 1


def test_selection_fills_exactly_the_budget_with_the_most_urgent():
    specs = [spec_at(1.0 + 0.5 * i, 0.0, tid=i) for i in range(20)]
    kept, dropped, total = select(specs, budget=12)
    assert total == 20 and dropped == 8
    assert sorted(s["id"] for s in kept) == list(range(12))


# ---- selection rules (param ~selection): topk_nearest vs risk -------------------------------

def pick(specs, budget, selection, robot=(0.0, 0.0)):
    kept, dropped, total = sb.select_tracks(specs, EPS, budget, robot, 1.5, 0.2, R_SUM, selection)
    return [s["id"] for s in kept], dropped, total


def test_unknown_selection_is_rejected():
    with pytest.raises(ValueError):
        pick([spec_at(1, 0, tid=1), spec_at(2, 0, tid=2)], 1, "distance_over_p")


def test_both_rules_keep_everything_that_fits():
    specs = [spec_at(1, 0, tid=1), spec_at(2, 0, tid=2)]
    for rule in sb.SELECTIONS:
        kept, dropped, total = sb.select_tracks(specs, EPS, 12, None, 1.5, 0.2, R_SUM, rule)
        assert [s["id"] for s in kept] == [1, 2] and dropped == 0 and total == 2


def test_topk_nearest_keeps_the_nearest_whole_tracks_and_ignores_existence():
    ghost = spec_at(1.0, 0, existence=0.08, tid=1)
    far_sure = spec_at(6.0, 0, existence=1.0, tid=2)
    mid = spec_at(3.0, 0, existence=1.0, tid=3)
    ids, dropped, total = pick([far_sure, mid, ghost], 2, "topk_nearest")
    assert sorted(ids) == [1, 3] and dropped == 1 and total == 3
    two = spec_at(0, 0, tid=4, modes=[mode(0.5, [0.5, 0, 0, 0]), mode(0.5, [0.5, 1, 0, 0])])
    ids, dropped, _ = pick([two, mid], 1, "topk_nearest")      # nearest track needs 2 slots: skipped, next one fits
    assert ids == [3] and dropped == 1


def test_topk_nearest_is_deterministic_on_ties():
    a, b = spec_at(3, 0, tid=5), spec_at(0, 3, tid=4)
    assert pick([a, b], 1, "topk_nearest")[0] == [4]


def test_risk_near_low_existence_mode_outranks_far_certain_pedestrians():
    # The Part B key (q / p, q = min_k d_k / (v_max t_k + r_sum)) would have ranked the ghost
    # 0.21 / 0.1 = 2.1 behind the certain pedestrians at q = 0.84 -> 0.84.  The risk key must not.
    ghost = spec_at(2.0, 0, existence=0.1, tid=1)
    far_sure = [spec_at(8.0, 0.5 * i, existence=1.0, tid=10 + i) for i in range(3)]
    ids, dropped, total = pick(far_sure + [ghost], 1, "risk")
    assert ids == [1] and dropped == 3 and total == 4
    # ... while topk_nearest keeps the ghost too (it is nearest), so the rules agree here ...
    assert pick(far_sure + [ghost], 1, "topk_nearest")[0] == [1]
    # ... and differ when the ghost is farther: the nearest-first rule takes the certain pedestrian that is
    # closer, the risk rule the certain pedestrian as well (p = 1 vs 0.1 at similar range)
    ghost_far = spec_at(7.5, 0, existence=0.1, tid=2)
    near_sure = spec_at(3.0, 0, existence=1.0, tid=3)
    assert pick([ghost_far, near_sure], 1, "risk")[0] == [3]


def test_risk_certain_pedestrian_beats_a_ghost_at_similar_range():
    ghost = spec_at(2.0, 0, existence=0.1, tid=1)
    sure = spec_at(2.5, 0, existence=1.0, tid=2)
    assert pick([ghost, sure], 1, "risk")[0] == [2]
    assert pick([ghost, sure], 1, "topk_nearest")[0] == [1]       # distance only: the ghost wins


def test_risk_unreachable_track_ranks_last_even_if_certain():
    # horizon 6 s, v_max 1.5 -> reach <= 9 m (+ r_sum); a certain pedestrian 30 m away cannot collide
    far_sure = spec_at(30, 0, existence=1.0, tid=1)
    near_ghost = spec_at(2, 0, existence=0.1, tid=2)
    assert sb.track_risk(far_sure, EPS, (0, 0), 1.5, 0.2, R_SUM) == 0.0
    assert pick([far_sure, near_ghost], 1, "risk")[0] == [2]


def test_risk_uses_time_of_approach():
    approaching = spec_at(4.0, 0, tid=1, vx=-2.5)    # at the robot after 1.6 s
    receding = spec_at(3.0, 0, tid=2, vx=+1.0)
    assert pick([approaching, receding], 1, "risk")[0] == [1]


def test_disc_overlap_fraction_limits():
    assert sb.disc_overlap_fraction(1.0, 0.5, 2.0) == 0.0                       # disjoint
    assert sb.disc_overlap_fraction(1.0, 0.5, 0.2) == pytest.approx(0.25)       # obstacle disc inside reach disc
    assert sb.disc_overlap_fraction(0.1, 0.5, 0.2) == pytest.approx(1.0)        # reach disc inside obstacle disc
    # symmetric half-overlap check against a Monte Carlo estimate
    rng = np.random.default_rng(0)
    pts = rng.uniform(-1.0, 1.0, size=(200000, 2))
    inside = (np.hypot(pts[:, 0], pts[:, 1]) <= 1.0)
    hit = inside & (np.hypot(pts[:, 0] - 1.0, pts[:, 1]) <= 0.5)
    assert sb.disc_overlap_fraction(1.0, 0.5, 1.0) == pytest.approx(hit.sum() / inside.sum(), abs=0.01)


# ---- staleness / gate -----------------------------------------------------

def test_perception_staleness():
    assert sb.perception_age(5.0, None) == float("inf")
    assert not sb.perception_ok(5.0, None, 0.5)
    assert sb.perception_ok(5.0, 4.6, 0.5)
    assert sb.perception_ok(5.0, 4.5, 0.5)          # boundary: not yet dead
    assert not sb.perception_ok(5.0, 4.49, 0.5)


def test_gate_rule():
    assert not sb.gate_open(1.0, None, None, 0.5)       # nothing received
    assert not sb.gate_open(1.0, True, None, 0.5)
    assert sb.gate_open(1.0, True, 0.8, 0.5)
    assert not sb.gate_open(1.0, False, 0.9, 0.5)       # explicit False
    assert not sb.gate_open(2.0, True, 0.8, 0.5)        # heartbeat itself stale


# ---- export variant (existence evaluation) ---------------------------------

def test_export_variant_existence_keeps_tentative_with_r():
    assert sb.export_existence("existence", 0, 0.37) == pytest.approx(0.37)   # TENTATIVE exported with its r
    assert sb.export_existence("existence", 1, 0.99) == pytest.approx(0.99)
    assert sb.export_existence("existence", 2, 0.6) == pytest.approx(0.6)     # COASTING
    assert sb.export_existence("existence", 0, 0.0) is None                   # no mass
    assert sb.export_existence("existence", 1, float("nan")) is None


def test_export_variant_confirmed_drops_tentative_and_uses_r_one():
    assert sb.export_existence("confirmed", 0, 0.79) is None                  # tentative: not exported
    assert sb.export_existence("confirmed", 1, 0.85) == 1.0                   # r treated as 1
    assert sb.export_existence("confirmed", 2, 0.5) == 1.0                    # coasting counts as confirmed
    with pytest.raises(ValueError):
        sb.export_existence("bogus", 1, 1.0)


# ---- export level det (GT / DODT / FAPP front ends: no uncertainty) -----------

def _det_track(x=(1.0, 2.0, 0.6, -0.8), t_state=10.0, existence=1.0, radius=0.3):
    return sb.TrackIn(id=7, existence=existence, radius=radius, z=0.9, t_state=t_state,
                      modes=[sb.Mode(1.0, np.array(x, dtype=float), np.zeros((4, 4)))])


DET_CFG = dict(export_level="det", N=30, dt=0.2, sigma_a=0.15, kappa=1.0, r_robot=0.25, min_axis=0.01)


def test_det_is_a_known_level():
    assert "det" in sb.EXPORT_LEVELS


def test_det_semiaxes_exactly_zero_and_prob_one():
    spec = sb.track_to_spec(_det_track(existence=0.37), now=10.1, cfg=DET_CFG)
    assert len(spec["modes"]) == 1
    m = spec["modes"][0]
    assert m["prob"] == 1.0                                   # existence is not applied for det
    assert len(m["steps"]) == 30
    assert all(s[3] == 0.0 and s[4] == 0.0 for s in m["steps"])   # exactly 0, not the min_axis floor (planner tests == 0.)


def test_det_path_is_constant_velocity_from_the_state_propagated_to_now():
    t_state, now, dt = 10.0, 10.13, 0.2
    spec = sb.track_to_spec(_det_track(t_state=t_state), now=now, cfg=DET_CFG)
    for k, (px, py, yaw, _, _) in enumerate(spec["modes"][0]["steps"]):
        tau = now + (k + 1) * dt - t_state
        assert px == pytest.approx(1.0 + 0.6 * tau) and py == pytest.approx(2.0 - 0.8 * tau)
        assert yaw == pytest.approx(math.atan2(-0.8, 0.6))
    # pos / heading are the state at now
    assert spec["pos"] == pytest.approx((1.0 + 0.6 * (now - t_state), 2.0 - 0.8 * (now - t_state)))
    assert spec["heading"] == pytest.approx(math.atan2(-0.8, 0.6))


def test_det_standing_track_has_yaw_zero_and_stays_put():
    spec = sb.track_to_spec(_det_track(x=(3.0, 4.0, 0.0, 0.0)), now=10.0, cfg=DET_CFG)
    assert all(s[0] == 3.0 and s[1] == 4.0 and s[2] == 0.0 for s in spec["modes"][0]["steps"])


def test_det_ignores_the_state_covariance_and_sigma_a():
    t = _det_track()
    t.modes[0].P = np.diag([1.0, 1.0, 2.0, 2.0])
    a = sb.track_to_spec(t, now=10.2, cfg=DET_CFG)
    b = sb.track_to_spec(t, now=10.2, cfg=dict(DET_CFG, sigma_a=5.0, min_axis=0.5))
    assert a == b and all(s[3] == 0.0 for s in a["modes"][0]["steps"])


def test_det_takes_the_best_mode_only():
    t = _det_track()
    t.modes = [sb.Mode(0.3, np.array([0.0, 0.0, 1.0, 0.0]), np.eye(4)),
               sb.Mode(0.7, np.array([5.0, 5.0, 0.0, 1.0]), np.eye(4))]
    spec = sb.track_to_spec(t, now=10.0, cfg=DET_CFG)
    assert len(spec["modes"]) == 1 and spec["pos"] == pytest.approx((5.0, 5.0))


def test_det_counts_one_slot_per_track():
    specs = [sb.track_to_spec(_det_track(x=(float(i), 0.0, 0.0, 0.0)), now=10.0, cfg=DET_CFG) for i in range(5)]
    assert sb.sum_pseudo_obstacles(specs, eps=0.05) == 5
    kept, dropped, total = sb.select_tracks(specs, 0.05, 3, (0.0, 0.0), 1.5, 0.2, 0.55, "topk_nearest")
    assert (len(kept), dropped, total) == (3, 2, 5)
    assert [s["pos"][0] for s in kept] == [0.0, 1.0, 2.0]


def test_non_det_levels_are_unchanged_by_the_det_branch():
    t = sb.TrackIn(id=1, existence=0.8, radius=0.3, z=0.9, t_state=10.0, modes=[mode(1.0, [1, 2, 0.5, 0.0])])
    spec = sb.track_to_spec(t, now=10.1, cfg=dict(DET_CFG, export_level="0a"))
    assert spec["modes"][0]["prob"] == pytest.approx(0.8)
    assert all(s[3] > 0.0 for s in spec["modes"][0]["steps"])


# ---- per-obstacle radius (ObstacleGMM.radius <- ScotTrack.radius) ---------------

@pytest.mark.parametrize("level", ["0a", "1b", "2a", "det"])
def test_spec_carries_the_track_radius_at_every_export_level(level):
    spec = sb.track_to_spec(make_track(radius=0.47), now=10.1, cfg=dict(CFG, export_level=level))
    assert spec["radius"] == pytest.approx(0.47)


@pytest.mark.parametrize("bad", [0.0, -0.1, float("nan"), float("inf")])
def test_spec_radius_unknown_or_invalid_is_zero_so_the_planner_uses_its_config(bad):
    spec = sb.track_to_spec(make_track(radius=bad), now=10.1, cfg=CFG)
    assert spec["radius"] == 0.0
