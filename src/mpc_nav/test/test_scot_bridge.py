import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import scot_bridge as sb  # noqa: E402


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



# ---- deterministic export: N poses, latency compensation -----------------------

CFG = dict(N=30, dt=0.2)


def make_track(**kw):
    d = dict(id=3, radius=0.3, z=0.9, t_state=10.0,
             modes=[mode(1.0, [1.0, 2.0, 0.5, 0.0])])
    d.update(kw)
    return sb.TrackIn(**d)


def test_n_poses_not_n_minus_one():
    spec = sb.track_to_spec(make_track(), 10.0, CFG)
    assert len(spec["modes"]) == 1 and len(spec["modes"][0]["steps"]) == CFG["N"] == 30
    spec = sb.track_to_spec(make_track(), 10.0, dict(CFG, N=7))
    assert len(spec["modes"][0]["steps"]) == 7


def test_latency_compensation_and_step_spacing():
    spec = sb.track_to_spec(make_track(), 10.3, CFG)
    steps = spec["modes"][0]["steps"]
    # state is 0.3 s old; step k is at now + (k+1)*dt (solver stage k+1)
    assert steps[0][0] == pytest.approx(1.0 + 0.5 * (0.3 + 0.2))
    assert steps[5][0] == pytest.approx(1.0 + 0.5 * (0.3 + 6 * 0.2))
    # obstacle pose = the state at 'now' (0.3 s old state)
    assert spec["pos"][0] == pytest.approx(1.0 + 0.5 * 0.3)
    assert spec["heading"] == pytest.approx(0.0)
    assert spec["modes"][0]["prob"] == 1.0


def test_state_in_future_is_not_propagated_backwards():
    spec = sb.track_to_spec(make_track(), 9.0, CFG)  # now < t_state
    assert spec["pos"] == pytest.approx((1.0, 2.0))
    # steps never use a negative interval: step 0 is at now + dt = 9.2 < t_state = 10.0
    assert spec["modes"][0]["steps"][0][0] == pytest.approx(1.0)


def test_unusable_track_gives_no_spec():
    assert sb.track_to_spec(make_track(modes=[]), 10.0, CFG) is None
    bad = mode(1.0, [float("nan"), 0, 0, 0])
    assert sb.track_to_spec(make_track(modes=[bad]), 10.0, CFG) is None
    bad_P = mode(1.0, [0, 0, 0, 0], np.full((4, 4), np.nan))     # a non-finite covariance still drops the mode
    assert sb.track_to_spec(make_track(modes=[bad_P]), 10.0, CFG) is None


def test_det_semiaxes_exactly_zero_and_prob_one():
    spec = sb.track_to_spec(make_track(modes=[mode(1.0, (1.0, 2.0, 0.6, -0.8))]), now=10.1, cfg=CFG)
    assert len(spec["modes"]) == 1
    m = spec["modes"][0]
    assert m["prob"] == 1.0
    assert len(m["steps"]) == 30
    assert all(s[3] == 0.0 and s[4] == 0.0 for s in m["steps"])   # exactly 0 (the planner tests == 0.)


def test_det_path_is_constant_velocity_from_the_state_propagated_to_now():
    t_state, now, dt = 10.0, 10.13, 0.2
    spec = sb.track_to_spec(make_track(modes=[mode(1.0, (1.0, 2.0, 0.6, -0.8))]), now=now, cfg=CFG)
    for k, (px, py, yaw, _, _) in enumerate(spec["modes"][0]["steps"]):
        tau = now + (k + 1) * dt - t_state
        assert px == pytest.approx(1.0 + 0.6 * tau) and py == pytest.approx(2.0 - 0.8 * tau)
        assert yaw == pytest.approx(math.atan2(-0.8, 0.6))
    assert spec["pos"] == pytest.approx((1.0 + 0.6 * (now - t_state), 2.0 - 0.8 * (now - t_state)))
    assert spec["heading"] == pytest.approx(math.atan2(-0.8, 0.6))


def test_det_standing_track_has_yaw_zero_and_stays_put():
    spec = sb.track_to_spec(make_track(modes=[mode(1.0, (3.0, 4.0, 0.0, 0.0))]), now=10.0, cfg=CFG)
    assert all(s[0] == 3.0 and s[1] == 4.0 and s[2] == 0.0 for s in spec["modes"][0]["steps"])


def test_det_ignores_the_state_covariance():
    a = make_track(modes=[mode(1.0, (1.0, 2.0, 0.6, -0.8), np.diag([1.0, 1.0, 2.0, 2.0]))])
    b = make_track(modes=[mode(1.0, (1.0, 2.0, 0.6, -0.8), np.zeros((4, 4)))])
    assert sb.track_to_spec(a, 10.2, CFG) == sb.track_to_spec(b, 10.2, CFG)


def test_det_takes_the_best_mode_only():
    t = make_track(modes=[mode(0.3, [0.0, 0.0, 1.0, 0.0]), mode(0.7, [5.0, 5.0, 0.0, 1.0])])
    spec = sb.track_to_spec(t, now=10.0, cfg=CFG)
    assert len(spec["modes"]) == 1 and spec["pos"] == pytest.approx((5.0, 5.0))
    # ties and non-positive weights: the first mode
    t = make_track(modes=[mode(0.5, [1.0, 0, 0, 0]), mode(0.5, [2.0, 0, 0, 0])])
    assert sb.track_to_spec(t, 10.0, CFG)["pos"][0] == 1.0
    t = make_track(modes=[mode(-1.0, [1.0, 0, 0, 0]), mode(0.0, [2.0, 0, 0, 0])])
    assert sb.track_to_spec(t, 10.0, CFG)["pos"][0] == 1.0


def test_det_counts_one_slot_per_track():
    specs = [sb.track_to_spec(make_track(id=i, modes=[mode(1.0, (float(i), 0.0, 0.0, 0.0))]), now=10.0, cfg=CFG)
             for i in range(5)]
    assert sb.sum_pseudo_obstacles(specs, eps=0.05) == 5
    kept, dropped, total = sb.select_tracks(specs, 0.05, 3, (0.0, 0.0))
    assert (len(kept), dropped, total) == (3, 2, 5)
    assert [s["pos"][0] for s in kept] == [0.0, 1.0, 2.0]


# ---- per-obstacle radius (ObstacleGMM.radius <- ScotTrack.radius) ---------------

def test_spec_carries_the_track_radius():
    spec = sb.track_to_spec(make_track(radius=0.47), now=10.1, cfg=CFG)
    assert spec["radius"] == pytest.approx(0.47)


@pytest.mark.parametrize("bad", [0.0, -0.1, float("nan"), float("inf")])
def test_spec_radius_unknown_or_invalid_is_zero_so_the_planner_uses_its_config(bad):
    spec = sb.track_to_spec(make_track(radius=bad), now=10.1, cfg=CFG)
    assert spec["radius"] == 0.0


# ---- slot budget (max_obstacles) -----------------------------------------------
# The export always yields one mode of probability 1 per track.  The selection is generic in the number
# of modes and their probability, so these tests build the specs directly (prob = the probability a spec's mode carries).

EPS = 0.05


def spec_at(x, y, existence=1.0, tid=1, vx=0.0, vy=0.0, modes=None):
    """A track spec with the given modes [(prob, [x, y, vx, vy])] (default one mode of probability `existence`)."""
    ms = modes if modes is not None else [(existence, [x, y, vx, vy])]
    return {"id": tid, "z": 0.9, "pos": (float(ms[0][1][0]), float(ms[0][1][1])), "heading": 0.0, "radius": 0.3,
            "modes": [{"prob": p, "steps": sb.mode_steps(mode(1.0, st), 10.0, 10.0, 30, 0.2)} for p, st in ms]}


def pick(specs, budget, robot=(0.0, 0.0)):
    kept, dropped, total = sb.select_tracks(specs, EPS, budget, robot)
    return [s["id"] for s in kept], dropped, total


def test_selection_keeps_everything_that_fits_without_a_robot_position():
    specs = [spec_at(1, 0, tid=1), spec_at(2, 0, tid=2)]
    kept, dropped, total = sb.select_tracks(specs, EPS, 12, None)
    assert [s["id"] for s in kept] == [1, 2] and dropped == 0 and total == 2


def test_selection_counts_pseudo_obstacles_not_tracks():
    two = spec_at(0, 0, tid=1, modes=[(0.5, [3, 0, 0, 0]), (0.5, [3, 2, 0, 0])])
    assert sb.n_pseudo_obstacles(two, EPS) == 2
    one_dead = spec_at(0, 0, tid=2, existence=0.04)           # r < eps: no slot needed
    assert sb.n_pseudo_obstacles(one_dead, EPS) == 0
    ids, dropped, total = pick([two, one_dead, spec_at(5, 5, tid=3)], 3)
    assert total == 3 and dropped == 0 and len(ids) == 3


def test_selection_keeps_the_nearest_whole_tracks_and_ignores_existence():
    ghost = spec_at(1.0, 0, existence=0.08, tid=1)
    far_sure = spec_at(6.0, 0, existence=1.0, tid=2)
    mid = spec_at(3.0, 0, existence=1.0, tid=3)
    ids, dropped, total = pick([far_sure, mid, ghost], 2)
    assert sorted(ids) == [1, 3] and dropped == 1 and total == 3
    two = spec_at(0, 0, tid=4, modes=[(0.5, [0.5, 0, 0, 0]), (0.5, [0.5, 1, 0, 0])])
    ids, dropped, _ = pick([two, mid], 1)      # nearest track needs 2 slots: skipped, next one fits
    assert ids == [3] and dropped == 1


def test_selection_is_deterministic_on_ties():
    a, b = spec_at(3, 0, tid=5), spec_at(0, 3, tid=4)
    assert pick([a, b], 1)[0] == [4]


def test_selection_fills_exactly_the_budget_with_the_nearest():
    specs = [spec_at(1.0 + 0.5 * i, 0.0, tid=i) for i in range(20)]
    ids, dropped, total = pick(specs, 12)
    assert total == 20 and dropped == 8
    assert sorted(ids) == list(range(12))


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


