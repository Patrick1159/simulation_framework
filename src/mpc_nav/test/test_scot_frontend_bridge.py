import math
import os
import sys
from types import SimpleNamespace as NS

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import scot_frontend_bridge as b  # noqa: E402


def detail(conf=1.0, dims=(0.5, 1.7, 0.3), pos=(1.0, 2.0, 0.9), vel=(0.1, -0.2, 0.0), s=(0.01, 0.02, 0.3, 0.4), tid=7, t=5.0):
    v3 = lambda a: NS(x=a[0], y=a[1], z=a[2])
    return NS(tracker_id=tid, position=v3(pos), velocity=v3(vel), box_dimensions=v3(dims), last_update_time=t, age=0.0, confidence=conf,
              sigma2_xx=s[0], sigma2_yy=s[1], sigma2_vxvx=s[2], sigma2_vyvy=s[3])


def test_fields_confirmed():
    f = b.detail_to_fields(detail())
    assert f["id"] == 7 and f["status"] == b.STATUS_CONFIRMED and f["mover"] and f["existence"] == 1.0
    assert f["radius"] == pytest.approx(0.2915, abs=1e-4) and f["height"] == pytest.approx(1.7) and f["z"] == pytest.approx(0.9)
    assert f["x"] == [1.0, 2.0, 0.1, -0.2] and f["last_update"] == 5.0
    assert [f["P"][i] for i in (0, 5, 10, 15)] == [0.01, 0.02, 0.3, 0.4] and sum(f["P"]) == pytest.approx(0.73)


def test_candidate_is_tentative():
    assert b.detail_to_fields(detail(conf=0.5))["status"] == b.STATUS_TENTATIVE


def test_radius_is_the_enclosing_circle_of_the_horizontal_extents_x_and_z():
    assert b.detail_to_fields(detail(dims=(0.3, 1.8, 0.4)))["radius"] == pytest.approx(0.25)   # half the diagonal of 0.3 x 0.4 = 0.5 / 2
    assert b.detail_to_fields(detail(dims=(0.6, 1.8, 0.0)))["radius"] == pytest.approx(0.3)    # no depth extent: half the width
    assert b.detail_to_fields(detail(dims=(0.2, 3.0, 0.2)))["radius"] == pytest.approx(0.1 * math.sqrt(2))   # tall thin: height is ignored


def test_nonfinite_values_are_sanitised():
    f = b.detail_to_fields(detail(dims=(float("nan"), 1.0, 0.3), s=(float("nan"), -1.0, 0.0, 0.1)))
    assert f["radius"] == 0.0 and f["P"][0] == 0.0 and f["P"][5] == 0.0 and f["P"][15] == 0.1


def test_mask_radius_used_when_positive_else_box_fallback():
    d = detail(dims=(0.5, 1.7, 0.3)); rb = 0.5 * math.hypot(0.5, 0.3)   # box radius 0.2915
    assert not hasattr(d, "radius") and b.detail_to_fields(d)["radius"] == pytest.approx(rb)   # a message without the field: the box value
    for r, want in ((0.0, rb), (-0.1, rb), (float("nan"), rb), (0.31, 0.31), (0.12, 0.12)):
        d.radius = r
        assert b.detail_to_fields(d)["radius"] == pytest.approx(want), r
    d.radius = 0.31                                       # the mask radius does not touch anything else
    f = b.detail_to_fields(d)
    assert f["height"] == pytest.approx(1.7) and f["x"] == [1.0, 2.0, 0.1, -0.2] and f["status"] == b.STATUS_CONFIRMED


def fields(tid=1, pos=(1.0, 2.0, 0.9), vel=(0.5, -0.25, 0.1), t_stamp=10.0, last_update=None):
    """detail_to_fields of a detail whose message stamp is t_stamp (last_update defaults to the stamp)."""
    return b.detail_to_fields(detail(tid=tid, pos=pos, vel=vel, t=t_stamp if last_update is None else last_update))


def by_id(tracks):
    return {t["id"]: t for t in tracks}


def test_vz_is_carried():
    assert fields(vel=(0.1, 0.2, 0.3))["vz"] == pytest.approx(0.3)


def test_empty_input_gives_empty_output():
    h = b.TrackHold(coast_s=1.0)
    assert h.heartbeat(5.0) == []                       # nothing received yet
    assert h.on_details(10.0, [], 10.0)                       # front end reports an empty set
    assert h.heartbeat(10.1) == [] and h.stats["empty_heartbeats"] == 2


def test_late_message_is_forwarded_and_predicted_to_now():
    """Latency 0.6 s (> the old hold_s 0.25 s): the tracks are not dropped, they are predicted to the output time."""
    h = b.TrackHold(coast_s=1.0)
    assert h.on_details(10.0, [fields(t_stamp=10.0)], 10.6)
    out = h.heartbeat(10.6)                             # message arrives 0.6 s after its stamp
    assert len(out) == 1
    x = out[0]["x"]
    assert x[0] == pytest.approx(1.0 + 0.5 * 0.6) and x[1] == pytest.approx(2.0 - 0.25 * 0.6)
    assert x[2] == 0.5 and x[3] == -0.25               # velocity unchanged
    assert out[0]["z"] == pytest.approx(0.9 + 0.1 * 0.6)   # vertical component as published
    assert h.stats["stale_details"] == 0 and h.stats["empty_heartbeats"] == 0


def test_heartbeat_between_messages_carries_predicted_positions():
    h = b.TrackHold(coast_s=1.0)
    h.on_details(10.0, [fields(t_stamp=10.0)], 10.0)
    for t_now in (10.033, 10.1, 10.25, 10.4, 10.7):
        out = h.heartbeat(t_now)
        assert len(out) == 1
        dt = t_now - 10.0
        assert out[0]["x"][0] == pytest.approx(1.0 + 0.5 * dt) and out[0]["x"][1] == pytest.approx(2.0 - 0.25 * dt)
    assert h.stats["empty_heartbeats"] == 0


def test_no_prediction_backwards_in_time():
    h = b.TrackHold()
    h.on_details(10.0, [fields(t_stamp=10.0)], 10.0)
    assert h.heartbeat(9.9)[0]["x"][:2] == pytest.approx([1.0, 2.0])   # t_now < stamp: no negative dt


def test_position_variance_grows_with_age():
    h = b.TrackHold()
    h.on_details(10.0, [fields(t_stamp=10.0)], 10.0)
    P = h.heartbeat(10.5)[0]["P"]
    assert P[0] == pytest.approx(0.01 + 0.25 * 0.3) and P[5] == pytest.approx(0.02 + 0.25 * 0.4)
    assert P[10] == pytest.approx(0.3) and P[15] == pytest.approx(0.4)


def test_newer_message_replaces_held_state():
    h = b.TrackHold()
    h.on_details(10.0, [fields(tid=1, t_stamp=10.0), fields(tid=2, pos=(5.0, 5.0, 0.9), t_stamp=10.0)], 10.0)
    assert h.on_details(10.2, [fields(tid=1, pos=(3.0, 3.0, 0.9), vel=(0.0, 0.0, 0.0), t_stamp=10.2)], 10.2)
    out = by_id(h.heartbeat(10.4))
    assert set(out) == {1}                              # track 2 is gone with the replaced set
    assert out[1]["x"][:2] == pytest.approx([3.0, 3.0])  # new state, zero velocity: no drift


def test_older_late_message_does_not_overwrite_newer_state():
    h = b.TrackHold()
    assert h.on_details(10.2, [fields(pos=(3.0, 3.0, 0.9), vel=(0.0, 0.0, 0.0), t_stamp=10.2)], 10.2)
    assert not h.on_details(10.0, [fields(pos=(1.0, 2.0, 0.9), t_stamp=10.0)], 10.0)   # stamp older than the held one
    assert not h.on_details(10.2, [fields(pos=(9.0, 9.0, 0.9), t_stamp=10.2)], 10.2)   # duplicate stamp
    assert h.stats["stale_details"] == 2
    assert h.heartbeat(10.5)[0]["x"][:2] == pytest.approx([3.0, 3.0])


def test_track_removed_only_after_its_coast_limit():
    h = b.TrackHold(coast_s=1.0)
    h.on_details(10.0, [fields(tid=1, t_stamp=10.0)], 10.0)
    assert len(h.heartbeat(10.99)) == 1                 # 0.99 s unobserved: still there
    assert len(h.heartbeat(11.0)) == 1                  # exactly at the limit: kept
    assert h.heartbeat(11.01) == []                     # beyond: dropped
    assert h.stats["coast_dropped"] == 1 and h.heartbeat(11.02) == []   # and stays dropped


def test_coast_limit_is_per_track_from_its_own_last_update():
    h = b.TrackHold(coast_s=1.0)
    # track 1 was last observed at 9.5 (0.5 s before the message stamp), track 2 at the stamp
    h.on_details(10.0, [fields(tid=1, t_stamp=10.0, last_update=9.5), fields(tid=2, t_stamp=10.0)], 10.0)
    assert set(by_id(h.heartbeat(10.4))) == {1, 2}
    assert set(by_id(h.heartbeat(10.6))) == {2}         # track 1: 1.1 s since its own update; track 2: 0.6 s
    assert h.heartbeat(11.1) == []


def test_last_update_after_message_stamp_or_nan_falls_back_to_stamp():
    h = b.TrackHold(coast_s=1.0)
    h.on_details(10.0, [fields(tid=1, t_stamp=10.0, last_update=float("nan")), fields(tid=2, t_stamp=10.0, last_update=12.0)], 10.0)
    assert set(by_id(h.heartbeat(10.5))) == {1, 2}
    assert h.heartbeat(11.1) == []                      # both aged from the message stamp


def test_output_sorted_by_id_and_input_not_mutated():
    h = b.TrackHold()
    f3, f1 = fields(tid=3), fields(tid=1)
    h.on_details(10.0, [f3, f1], 10.0)
    out = h.heartbeat(10.5)
    assert [t["id"] for t in out] == [1, 3]
    assert f1["x"][0] == 1.0 and f3["x"][0] == 1.0       # caller's dicts untouched
    assert h.heartbeat(10.5)[0]["x"][0] == pytest.approx(1.25)   # repeated heartbeat does not accumulate prediction


def test_funnel_scenario_no_empty_heartbeat_while_tracks_exist():
    """Calibration-funnel failure mode: details at 0.5 s latency, depth frames every 33 ms. Old rule: empty heartbeats for frames without a
    message within 0.25 s. New rule: once a message was held, no output is empty until the coast limit."""
    h = b.TrackHold(coast_s=1.0)
    empties, t = 0, 0.0
    arrivals = {k: 0.5 + 0.2 * k for k in range(10)}     # message k describes stamp 0.2 k and arrives 0.5 s later
    pending = sorted((arr, 0.2 * k) for k, arr in arrivals.items())
    while t < 2.0:
        while pending and pending[0][0] <= t:
            arr, st = pending.pop(0)
            h.on_details(st, [fields(t_stamp=st, pos=(st, 0.0, 0.9), vel=(1.0, 0.0, 0.0))], arr)
        out = h.heartbeat(t)
        if t >= 0.5:
            empties += 1 if not out else 0
            assert out[0]["x"][0] == pytest.approx(h.stamp + (t - h.stamp) * 1.0 + 0.0)   # x(t) = x_stamp + v (t - stamp) = t
        t += 0.033
    assert empties == 0


def test_delivery_delay_is_not_charged_to_the_coast():
    """Bridge fix 2026-11-25: stamp 10.0, last_update 10.0, delivered 1.5 s late (t_recv 11.5): kept at t_recv, predicted by 1.5 s."""
    h = b.TrackHold(coast_s=1.0)
    assert h.on_details(10.0, [fields(t_stamp=10.0)], 11.5)
    out = h.tracks_at(11.5)
    assert len(out) == 1 and h.stats["coast_dropped"] == 0
    assert out[0]["x"][0] == pytest.approx(1.0 + 0.5 * 1.5) and out[0]["x"][1] == pytest.approx(2.0 - 0.25 * 1.5)


def test_stalled_bridge_drops_after_coast_from_receipt():
    h = b.TrackHold(coast_s=1.0)
    h.on_details(10.0, [fields(t_stamp=10.0)], 11.5)
    assert len(h.tracks_at(11.5 + 0.99)) == 1
    assert h.tracks_at(11.5 + 1.01) == []
    assert h.stats["coast_dropped"] == 1


def test_coasting_track_ages_from_production_plus_hold():
    """a_prod = 0.8 s (last_update 9.2 at stamp 10.0): 0.2 s of hold budget left."""
    h = b.TrackHold(coast_s=1.0)
    h.on_details(10.0, [fields(t_stamp=10.0, last_update=9.2)], 11.0)
    assert h.tracks_at(11.0 + 0.25) == [] and h.stats["coast_dropped"] == 1
    h2 = b.TrackHold(coast_s=1.0)
    h2.on_details(10.0, [fields(t_stamp=10.0, last_update=9.2)], 11.0)
    assert len(h2.tracks_at(11.0 + 0.15)) == 1


def test_newer_message_resets_t_recv():
    h = b.TrackHold(coast_s=1.0)
    h.on_details(10.0, [fields(t_stamp=10.0)], 10.5)
    assert len(h.tracks_at(11.4)) == 1                  # held 0.9 s
    assert h.on_details(10.1, [fields(t_stamp=10.1)], 11.4)
    assert len(h.tracks_at(12.3)) == 1                  # held 0.9 s from the new receipt (would be 1.8 s from the old one)
    assert h.tracks_at(12.5) == []
    # a rejected older message does not reset t_recv
    h3 = b.TrackHold(coast_s=1.0)
    h3.on_details(10.2, [fields(t_stamp=10.2)], 10.5)
    assert not h3.on_details(10.0, [fields(t_stamp=10.0)], 11.4)
    assert h3.tracks_at(11.6) == []
