"""diag_gtfilter (scot_bridge.gt_filter_specs, GtBuffer): DIAGNOSTIC ground-truth slot filter of the adapter. ROS-free."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import scot_bridge as sb  # noqa: E402

CFG = dict(export_level="det", N=30, dt=0.2, sigma_a=0.15, kappa=1.0, r_robot=0.25, min_axis=0.01)


def spec_at(i, x, y, vx=0.0, vy=0.0, now=10.0, radius=0.25):
    """A real exported slot (track_to_spec, level det) of a track whose state refers to `now`."""
    tr = sb.TrackIn(id=i, existence=1.0, radius=radius, z=0.9, t_state=now,
                    modes=[sb.Mode(1.0, np.array([x, y, vx, vy], float), np.zeros((4, 4)))])
    s = sb.track_to_spec(tr, now, CFG)
    assert s is not None
    return s


def ids(specs):
    return [s["id"] for s in specs]


def test_keeps_only_slots_within_one_metre_of_a_gt_pedestrian():
    specs = [spec_at(1, 0.0, 0.0), spec_at(2, 5.0, 5.0), spec_at(3, 10.0, 0.0), spec_at(4, 0.0, -0.9)]
    kept, n_removed = sb.gt_filter_specs(specs, [(0.0, 0.0), (10.3, 0.4)])
    assert ids(kept) == [1, 3, 4] and n_removed == 1
    assert all(k is s for k, s in zip(kept, [specs[0], specs[2], specs[3]]))   # same objects, order kept, nothing rewritten


def test_radius_boundary_is_inclusive_at_one_metre():
    kept, n = sb.gt_filter_specs([spec_at(1, 1.0, 0.0), spec_at(2, 1.0001, 0.0)], [(0.0, 0.0)], radius=1.0)
    assert ids(kept) == [1] and n == 1
    assert sb.GTFILTER_RADIUS == 1.0


def test_no_gt_removes_every_slot_and_no_slots_is_fine():
    specs = [spec_at(1, 0.0, 0.0), spec_at(2, 1.0, 1.0)]
    assert sb.gt_filter_specs(specs, []) == ([], 2)
    assert sb.gt_filter_specs([], [(0.0, 0.0)]) == ([], 0)


def test_one_gt_pedestrian_keeps_every_slot_near_it():
    # two slots on the same pedestrian (e.g. a duplicate track) are both kept: the filter is a distance test, not an association
    specs = [spec_at(1, 0.2, 0.0), spec_at(2, -0.3, 0.1), spec_at(3, 3.0, 0.0)]
    kept, n = sb.gt_filter_specs(specs, [(0.0, 0.0)])
    assert ids(kept) == [1, 2] and n == 1


def test_ghost_slots_no_longer_use_the_slot_budget():
    """Filter before the slot budget (as in scot_to_tmpc): 2 pedestrians + 12 ghosts need 14 slots > 12; without the filter the budget drops
    tracks (here the far pedestrian), with it exactly the two pedestrian slots remain and nothing is dropped."""
    ped = [spec_at(1, 2.0, 0.0), spec_at(2, 9.0, 0.0)]
    ghosts = [spec_at(100 + k, 0.5 * k, 3.0 + 0.1 * k) for k in range(12)]
    specs = ghosts + ped
    kept0, dropped0, total0 = sb.select_tracks(specs, 0.05, 12, (0.0, 0.0), 1.5, 0.2, 0.55, "topk_nearest")
    assert total0 == 14 and dropped0 == 2 and 2 not in ids(kept0)
    filt, n_removed = sb.gt_filter_specs(specs, [(2.0, 0.3), (9.0, -0.2)])
    kept1, dropped1, total1 = sb.select_tracks(filt, 0.05, 12, (0.0, 0.0), 1.5, 0.2, 0.55, "topk_nearest")
    assert n_removed == 12 and total1 == 2 and dropped1 == 0 and ids(kept1) == [1, 2]


def test_position_is_the_one_at_the_output_stamp():
    """The test point is spec['pos'] = the track propagated to `now`, not its sensor-stamp position: a pedestrian walking at 1.2 m/s that was 1.5 m
    away from the GT point 0.5 s ago is 0.9 m away now and is kept; with the old position it would have been removed."""
    tr = sb.TrackIn(id=1, existence=1.0, radius=0.25, z=0.9, t_state=9.5,
                    modes=[sb.Mode(1.0, np.array([1.5, 0.0, -1.2, 0.0]), np.zeros((4, 4)))])
    s = sb.track_to_spec(tr, 10.0, CFG)
    assert s["pos"][0] == pytest.approx(0.9)
    assert sb.gt_filter_specs([s], [(0.0, 0.0)])[1] == 0


def agents(*rows):
    """{id: (x, y, vx, vy)}"""
    return {i: (x, y, vx, vy) for i, x, y, vx, vy in rows}


def test_gtbuffer_interpolates_extrapolates_and_expires():
    b = sb.GtBuffer()
    assert b.positions_at(1.0) is None                          # nothing received
    assert b.push(1.00, agents((7, 0.0, 0.0, 1.0, 0.0)))
    assert b.push(1.02, agents((7, 0.02, 0.0, 1.0, 0.0)))
    p = b.positions_at(1.01)
    assert p == [pytest.approx((0.01, 0.0))]                     # between two samples
    p = b.positions_at(1.12)                                     # 0.10 s after the newest: constant-velocity extrapolation
    assert p == [pytest.approx((0.12, 0.0))]
    assert b.positions_at(1.02 + 0.2501) is None                 # older than 0.25 s: no usable state
    assert b.positions_at(0.99) is None                          # before the oldest sample


def test_gtbuffer_ignores_empty_and_out_of_order_messages_and_prunes():
    b = sb.GtBuffer(buf_s=1.0)
    assert not b.push(1.0, {})                                   # Arena's own pedsim publishes an empty list on the same topic
    assert b.push(1.0, agents((1, 0, 0, 0, 0)))
    assert not b.push(1.0, agents((1, 5, 5, 0, 0)))              # duplicate stamp
    assert not b.push(0.9, agents((1, 5, 5, 0, 0)))              # out of order
    for k in range(1, 200):
        b.push(1.0 + 0.02 * k, agents((1, 0, 0, 0, 0)))
    assert len(b.samples) <= 52                                  # about buf_s of 50 Hz samples
    assert b.positions_at(1.0 + 0.02 * 199) == [pytest.approx((0.0, 0.0))]


def test_end_to_end_buffer_to_filter_with_two_agents():
    b = sb.GtBuffer()
    for k in range(0, 11):
        t = 5.0 + 0.02 * k
        b.push(t, agents((1, 2.0 + 1.0 * (t - 5.0), 0.0, 1.0, 0.0), (2, -4.0, 1.0, 0.0, 0.0)))
    now = 5.2
    gt = b.positions_at(now)
    assert len(gt) == 2
    specs = [spec_at(1, 2.2, 0.1, now=now), spec_at(2, -4.0, 1.5, now=now), spec_at(3, 0.0, 0.0, now=now)]   # ped 1, ped 2 (0.5 m off), a ghost
    kept, n = sb.gt_filter_specs(specs, gt)
    assert ids(kept) == [1, 2] and n == 1
