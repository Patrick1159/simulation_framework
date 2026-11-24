import numpy as np
import pytest

from scot_bench.io_csv import TrackerFrames, filter_tracker_frames
from scot_bench.latency import latency_chain, motion_onsets


def make_case():
    # one pedestrian walking along +x at 1 m/s from x=5 at t=0; visible from t=1
    tt = np.arange(0, 10.001, 0.02)
    gt = {7: (tt, np.stack([5 + tt, np.zeros_like(tt)], 1))}
    frames = np.arange(0, 10, 1 / 15.0)
    visible_at = lambda pid, t: np.asarray(t) >= 1.0
    gx = lambda t: 5 + np.asarray(t)
    det_t = frames[frames >= 1.5]                              # first detection at ~1.53
    det = (det_t, np.stack([gx(det_t) + 0.1, np.zeros_like(det_t)], 1))
    trk_t = frames[frames >= 1.8]
    trk = dict(t=trk_t, xy=np.stack([gx(trk_t), np.zeros_like(trk_t)], 1),
               status=np.where(trk_t >= 2.5, 1, 0), mover=trk_t >= 3.0)
    obs_t = frames[frames >= 1.9]
    obs = (obs_t, np.stack([gx(obs_t), np.zeros_like(obs_t)], 1))
    return gt, det, frames, trk, obs, visible_at


def test_latency_chain_stages_in_order():
    gt, det, frames, trk, obs, vis = make_case()
    r = latency_chain(gt, det, frames, trk, obs, vis)[7]
    assert r["t_entry"] == pytest.approx(1.0, abs=1 / 15.0)
    lat = [r["lat_detection_s"], r["lat_track_published_s"], r["lat_track_confirmed_published_s"],
           r["lat_track_mover_published_s"]]
    assert lat == sorted(lat) and lat[0] == pytest.approx(0.5, abs=0.1)
    assert r["lat_track_published_s"] == pytest.approx(0.8, abs=0.1)
    assert r["lat_track_confirmed_published_s"] == pytest.approx(1.5, abs=0.1)
    assert r["lat_track_mover_published_s"] == pytest.approx(2.0, abs=0.1)
    assert r["lat_planner_obstacle_s"] == pytest.approx(0.9, abs=0.1)
    assert r["det_hit_rate"] == pytest.approx(8.5 / 9.0, abs=0.03)   # detections from t=1.5, visible from t=1, until t=10


def test_latency_chain_never_reacted_and_never_visible():
    gt, det, frames, trk, obs, vis = make_case()
    empty = dict(t=[], xy=np.zeros((0, 2)), status=[], mover=[])
    r = latency_chain(gt, (np.zeros(0), np.zeros((0, 2))), frames, empty,
                      (np.zeros(0), np.zeros((0, 2))), vis)[7]
    assert r["t_entry"] is not None and r["t_detection"] is None and r["lat_planner_obstacle_s"] is None
    assert r["det_hit_rate"] == 0.0
    r = latency_chain(gt, det, frames, trk, obs, lambda pid, t: np.zeros(len(t), bool))[7]
    assert r["t_entry"] is None


def test_far_items_do_not_count():
    gt, det, frames, trk, obs, vis = make_case()
    far = (obs[0], obs[1] + np.array([0.0, 3.0]))
    assert latency_chain(gt, det, frames, trk, far, vis)[7]["t_planner_obstacle"] is None


def test_filter_tracker_frames_keeps_frames():
    f = TrackerFrames()
    f.times = [1.0, 2.0]
    f.tracks = [[{"track_id": 1}, {"track_id": 2}], [{"track_id": 2}]]
    g = filter_tracker_frames(f, lambda t, i: i == 2 and t > 1.5)
    assert g.times == [1.0, 2.0] and [len(x) for x in g.tracks] == [0, 1]


def test_latency_starts_at_motion_onset_not_at_fov_entry():
    # pedestrian stands at x=5 until t=3, then walks +x at 1 m/s; visible (in FOV) from t=1 on
    tt = np.arange(0, 10.001, 0.02)
    gx = lambda t: 5 + np.maximum(np.asarray(t) - 3.0, 0.0)
    gt = {7: (tt, np.stack([gx(tt), np.zeros_like(tt)], 1))}
    assert motion_onsets(gt)[7] == pytest.approx(3.0, abs=0.12)
    frames = np.arange(0, 10, 1 / 15.0)
    visible_at = lambda pid, t: np.asarray(t) >= 1.0
    det_t = frames[frames >= 1.5]                          # detected while standing (static box-like) from t = 1.5
    det = (det_t, np.stack([gx(det_t), np.zeros_like(det_t)], 1))
    trk_t = frames[frames >= 1.8]
    trk = dict(t=trk_t, xy=np.stack([gx(trk_t), np.zeros_like(trk_t)], 1), status=np.ones(len(trk_t), int), mover=trk_t >= 4.2)
    obs = (frames[frames >= 1.9], np.stack([gx(frames[frames >= 1.9]), np.zeros(len(frames[frames >= 1.9]))], 1))
    old = latency_chain(gt, det, frames, trk, obs, visible_at)[7]
    new = latency_chain(gt, det, frames, trk, obs, visible_at, t_onset=motion_onsets(gt))[7]
    assert old["t_entry"] == pytest.approx(1.0, abs=1 / 15.0)
    assert new["t_fov_entry"] == pytest.approx(1.0, abs=1 / 15.0)
    assert new["t_entry"] == pytest.approx(3.0, abs=0.12)
    assert new["lat_track_mover_published_s"] == pytest.approx(4.2 - new["t_entry"], abs=0.1)
    assert new["n_det_before_onset"] > 0 and new["n_track_before_onset"] > 0      # the proof counters see the standing pedestrian
