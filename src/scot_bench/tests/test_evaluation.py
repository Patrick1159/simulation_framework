import numpy as np
import pytest

from scot_bench import mot as motmod
from scot_bench.evaluation import EvalConfig, evaluate
from scot_bench.io_csv import (TrackerFrames, load_gt_csv, load_tracker_csv)
from csv_writers import write_gt_csv, write_tracker_csv

SIGMA_A = 0.3
DT = 0.1


def cv_F(tau):
    F = np.eye(4)
    F[0, 2] = F[1, 3] = tau
    return F


def cv_Q(tau, sigma_a):
    q = sigma_a * sigma_a
    Q = np.zeros((4, 4))
    Q[0, 0] = Q[1, 1] = q * tau ** 3 / 3.0
    Q[0, 2] = Q[2, 0] = Q[1, 3] = Q[3, 1] = q * tau ** 2 / 2.0
    Q[2, 2] = Q[3, 3] = q * tau
    return Q


def _simulate(n_ped=8, n_frames=400, seed=1, p_report_scale=1.0, scale_fn=None, sigma_a=SIGMA_A):
    """Truth follows the CV model with white-noise acceleration (exact discretisation); the
    synthetic tracker reports x_true + e, e ~ N(0, P0), and P0 (times a scale)."""
    rng = np.random.RandomState(seed)
    P0 = np.diag([0.05 ** 2, 0.05 ** 2, 0.15 ** 2, 0.15 ** 2])
    L0 = np.linalg.cholesky(P0)
    Qd = cv_Q(DT, sigma_a)
    LQ = np.linalg.cholesky(Qd + 1e-14 * np.eye(4))
    F = cv_F(DT)
    gt, frames = {}, TrackerFrames()
    frames.times = [k * DT for k in range(n_frames)]
    frames.tracks = [[] for _ in range(n_frames)]
    for i in range(n_ped):
        x = np.array([500.0 * i, 0.0, rng.randn() * 0.5, rng.randn() * 0.5])
        xs = []
        for k in range(n_frames):
            xs.append(x.copy())
            x = F @ x + LQ @ rng.randn(4)
        xs = np.array(xs)
        gt[i] = (np.array(frames.times), xs[:, :2])
        for k in range(n_frames):
            xh = xs[k] + L0 @ rng.randn(4)
            sc = p_report_scale if scale_fn is None else scale_fn(i, frames.times[k])
            frames.tracks[k].append({"track_id": 10 + i, "existence": 0.99,
                                     "modes": [{"mode_idx": 0, "weight": 1.0, "x": xh, "P": P0 * sc}]})
    return gt, frames


CFG = EvalConfig()


# ------------------------------------------------------------------------------ MOT
def _frames_one_ped(n=100, switch_at=None, drop=()):
    fr = []
    for k in range(n):
        tid = 1 if (switch_at is None or k < switch_at) else 2
        d = {"t": k * 0.1, "gt_ids": [5], "gt_xy": np.array([[0.1 * k, 0.0]]),
             "trk_ids": [] if k in drop else [tid], "trk_xy": np.array([[0.1 * k + 0.05, 0.0]]) if k not in drop else np.zeros((0, 2))}
        fr.append(d)
    return fr


def test_mot_perfect_and_id_switch_hand_values():
    r = motmod.compute_mot(_frames_one_ped(), 0.5)
    assert r["mota"] == 1.0 and r["idf1"] == 1.0 and r["idsw"] == 0
    assert r["motp_m"] == pytest.approx(0.05)
    r = motmod.compute_mot(_frames_one_ped(switch_at=50), 0.5)
    assert r["idsw"] == 1
    assert r["mota"] == pytest.approx(0.99)      # 1 - 1/100
    assert r["idf1"] == pytest.approx(0.5)       # IDTP = 50: 2*50 / (2*50 + 50 + 50)
    r = motmod.compute_mot(_frames_one_ped(drop=range(10)), 0.5)
    assert r["fn"] == 10 and r["mota"] == pytest.approx(0.9)


def test_mot_matches_motmetrics_when_available():
    mm = pytest.importorskip("motmetrics")
    fr = _frames_one_ped(switch_at=40, drop=range(10, 15))
    own = motmod.clear_mot(fr, 0.5)
    acc = mm.MOTAccumulator(auto_id=True)        # cross-check of the one implementation against py-motmetrics (when installed)
    for f in fr:
        D = np.linalg.norm(np.asarray(f["gt_xy"], float).reshape(-1, 1, 2) - np.asarray(f["trk_xy"], float).reshape(1, -1, 2), axis=2)
        acc.update(list(f["gt_ids"]), list(f["trk_ids"]), np.where(D < 0.5, D, np.nan))
    other = mm.metrics.create().compute(acc, metrics=["mota", "idf1", "num_switches"], name="x").iloc[0]
    assert own["idsw"] == int(other["num_switches"])
    assert own["mota"] == pytest.approx(float(other["mota"]))
    assert own["idf1"] == pytest.approx(float(other["idf1"]), abs=1e-6)


def test_csv_roundtrip_with_empty_frame(tmp_path):
    gt, frames = _simulate(n_ped=2, n_frames=5)
    frames.tracks[2] = []  # observed, nothing tracked
    p, g = str(tmp_path / "t.csv"), str(tmp_path / "g.csv")
    write_tracker_csv(p, frames)
    write_gt_csv(g, gt)
    f2, g2 = load_tracker_csv(p), load_gt_csv(g)
    assert len(f2) == 5 and f2.tracks[2] == []
    assert f2.tracks[0][0]["modes"][0]["P"].shape == (4, 4)
    assert np.allclose(g2[1][1], gt[1][1])
    res = evaluate(g2, f2, EvalConfig())
    assert res.mot["fn"] >= 2  # the empty frame misses both pedestrians
