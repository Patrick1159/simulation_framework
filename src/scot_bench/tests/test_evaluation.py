import numpy as np
import pytest
from scipy.stats import chi2

from scot_bench import mot as motmod
from scot_bench.evaluation import (EvalConfig, evaluate, event_aligned, event_mask, summarize_predictive)
from scot_bench.io_csv import (TrackerFrames, load_gt_csv, load_tracker_csv, write_gt_csv, write_tracker_csv)
from scot_bench.labeler import CrossingEvent
from scot_bench.predictive import (cv_F, cv_Q, hdr_threshold_area, mixture_logpdf, propagate, score_prediction)

SIGMA_A = 0.3
DT = 0.1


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


CFG = EvalConfig(sigma_a=SIGMA_A, horizons=(0.0, 0.5, 1.0, 1.5, 2.0), seed=3)


def test_calibrated_tracker_nees_and_coverage():
    gt, frames = _simulate()
    res = evaluate(gt, frames, CFG)
    assert res.mot["mota"] == pytest.approx(1.0)
    assert res.mot["idsw"] == 0
    summ = summarize_predictive(res.table, CFG)
    for tau in CFG.horizons:
        s = summ[tau]
        assert s["n"] > 2500
        assert 1.6 < s["mean_nees"] < 2.4, (tau, s)
        assert abs(s["coverage"] - 0.95) < 0.04, (tau, s)
        assert abs(s["frac_nees_le_chi2_95"] - 0.95) < 0.04
    # NLL of a calibrated Gaussian = entropy: log(2 pi e sqrt(det S)) averaged; check tau=0
    assert summ[0.0]["mean_nll"] == pytest.approx(
        np.log(2 * np.pi) + 1.0 + np.log(0.05 ** 2), abs=0.15)
    # sharpness grows with horizon
    areas = [summ[t]["mean_area_m2"] for t in CFG.horizons]
    assert all(b > a for a, b in zip(areas, areas[1:]))


def test_overconfident_tracker_fails():
    gt, frames = _simulate(p_report_scale=0.1)
    res = evaluate(gt, frames, CFG)
    summ = summarize_predictive(res.table, CFG)
    for tau in (0.0, 0.5):
        s = summ[tau]
        assert s["mean_nees"] > 5.0, (tau, s)
        assert s["coverage"] < 0.8, (tau, s)
        assert s["mean_nees"] > s["nees_ci95"][1]  # outside the chi2 interval


def test_conservative_tracker_has_low_nees_and_overcoverage():
    gt, frames = _simulate(p_report_scale=6.0)
    summ = summarize_predictive(evaluate(gt, frames, CFG).table, CFG)
    assert summ[0.0]["mean_nees"] < 1.0
    assert summ[0.0]["coverage"] > 0.99


def test_event_aligned_spike_is_localised():
    """Overconfident reporting only for ped 0 in [10, 14] s: NEES spike aligned to the event."""
    gt, frames = _simulate(scale_fn=lambda i, t: 0.05 if (i == 0 and 10.0 <= t <= 14.0) else 1.0)
    res = evaluate(gt, frames, CFG)
    ev = CrossingEvent(0, 1, 12.0, 0.6, 180.0, 13.0, (0.0, 0.0))
    agg = event_aligned(res.table, [ev], tau=0.0, window=(-4.0, 4.0), bin_w=1.0)
    tr = agg["t_rel"]
    spike = agg["mean_nees"][(tr > -3.0) & (tr < 0.0)]   # prediction times 10..13 -> rel -3..0
    quiet = agg["mean_nees"][(tr > 1.0)]
    assert spike.mean() > 8.0
    assert 1.0 < quiet.mean() < 3.5
    # the spike bins also contain the (calibrated) rows of the partner pedestrian
    assert agg["coverage"][(tr > -3.0) & (tr < 0.0)].mean() < 0.8
    assert agg["coverage"][(tr > 1.0)].mean() > 0.9
    m = event_mask(res.table, [ev], pre=1.0, post=1.0)
    assert m.any() and not m.all()


def test_mixture_coverage_area_and_nll():
    rng = np.random.RandomState(0)
    sig = 0.3
    S = np.eye(4) * sig ** 2
    modes = [{"weight": 0.5, "x": np.array([0.0, 0.0, 0, 0]), "P": S},
             {"weight": 0.5, "x": np.array([4.0, 0.0, 0, 0]), "P": S}]
    cov, n = 0, 1500
    areas = []
    for _ in range(n):
        j = rng.randint(2)
        z = np.array([4.0 * j, 0.0]) + sig * rng.randn(2)
        s = score_prediction(modes, z, 0.0, 1.0, 0.05, rng, n_mc=3000)
        cov += s["covered"]
        areas.append(s["area"])
    assert cov / n == pytest.approx(0.95, abs=0.025)
    # two well separated components, each contributes its own 95% ellipse
    assert np.mean(areas) == pytest.approx(2 * np.pi * chi2.ppf(0.95, 2) * sig ** 2, rel=0.05)
    # single Gaussian: exact area, MC area of an equivalent 2-component mixture agrees
    c1, a1 = hdr_threshold_area([np.zeros(2)], [np.eye(2)], [1.0], 0.05, rng)
    assert a1 == pytest.approx(np.pi * chi2.ppf(0.95, 2), rel=1e-9)
    c2, a2 = hdr_threshold_area([np.zeros(2), np.zeros(2)], [np.eye(2), np.eye(2)], [0.5, 0.5], 0.05, rng, 20000)
    assert a2 == pytest.approx(a1, rel=0.05)
    # NLL against a hand value: truth at the mean of a single Gaussian
    lp = mixture_logpdf(np.zeros(2), [np.zeros(2)], [np.eye(2) * 0.04], [1.0])
    assert float(lp) == pytest.approx(-np.log(2 * np.pi * 0.04))


def test_propagation_matches_closed_form():
    P = np.diag([1.0, 1.0, 0.25, 0.25])
    x, Pn = propagate(np.array([0.0, 0.0, 1.0, 0.0]), P, 2.0, 0.5)
    assert np.allclose(x, [2.0, 0.0, 1.0, 0.0])
    assert Pn[0, 0] == pytest.approx(1.0 + 4 * 0.25 + 0.25 * 8 / 3)
    assert Pn[0, 2] == pytest.approx(2 * 0.25 + 0.25 * 4 / 2)
    assert Pn[2, 2] == pytest.approx(0.25 + 0.25 * 2)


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
    r = motmod.compute_mot(_frames_one_ped(), 0.5, backend="own")
    assert r["mota"] == 1.0 and r["idf1"] == 1.0 and r["idsw"] == 0
    assert r["motp_m"] == pytest.approx(0.05)
    r = motmod.compute_mot(_frames_one_ped(switch_at=50), 0.5, backend="own")
    assert r["idsw"] == 1
    assert r["mota"] == pytest.approx(0.99)      # 1 - 1/100
    assert r["idf1"] == pytest.approx(0.5)       # IDTP = 50: 2*50 / (2*50 + 50 + 50)
    r = motmod.compute_mot(_frames_one_ped(drop=range(10)), 0.5, backend="own")
    assert r["fn"] == 10 and r["mota"] == pytest.approx(0.9)


def test_mot_matches_motmetrics_when_available():
    mm = pytest.importorskip("motmetrics")
    fr = _frames_one_ped(switch_at=40, drop=range(10, 15))
    own = motmod.clear_mot(fr, 0.5)
    other = motmod.motmetrics_summary(fr, 0.5)
    assert own["idsw"] == other["idsw"]
    assert own["mota"] == pytest.approx(other["mota"])
    assert own["idf1"] == pytest.approx(other["idf1"], abs=1e-6)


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
    res = evaluate(g2, f2, EvalConfig(horizons=(0.0,)))
    assert res.mot["fn"] >= 2  # the empty frame misses both pedestrians
