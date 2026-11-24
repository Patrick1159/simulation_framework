import json
import os

import numpy as np
import pytest

from scot_bench import calibrate_motion as cm

DT = 0.1


def simulate(model, params, n_tracks=60, n_steps=400, seed=0, dt=DT):
    """Exact discretisation per axis; returns GT dict id -> (t, xy). cv: params (sigma_a,),
    ou_zero: params (tau_c, sigma), velocity started in the stationary distribution."""
    rng = np.random.RandomState(seed)
    if model == "cv":
        a, e, qpp, qpv, qvv = (float(v) for v in cm.cv_blocks(dt, params[0]))
        v0 = rng.randn(n_tracks, 2) * 1.0
    else:
        a, e, qpp, qpv, qvv = (float(v) for v in cm.ou_blocks(dt, params[0], params[1]))
        v0 = rng.randn(n_tracks, 2) * params[1] * np.sqrt(params[0] / 2.0)
    Qm = np.array([[qpp, qpv], [qpv, qvv]])
    L = np.linalg.cholesky(Qm + 1e-14 * np.eye(2))
    F = np.array([[1.0, a], [0.0, e]])
    x = np.zeros((n_tracks, 2, 2))      # track, axis, (p, v)
    x[:, :, 1] = v0
    x[:, :, 0] = rng.randn(n_tracks, 2) * 5.0
    out = np.zeros((n_tracks, n_steps, 2))
    for k in range(n_steps):
        out[:, k] = x[:, :, 0]
        x = np.einsum("ij,naj->nai", F, x) + np.einsum("ij,naj->nai", L, rng.randn(n_tracks, 2, 2))
    t = np.arange(n_steps) * dt
    return {i: (t, out[i]) for i in range(n_tracks)}


# ------------------------------------------------------------------ closed forms
def test_ou_blocks_against_monte_carlo():
    tau_c, sigma, T, h = 2.0, 0.6, 1.5, 2e-3
    n, steps = 20000, int(T / h)
    rng = np.random.RandomState(1)
    for p0, v0 in ((0.0, 0.0), (1.0, 1.3)):
        p, v = np.full(n, p0), np.full(n, v0)
        for _ in range(steps):
            p = p + v * h
            v = v - v / tau_c * h + sigma * np.sqrt(h) * rng.randn(n)
        a, e, qpp, qpv, qvv = (float(x) for x in cm.ou_blocks(T, tau_c, sigma))
        assert p.mean() == pytest.approx(p0 + a * v0, abs=0.02)
        assert v.mean() == pytest.approx(e * v0, abs=0.02)
        C = np.cov(p, v)
        assert C[0, 0] == pytest.approx(qpp, rel=0.05)
        assert C[1, 1] == pytest.approx(qvv, rel=0.05)
        assert C[0, 1] == pytest.approx(qpv, rel=0.06)


def test_ou_matrices_structure_limits_and_semigroup():
    F, Q = cm.ou_matrices(0.7, 3.0, 0.4)
    a, e, qpp, qpv, qvv = (float(x) for x in cm.ou_blocks(0.7, 3.0, 0.4))
    assert F.shape == Q.shape == (4, 4)
    assert F[0, 2] == F[1, 3] == pytest.approx(a) and F[2, 2] == F[3, 3] == pytest.approx(e) and F[0, 3] == 0
    assert Q[0, 2] == Q[1, 3] == Q[2, 0] == pytest.approx(qpv) and Q[0, 0] == pytest.approx(qpp) and Q[3, 3] == pytest.approx(qvv)
    assert np.allclose(Q, Q.T) and np.all(np.linalg.eigvalsh(Q) > 0)
    # tau_c -> inf is the CV model with sigma_a = sigma
    Fc, Qc = cm.cv_matrices(0.7, 0.4)
    F2, Q2 = cm.ou_matrices(0.7, 1e9, 0.4)
    assert np.allclose(F2, Fc, atol=1e-7) and np.allclose(Q2, Qc, rtol=1e-6, atol=1e-9)
    # semigroup: F(t1+t2) = F(t2) F(t1), Q(t1+t2) = F(t2) Q(t1) F(t2)^T + Q(t2)
    F1, Q1 = cm.ou_matrices(0.5, 2.0, 0.3)
    Fb, Qb = cm.ou_matrices(1.3, 2.0, 0.3)
    Fs, Qs = cm.ou_matrices(1.8, 2.0, 0.3)
    assert np.allclose(Fs, Fb @ F1, atol=1e-12) and np.allclose(Qs, Fb @ Q1 @ Fb.T + Qb, rtol=1e-10, atol=1e-12)


def test_series_branch_matches_direct_formula():
    sigma, tau_c = 0.5, 1.0
    for dt in (0.99e-3, 1.01e-3):               # both sides of the x = 1e-3 switch
        qpp = float(cm.ou_blocks(dt, tau_c, sigma)[2])
        x = dt / tau_c
        exact = sigma ** 2 * dt ** 3 * (1 / 3 - x / 4 + 7 * x * x / 60 - x ** 3 / 24)   # next series term
        assert qpp == pytest.approx(exact, rel=1e-6)
    # no cancellation blow-up for tiny dt
    assert float(cm.ou_blocks(1e-6, 1.0, 1.0)[2]) == pytest.approx(1e-18 / 3, rel=1e-3)


def test_bounded_growth_versus_cv():
    # sigma_a = 1 gives ~9 m at 6 s (the reported failure); OU with a 0.5 m/s speed scale stays near 1-2 m
    cv6 = np.sqrt(float(cm.cv_blocks(6.0, 1.0)[2]))
    ou6 = np.sqrt(float(cm.ou_blocks(6.0, 2.0, 0.5)[2]))
    assert cv6 == pytest.approx(6.0 ** 1.5 / np.sqrt(3.0))      # 8.49 m
    assert 1.0 < ou6 < 2.5


# ------------------------------------------------------------------ data loading
def test_load_trajectories_formats(tmp_path):
    p = tmp_path / "eth.txt"
    p.write_text("frame,id,x,y\n10,1,0.0,0.0\n20,1,0.4,0.0\n30,1,0.8,0.0\n10,2,5,5\n")
    gt = cm.load_trajectories(str(p), fps=25.0)
    assert np.allclose(gt[1][0], [0.4, 0.8, 1.2]) and gt[2][1].shape == (1, 2)
    with pytest.raises(ValueError):
        cm.load_trajectories(str(p))
    q = tmp_path / "raw.txt"
    q.write_text("10 1 0.0 0.0\n20 1 1.0 0.0\n")      # headerless: frame id x y
    assert cm.load_trajectories(str(q), fps=10.0)[1][0].tolist() == [1.0, 2.0]
    r = tmp_path / "gt.csv"
    r.write_text("t,id,x,y,vx,vy\n0.0,3,1,2,0,0\n0.1,3,1,2.5,0,0\n")
    assert cm.load_trajectories(str(r))[3][1][1].tolist() == [1.0, 2.5]


def test_segments_split_at_gaps():
    t = np.concatenate([np.arange(0, 2.0, 0.1), np.arange(10.0, 12.0, 0.1)])
    gt = {1: (t, np.stack([t, t * 0], axis=1))}
    segs, dt = cm.build_segments(gt)
    assert dt == pytest.approx(0.1) and len(segs) == 2 and all(len(s[1]) >= 19 for s in segs)


# ------------------------------------------------------------------ recovery and coverage
CFG = cm.MotionConfig(n_boot=6, sigma_meas=0.01, filter_sigma_a=0.3, burn_in=2.0)


def test_recovers_sigma_a_from_cv_data():
    gt = simulate("cv", (0.3,), seed=1)
    res = cm.calibrate_motion(gt, CFG)
    s = res["models"]["cv"]["params"][0]
    assert s == pytest.approx(0.3, rel=0.12)
    lo, hi = res["models"]["cv"]["ci95"][0]
    assert lo <= 0.3 * 1.05 and hi >= 0.3 * 0.95
    # held-out coverage of the fitted model is nominal at every horizon
    for tau, st in res["models"]["cv"]["test"].items():
        assert st["coverage"] == pytest.approx(0.95, abs=0.04), tau
    # on CV data the simpler model is recommended
    assert res["recommended"]["model"] == "cv"


def test_recovers_tau_c_and_sigma_from_ou_data():
    true = (3.0, 0.5)       # tau_c [s], sigma [m/s^1.5] -> stationary speed std 0.61 m/s per axis
    gt = simulate("ou_zero", true, n_tracks=80, n_steps=500, seed=2)
    cfg = cm.MotionConfig(n_boot=6, sigma_meas=0.002, filter_sigma_a=0.5, horizons=(0.2, 0.5, 1.0, 2.0, 3.0, 4.0, 6.0))
    res = cm.calibrate_motion(gt, cfg)
    tc, sg = res["models"]["ou_zero"]["params"]
    assert tc == pytest.approx(true[0], rel=0.2)
    assert sg == pytest.approx(true[1], rel=0.15)
    assert res["models"]["ou_zero"]["sigma_v_stationary"] == pytest.approx(true[1] * np.sqrt(true[0] / 2), rel=0.1)
    for tau, st in res["models"]["ou_zero"]["test"].items():
        assert st["coverage"] == pytest.approx(0.95, abs=0.04), tau
    # CV overshoots at long horizons: ellipse radius at 6 s much larger than the OU one, worse score
    cvt, out = res["models"]["cv"]["test"][6.0], res["models"]["ou_zero"]["test"][6.0]
    assert cvt["semi_axis_1sigma"] > 1.3 * out["semi_axis_1sigma"]
    assert out["log_score"] > cvt["log_score"]
    assert res["recommended"]["model"] in ("ou_zero", "ou")
    # the "hold" variant (bounded velocity change) also beats CV at 6 s on this data
    assert res["models"]["ou"]["test"][6.0]["semi_axis_1sigma"] < cvt["semi_axis_1sigma"]


def test_cli_end_to_end(tmp_path):
    gt = simulate("cv", (0.4,), n_tracks=20, n_steps=250, seed=3)
    p = tmp_path / "gt.csv"
    with open(p, "w") as f:
        f.write("t,id,x,y\n")
        for i, (t, xy) in gt.items():
            for k in range(len(t)):
                f.write("%r,%d,%r,%r\n" % (float(t[k]), i, float(xy[k, 0]), float(xy[k, 1])))
    out = str(tmp_path / "o")
    assert cm.main(["--gt", str(p), "--out-dir", out, "--n-boot", "3", "--sigma-meas", "0.01",
                    "--filter-sigma-a", "0.4"]) == 0
    import yaml
    y = yaml.safe_load(open(os.path.join(out, "motion.yaml")))
    assert y["motion_model"] in ("cv", "ou", "ou_zero")
    assert any(k.startswith("motion_") and k != "motion_model" for k in y)
    rep = open(os.path.join(out, "motion_report.md")).read()
    assert "Drop-in formulas" in rep and "coverage" in rep
    assert os.path.getsize(os.path.join(out, "motion_horizons.png")) > 1000
    assert json.load(open(os.path.join(out, "motion.json")))["n_segments"] == 20
    with pytest.raises(SystemExit):
        cm.main(["--gt", str(p), "--out-dir", out])


# ------------------------------------------------------------------ self-consistent filter
def test_filter_matrices_follow_the_predictor():
    Fc, Qc = cm.filter_matrices("cv", (0.3,), 0.1)
    assert np.allclose(Fc, [[1, 0.1], [0, 1]]) and Qc[0, 0] == pytest.approx(0.09 * 0.1 ** 3 / 3)
    Fo, Qo = cm.filter_matrices("ou", (2.0, 0.4), 0.1)           # hold: F_cv, noise Q_ou
    a, e, qpp, qpv, qvv = (float(v) for v in cm.ou_blocks(0.1, 2.0, 0.4))
    assert np.allclose(Fo, [[1, 0.1], [0, 1]]) and np.allclose(Qo, [[qpp, qpv], [qpv, qvv]])
    Fz, Qz = cm.filter_matrices("ou_zero", (2.0, 0.4), 0.1)      # F_ou, Q_ou
    assert np.allclose(Fz, [[1, a], [0, e]]) and np.allclose(Qz, Qo)


@pytest.mark.parametrize("start", [1.0, 0.05])
def test_self_consistent_cv_converges_to_true_sigma_a(start):
    gt = simulate("cv", (0.2,), n_tracks=60, n_steps=400, seed=5)
    # default sigma_meas (0.10 m) and a start filter far from the truth in either direction
    cfg = cm.MotionConfig(n_boot=3, self_consistent=True, filter_sigma_a=start, models=("cv",))
    res = cm.calibrate_motion(gt, cfg)
    tr = res["self_consistent"]["cv"]
    assert tr["converged"] and tr["n_iterations"] <= 20
    assert tr["sequence"][0]["filter_params"] == [start]
    s = res["models"]["cv"]["params"][0]
    assert s == pytest.approx(0.2, rel=0.15)
    # the filter of the reported fit is the fixed point: same value as the fit (within the 1 % tolerance)
    assert res["models"]["cv"]["filter"] == {"model": "cv", "params": pytest.approx([s], rel=0.02)}
    for tau, st in res["models"]["cv"]["test"].items():
        assert st["coverage"] == pytest.approx(0.95, abs=0.04), tau


def test_fixed_filter_with_too_large_sigma_a_is_overcovering():
    # the failure the option fixes: filter sigma_a = 1 (truth 0.2) gives coverage >0.98 and the extra noise fitted to ~0
    gt = simulate("cv", (0.2,), n_tracks=60, n_steps=400, seed=5)
    res = cm.calibrate_motion(gt, cm.MotionConfig(n_boot=3, filter_sigma_a=1.0, models=("cv",)))
    assert res["models"]["cv"]["params"][0] < 0.02
    assert min(st["coverage"] for st in res["models"]["cv"]["test"].values()) > 0.98


def test_self_consistent_ou_zero_recovers_parameters():
    true = (3.0, 0.5)
    gt = simulate("ou_zero", true, n_tracks=80, n_steps=500, seed=2)
    cfg = cm.MotionConfig(n_boot=3, self_consistent=True, sigma_meas=0.05, models=("ou_zero",))
    res = cm.calibrate_motion(gt, cfg)
    assert res["self_consistent"]["ou_zero"]["converged"]
    tc, sg = res["models"]["ou_zero"]["params"]
    assert tc == pytest.approx(true[0], rel=0.2) and sg == pytest.approx(true[1], rel=0.15)
    assert res["models"]["ou_zero"]["filter"]["model"] == "ou_zero"
    for tau, st in res["models"]["ou_zero"]["test"].items():
        assert st["coverage"] == pytest.approx(0.95, abs=0.04), tau


def test_cli_self_consistent(tmp_path):
    gt = simulate("cv", (0.2,), n_tracks=30, n_steps=300, seed=3)
    p = tmp_path / "gt.csv"
    with open(p, "w") as f:
        f.write("t,id,x,y\n")
        for i, (t, xy) in gt.items():
            for k in range(len(t)):
                f.write("%r,%d,%r,%r\n" % (float(t[k]), i, float(xy[k, 0]), float(xy[k, 1])))
    out = str(tmp_path / "o")
    assert cm.main(["--gt", str(p), "--out-dir", out, "--self-consistent", "--n-boot", "2"]) == 0
    res = json.load(open(os.path.join(out, "motion.json")))
    assert res["self_consistent"]["cv"]["converged"] and res["config"]["self_consistent"] is True
    assert "self-consistent" in open(os.path.join(out, "motion.yaml")).read()
    assert "Self-consistent filter" in open(os.path.join(out, "motion_report.md")).read()
