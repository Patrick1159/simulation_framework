import os

import numpy as np
import pytest

from scot_bench import calibrate_appearance as ca
from scot_bench.io_csv import DetFrame, write_detections_csv, write_gt_csv


def make_embeddings(n_id=5, n_per=120, D=256, rho=0.5, s2=0.25, seed=0, dt=0.1, shared_frames=True):
    """e = normalize(p_g + s n), p_g = normalize(sqrt(rho) c + sqrt(1-rho) u_g): same-id cosine is about
    1/(1+s2), different-id cosine about rho/(1+s2)."""
    rng = np.random.RandomState(seed)
    c = rng.randn(D)
    c /= np.linalg.norm(c)
    protos = []
    for _ in range(n_id):
        u = rng.randn(D)
        u -= (u @ c) * c
        u /= np.linalg.norm(u)
        protos.append(np.sqrt(rho) * c + np.sqrt(1 - rho) * u)
    t, det, gid, emb = [], [], [], []
    for k in range(n_per):
        for g in range(n_id):
            e = protos[g] + np.sqrt(s2) * rng.randn(D) / np.sqrt(D)
            t.append(k * dt)
            det.append(g)
            gid.append(g)
            emb.append(e)
    emb = np.array(emb)
    return ca.EmbeddingSet(np.array(t), np.array(det), np.array(gid), emb / np.linalg.norm(emb, axis=1, keepdims=True))


def brute_force(es, min_dt):
    S = es.emb @ es.emb.T
    same, diff = [], []
    n = len(es.t)
    iu = np.triu_indices(n, 1)
    dt_ok = np.abs(es.t[iu[0]] - es.t[iu[1]]) >= min_dt
    sg = es.gt_id[iu[0]] == es.gt_id[iu[1]]
    v = S[iu]
    return v[dt_ok & sg], v[dt_ok & ~sg]


def test_recovers_similarity_distributions():
    es = make_embeddings()
    res = ca.calibrate_appearance(es, min_dt=0.5, max_pairs=100000, seed=1)
    assert res["ok"]
    same, diff = brute_force(es, 0.5)
    assert res["mu_same"] == pytest.approx(same.mean(), abs=0.005)
    assert res["sd_same"] == pytest.approx(same.std(ddof=1), rel=0.05)
    assert res["mu_diff"] == pytest.approx(diff.mean(), abs=0.005)
    assert res["sd_diff"] == pytest.approx(diff.std(ddof=1), rel=0.05)
    assert res["mu_same"] == pytest.approx(0.8, abs=0.03)       # analytic 1/(1+s2)
    assert res["mu_diff"] == pytest.approx(0.4, abs=0.03)       # analytic rho/(1+s2)
    assert res["auc"] > 0.99 and res["d_prime"] > 4
    assert res["diff_same_frame"]["mu"] == pytest.approx(res["mu_diff"], abs=0.02)
    # the Gaussian LLR is calibrated: empirical LLR follows the model LLR on the diagonal
    for c in res["llr_check"]:
        if min(c["n_same"], c["n_diff"]) >= 200 and abs(c["model_llr"]) < 6:
            assert c["empirical_llr"] == pytest.approx(c["model_llr"], abs=1.5)


def test_pair_sampler_respects_min_dt_and_labels():
    es = make_embeddings(n_id=3, n_per=40)
    rng = np.random.RandomState(0)
    (si, sj), (di, dj), (fi, fj) = ca.sample_pairs(es, rng, 0.5, 5000)
    assert np.all(es.gt_id[si] == es.gt_id[sj]) and np.all(np.abs(es.t[si] - es.t[sj]) >= 0.5)
    assert np.all(es.gt_id[di] != es.gt_id[dj]) and np.all(np.abs(es.t[di] - es.t[dj]) >= 0.5)
    assert np.all(es.gt_id[fi] != es.gt_id[fj]) and np.all(np.abs(es.t[fi] - es.t[fj]) < 1e-6)


def test_auc_chance_when_identities_indistinguishable():
    es = make_embeddings(rho=1.0, s2=1.0, seed=3)   # all prototypes identical -> no identity information
    res = ca.calibrate_appearance(es, min_dt=0.5, max_pairs=50000)
    assert abs(res["auc"] - 0.5) < 0.03
    assert res["d_prime"] < 0.3


def test_assign_gt_ids_from_detections_and_cli(tmp_path):
    es = make_embeddings(n_id=3, n_per=60, seed=4)
    t_all = np.unique(es.t)
    frames, gt_rows = [], {}
    for g in range(3):
        gt_rows[g] = (t_all, np.stack([np.full_like(t_all, 2.0 * g), np.zeros_like(t_all)], axis=1))
    for t in t_all:
        odom = np.array([[2.0 * g + 0.05, 0.0, 1.0] for g in range(3)])
        frames.append(DetFrame(t, [10, 11, 12], np.zeros((3, 3)), odom, np.zeros((3, 3))))
    # det_id of the embeddings is 10+g
    no_gt = ca.EmbeddingSet(es.t, es.det_id + 10, np.full(len(es.t), -1), es.emb)
    lab = ca.assign_gt_ids(no_gt, frames, gt_rows)
    assert np.array_equal(lab.gt_id, es.gt_id)
    # CLI with CSV input
    d = tmp_path
    write_gt_csv(str(d / "gt.csv"), gt_rows)
    write_detections_csv(str(d / "detections.csv"), frames)
    with open(str(d / "emb.csv"), "w") as f:
        f.write("t,det_id,valid," + ",".join("e%d" % i for i in range(es.emb.shape[1])) + "\n")
        for i in range(len(es.t)):
            f.write("%r,%d,1,%s\n" % (float(es.t[i]), no_gt.det_id[i], ",".join(repr(float(v)) for v in es.emb[i])))
    out = str(d / "out")
    assert ca.main(["--embeddings", str(d / "emb.csv"), "--detections", str(d / "detections.csv"),
                    "--gt", str(d / "gt.csv"), "--out-dir", out, "--run-id", "r1"]) == 0
    import yaml
    y = yaml.safe_load(open(os.path.join(out, "appearance.yaml")))
    assert y["app_mu_same"] > y["app_mu_diff"] and y["app_sd_same"] > 0 and y["llr_max"] > 0
    assert "r1" in open(os.path.join(out, "appearance_report.md")).read()
    assert os.path.getsize(os.path.join(out, "appearance_hist.png")) > 1000
