import json
import os

import numpy as np
import pytest

from scot_bench import calibrate as cal
from scot_bench.io_csv import write_camera_optical_csv, write_detections_csv, write_gt_csv

from synth_calib import FOV_DEG, FX, LAMBDA, RMAX, RMIN, TRUE, make_run, true_pd

CFG = cal.CalibConfig(n_boot=12, pd_min_count=150)


@pytest.fixture(scope="module")
def result():
    return cal.calibrate([make_run(seed=1), make_run(seed=2, run_id="synth2")], CFG)


def test_recovers_pd_curve(result):
    bins = result.p_d["bins"]
    assert len(bins) >= 5
    for b in bins:
        # truth averaged over the bin must lie in (or very near) the CI
        assert b["ci_lo"] - 0.03 <= float(true_pd(b["range"])) <= b["ci_hi"] + 0.03
    assert sum(b["n"] for b in bins) == result.p_d["n"]
    assert abs(bins[0]["p_d"] - float(true_pd(bins[0]["range"]))) < 0.05
    assert bins[0]["p_d"] > bins[-1]["p_d"] + 0.2


def test_recovers_lambda(result):
    cl = result.clutter
    assert cl["lambda_fa"] == pytest.approx(LAMBDA, rel=0.15)
    assert cl["ci"][0] <= LAMBDA <= cl["ci"][1]
    assert cl["fov_area_m2"] == pytest.approx(np.tan(0.5 * np.radians(FOV_DEG)) * (RMAX ** 2 - RMIN ** 2))
    assert cl["sector_area_m2"] == cl["fov_area_m2"]   # legacy key


def test_recovers_noise_model(result):
    nz = result.noise
    f = nz["fit"]
    assert f["ok"] and nz["n"] > 8000
    assert f["sigma_body"] == pytest.approx(TRUE["sigma_body"], rel=0.12)
    assert f["depth_quad"] == pytest.approx(TRUE["depth_quad"], rel=0.12)
    assert f["sigma_px"] == pytest.approx(TRUE["sigma_px"], rel=0.35)
    for k in ("sigma_px", "depth_quad", "sigma_body"):
        lo, hi = nz["ci95"][k]
        assert lo <= f[k] * 1.0001 and f[k] * 0.9999 <= hi
    assert nz["nis_per_dof_overall"] == pytest.approx(1.0, abs=0.06)
    assert abs(nz["bias_lat"]) < 0.01 and abs(nz["bias_dep"]) < 0.01


def test_noise_ml_gradient_matches_numeric():
    rng = np.random.RandomState(0)
    z = rng.uniform(1, 7, 200)
    el, ed = rng.randn(200) * 0.1, rng.randn(200) * 0.2
    th = np.log([0.005, 0.004, 0.08])
    f0, g = cal._noise_nll(th, z, el, ed)
    for i in range(3):
        d = np.zeros(3)
        d[i] = 1e-6
        num = (cal._noise_nll(th + d, z, el, ed)[0] - cal._noise_nll(th - d, z, el, ed)[0]) / 2e-6
        assert g[i] == pytest.approx(num, rel=1e-4)


def test_bias_modes():
    run = make_run(seed=3, n_frames=3000, bias=(0.03, -0.12))
    inc = cal.calibrate([run], cal.CalibConfig(n_boot=0, bias_mode="include"))
    rem = cal.calibrate([run], cal.CalibConfig(n_boot=0, bias_mode="remove"))
    assert rem.noise["bias_dep"] == pytest.approx(-0.12, abs=0.02)
    assert rem.noise["bias_lat"] == pytest.approx(0.03, abs=0.02)
    assert rem.noise["fit"]["sigma_body"] == pytest.approx(TRUE["sigma_body"], rel=0.15)
    assert inc.noise["fit"]["sigma_body"] > 1.3 * rem.noise["fit"]["sigma_body"]   # bias absorbed into R (was 1.4; the synthetic frames now select by axial depth, ratio 1.39 on seed 3)


def test_occluded_ped_is_not_a_miss():
    # a polygon hides ped 0's whole path: those frames must not enter the P_D trials
    run = make_run(seed=4, n_frames=1500, n_ped=1, pd_fn=lambda r: 0.0, lam=0.0)
    free = cal.collect_run(run, CFG)
    assert len(free["pd"]["hit"]) > 1000 and not any(free["pd"]["hit"])
    run.occluders = [("wall", np.array([[0.1, -10.0], [0.2, -10.0], [0.2, 10.0], [0.1, 10.0]]))]
    hid = cal.collect_run(run, CFG)
    assert len(hid["pd"]["hit"]) == 0


def test_dets_outside_gate_and_ground_are_clutter_or_dropped():
    run = make_run(seed=5, n_frames=200, n_ped=1, lam=0.0, pd_fn=lambda r: 1.0)
    for fr in run.frames[:50]:    # ground detections are never seen by the tracker
        fr.odom[:, 2] = 0.0
    c = cal.collect_run(run, CFG)
    assert len(c["clutter"]["range"]) == 0
    assert sum(c["pd"]["hit"]) < len(c["pd"]["hit"])      # the first 50 frames count as misses


def test_yaml_report_and_cli_roundtrip(tmp_path):
    run = make_run(seed=6, n_frames=1200)
    d = tmp_path / "run_a"
    d.mkdir()
    write_gt_csv(str(d / "gt.csv"), run.gt)
    write_detections_csv(str(d / "detections.csv"), run.frames)
    write_camera_optical_csv(str(d / "camera_optical.csv"), run.cam)
    json.dump({"fx": FX}, open(str(d / "meta.json"), "w"))
    out = str(tmp_path / "out")
    assert cal.main(["--run-dir", str(d), "--out-dir", out, "--n-boot", "5", "--pd-min-count", "100"]) == 0
    import yaml
    y = yaml.safe_load(open(os.path.join(out, "calibration.yaml")))
    assert y["calibration"]["run_ids"] == ["run_a"]
    assert len(y["p_d_table_range"]) == len(y["p_d_table_value"]) >= 3
    assert y["lambda_fa"] == pytest.approx(LAMBDA, rel=0.4)
    assert set(y["noise"]) == {"fx", "sigma_px", "depth_quad", "sigma_body"} and y["noise"]["fx"] == FX
    rep = open(os.path.join(out, "calibration_report.md")).read()
    assert "run_a" in rep and "P_D(axial depth z)" in rep
    for png in ("p_d.png", "residuals.png", "clutter.png"):
        assert os.path.getsize(os.path.join(out, png)) > 1000
    with pytest.raises(SystemExit):     # never reuse an output dir
        cal.main(["--run-dir", str(d), "--out-dir", out])
