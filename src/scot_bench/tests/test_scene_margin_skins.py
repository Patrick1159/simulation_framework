"""Scenes round WP-G: per-cell scene-length margin (matrix key duration_margin_s) and the skin-neutral build (final skins only from assign_skins)."""
import os
import sys

import pytest
import yaml

SF = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
STUDY = os.path.join(SF, "harness", "arena", "scot", "study")
sys.path.insert(0, STUDY)

import study_common as C   # noqa: E402
import make_study_scenes as M   # noqa: E402


def test_duration_for_default_is_old_rule():
    C._BUNDLES.clear()
    mx = C.load_matrix()
    b = C.MapBundle("scot_m1_corridor", mx)
    assert b.duration_for(12.0) == b.duration                       # default = the D14 rule of every old scene
    assert b.duration_for(25.0) == pytest.approx(b.duration + 13.0, abs=0.06)
    C._BUNDLES.clear()


def test_matrix_v2_margins():
    mx = C.load_matrix(os.path.join(STUDY, "matrix_v2.yaml"))
    crowd = [c for c in mx["cells"] if (c.get("background") or {}).get("mode") == "crowd"]
    assert len(crowd) == 40 and all(c["duration_margin_s"] == 25.0 for c in crowd)
    assert all("duration_margin_s" not in c for c in mx["cells"] if c not in crowd) and mx["duration_margin_s"] == 12.0
    assert mx["nominal_robot"]["M3"] == {"vref": 0.69, "t_lag": 0.0} and mx["nominal_robot"]["M4"] == {"vref": 0.67, "t_lag": 0.0}
    assert len(mx["skins"]["pool"]) == 12


def _raw(interaction, n, core=()):
    return {"study": {"interaction": interaction, "params": {"design_core_ids": list(core)}},
            "pedestrians": [{"id": 100 + i, "skin": "x"} for i in range(n)]}


POOL12 = {"status": "final", "pool": ["s%d" % i for i in range(12)], "similar": {}}
POOL2 = {"status": "placeholder", "pool": ["a", "b"], "similar": {"a": "a", "b": "b"}}


def test_assign_skins_i2_rest_avoids_core_pair_with_final_pool():
    for seed in range(1, 40):
        raw = M.assign_skins(_raw("I2", 8, core=(100, 101)), POOL12, seed, "M1_I2_mid_S1c")
        sk = [p["skin"] for p in raw["pedestrians"]]
        assert len(set(sk)) == 8, (seed, sk)
        assert raw["study"]["params"]["skin_pair"] == sk[:2]


def test_assign_skins_placeholder_pool_unchanged():
    raw = M.assign_skins(_raw("I2", 3, core=(100, 101)), POOL2, 1, "M1_I2_low_S1")      # 2-skin pool: the old draw, no empty remainder
    assert len(raw["pedestrians"]) == 3 and all(p["skin"] in ("a", "b") for p in raw["pedestrians"])


def test_build_with_12_skin_pool_n8_and_margin(tmp_path):
    """N = 8 crowd scene: used to fail the build-time `skins` check with the 12-skin pool; now builds, skins distinct from the matrix pool, margin recorded."""
    mxp = os.path.join(STUDY, "matrix_v2.yaml")
    mx = C.load_matrix(mxp)
    mx["cell_by_id"]["M1_I6c"]["n_peds"] = 8                       # the A-family override (make_scenes.py sets the cell key)
    C._BUNDLES.clear()
    rec = M.build_job((mx, "M1_I6c", 1, C.load_skins(mx), str(tmp_path), 600))
    assert rec["ok"], rec.get("error")
    d = yaml.safe_load(rec["text"])
    sk = [p["skin"] for p in d["pedestrians"] if "kind" not in p]
    assert len(sk) == 8 and len(set(sk)) == 8 and set(sk) <= set(mx["skins"]["pool"])
    assert d["study"]["params"]["duration_margin_s"] == 25.0
    b = C.bundle("scot_m1_corridor", mx)
    assert d["duration"] == b.duration_for(25.0)
    C._BUNDLES.clear()
