"""Per-map nominal robot (scenes round WP-D): matrix key nominal_robot changes only the design-time robot (Nominal, duration), absent = old behaviour."""
import os
import sys

import numpy as np
import pytest

SF = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
STUDY = os.path.join(SF, "harness", "arena", "scot", "study")
sys.path.insert(0, STUDY)

import study_common as C   # noqa: E402
import make_study_scenes as M   # noqa: E402


def _mx(nominal=None):
    mx = C.load_matrix()
    mx.pop("nominal_robot", None)
    if nominal is not None:
        mx["nominal_robot"] = nominal
    return mx


def test_nominal_params_absent_is_global():
    mx = _mx()
    assert C.nominal_params(mx, "M1") == (mx["vref"], mx["t_lag"])
    assert C.nominal_params(mx, "scot_m2_rackhall") == (mx["vref"], mx["t_lag"])


def test_nominal_params_per_map_and_partial():
    mx = _mx({"M1": {"vref": 0.9, "t_lag": 0.1}, "M2": {"vref": 0.8}})
    assert C.nominal_params(mx, "M1") == (0.9, 0.1)
    assert C.nominal_params(mx, "scot_m1_corridor") == (0.9, 0.1)       # by map name
    assert C.nominal_params(mx, "M2") == (0.8, mx["t_lag"])             # missing field = global
    assert C.nominal_params(mx, "M3") == (mx["vref"], mx["t_lag"])      # map not listed = global


def test_bundle_uses_nominal_only_for_design():
    C._BUNDLES.clear()
    mx0 = _mx()
    b0 = C.MapBundle("scot_m1_corridor", mx0)
    mx1 = _mx({"M1": {"vref": 0.9, "t_lag": 0.0}})
    b1 = C.MapBundle("scot_m1_corridor", mx1)
    assert (b0.nom.vref, b0.nom.t_lag) == (1.2, 0.75) and (b0.nom_vref, b0.nom_t_lag) == (1.2, 0.75)
    assert (b1.nom.vref, b1.nom.t_lag) == (0.9, 0.0)
    assert b1.nom.L == pytest.approx(b0.nom.L)                         # same route
    assert b1.nom.t_goal == pytest.approx(b1.nom.L / 0.9) and b1.nom.t_goal > b0.nom.t_goal
    assert b1.duration > b0.duration                                    # scene must contain the whole slower nominal run
    assert mx1["vref"] == 1.2 and mx1["common_args"].count("--vref 1.2") == 1   # commanded vref untouched
    C._BUNDLES.clear()


def test_i7_size_override():
    C._BUNDLES.clear()
    mx = _mx()
    b = C.bundle("scot_m2_rackhall", mx)
    rng = np.random.default_rng(0)
    cell = {"id": "M2_I7_low_S1", "map": "M2", "int": "I7", "dens": "low", "static": "S1"}
    assert M.plan(cell, 2, mx, b, rng)[2]["size"] == 3                  # even seed, old rule
    assert M.plan(cell, 3, mx, b, rng)[2]["size"] == 2
    cell2 = dict(cell, i7_size=2)
    assert M.plan(cell2, 2, mx, b, rng)[2]["size"] == 2
    C._BUNDLES.clear()


def test_group_trigger_and_hold_follow_nominal():
    from scot_bench import scene_stats as ss
    s0, tau0 = ss.group_trigger(6.0)
    assert tau0 == pytest.approx(0.75 + s0 / 1.2)                       # default = old behaviour
    s1, tau1 = ss.group_trigger(6.0, 0.89, 0.0)
    assert tau1 == pytest.approx(0.0 + s1 / 0.89)
    nom = ss.Nominal([0, 0], [18, 0], 0.89, 0.0)
    ok, _ = ss.onset_hold_ok([5.0, 8.0], 0.25, 0.5 / 0.89 + 0.01, nom, [])   # allowed earlier than the old t_lag + 0.5/vref = 1.17 s
    assert ok


def test_built_scene_passes_checks_with_nominal():
    """one real build + the study checks with a slower nominal robot (the check recomputes tau* = t_lag + s*/vref from the scene's design block)."""
    mx = _mx({"M1": {"vref": 0.89, "t_lag": 0.0}})
    import yaml
    mx2 = {k: v for k, v in mx.items() if k != "cell_by_id"}
    mx2["cells"] = [c for c in mx2["cells"] if c["id"] == "M1_I2_low_S1"][:1]
    mx2["cell_by_id"] = {c["id"]: c for c in mx2["cells"]}         # build_job takes a loaded matrix (no temp file in the source tree)
    try:
        C._BUNDLES.clear()
        rec = M.build_job((mx2, "M1_I2_low_S1", 1, C.load_skins(mx2), "/tmp", 600))
    finally:
        C._BUNDLES.clear()
    assert rec["ok"], rec.get("error")
    d = yaml.safe_load(rec["text"])
    assert d["design"]["vref"] == 0.89 and d["design"]["t_lag"] == 0.0
    st = d["pedestrians"][0]["start"]
    assert st["tau_trigger_s"] == pytest.approx(st["s_trigger_m"] / 0.89, abs=1e-3)
