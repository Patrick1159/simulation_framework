"""I4 long band behind static occluders by a designed walk - dwell - walk (scenes round, WP-C): ``allow_hidden_dwell`` selects the new builder; off = old path."""
import os
import sys

import numpy as np
import pytest

SF = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
STUDY = os.path.join(SF, "harness", "arena", "scot", "study")
sys.path.insert(0, STUDY)

import study_common as C   # noqa: E402
import make_study_scenes as M   # noqa: E402
from scot_bench import scene_stats as ss   # noqa: E402
from scot_bench import study_primitives as sp   # noqa: E402
from scot_bench.scenario import scenario_from_dict   # noqa: E402
from scot_bench.validator import validate_scenario   # noqa: E402

# per-map nominal robot of the astar-only refit (coordinator 2026-11-26)
NOMINAL = {"M2": {"vref": 0.91, "t_lag": 0.0}, "M3": {"vref": 0.95, "t_lag": 0.1}, "M4": {"vref": 0.95, "t_lag": 0.1}}


def _ctx(mapk, seed=1, allow=True, layout=False):
    C._BUNDLES.clear()
    mx = C.load_matrix()
    mx["nominal_robot"] = NOMINAL
    b = C.bundle(mx["maps"][mapk]["name"], mx)
    clutter = []
    for attempt in range(4 if layout else 0):          # the S1 object layout of an I4 cell (clutter first), as build_job draws it
        try:
            clutter = M.entries_yaml(M.make_layout(mx, "%s_I4_low_S1" % mapk, 3, attempt, b, mx["static"]["counts"][mapk]))
            break
        except Exception:                               # noqa: BLE001  (LayoutError: next draw)
            continue
    ctx = sp.StudyCtx(np.random.default_rng(seed), occ=b.occ, structure=b.structure, clutter=clutter, map_name=mx["maps"][mapk]["name"], duration=b.duration,
                      vref=b.nom_vref, t_lag=b.nom_t_lag, allow_hidden_dwell=allow)
    ctx.min_exit = float(mx["min_exit_m"][mapk])
    ctx.route_extension = mx.get("route_extension", "retrace")
    ctx.d_in = float(mx.get("d_in_m", {}).get(mapk, 2.0))
    return ctx, mx


@pytest.mark.parametrize("mapk", ["M2", "M3"])
def test_long_scene_builds_and_pattern_holds(mapk):
    ctx, mx = _ctx(mapk)
    bands = ss.occlusion_bands(dict(mx["occlusion"]["coast_s"], scot_max=mx["occlusion"]["coast_s"]["scot_min"]))       # long = [2.8, 12)
    d = sp.make_scene(ctx, "I4", sp.build_i4, "i4long_%s" % mapk, 3, "low", attempts=40, cell="%s_I4_low_S1" % mapk, start_mode=mx["start_mode"], level="long", bands=bands)
    scn = scenario_from_dict(d)
    assert not validate_scenario(scn, held_onset=True).issues          # no violations
    pr = d["study"]["params"]
    assert pr["mode"] == "walk_dwell_walk" and pr["occlusion_level"] == "long"
    # exact re-evaluation of the stored trajectory with the nominal robot of the map
    trajs = ss.trajs_of(scn)
    pid = pr["design_core_ids"][0]
    nom = ss.Nominal.from_scene(d)
    assert (nom.vref, nom.t_lag) == (NOMINAL[mapk]["vref"], NOMINAL[mapk]["t_lag"])
    t, vis = ss.nominal_visibility({pid: trajs[pid]}, nom, ss.static_polys(scn), ids=[pid])
    pat = ss.i4_pattern(vis[pid], t, pre_min=1.0)
    assert pat is not None
    assert pat["pre_s"] >= 1.0 - 1e-9 and pat["post_s"] >= 0.5 - 1e-9 and pat["dur"] >= 2.8 - 1e-9
    assert pat["dur"] == pytest.approx(pr["occlusion_designed_s"], abs=0.051)
    assert pr["i4_pre_s"] >= 1.0 and pr["i4_post_s"] >= 0.5
    # the designed dwell is recorded in the pedestrian's meta
    ped = [p for p in d["pedestrians"] if p["id"] == pid][0]
    dws = ped["trajectory"]["meta"]["dwells"]
    assert any(a >= pat["t0"] - 0.05 and b <= pat["t1"] + 0.05 and b - a >= 0.4 for a, b, _ in dws), (dws, pat)       # the standing interval lies inside the blocked run
    assert pr["i4_dwell_in_meta"]
    # a pedestrian that may be visible early but whose held pose is invisible until it moves: the scene validated with held_onset above, and the trigger is the minimal one
    assert d["study"]["sync_groups"]


def test_flag_selects_builder(monkeypatch):
    calls = []

    def fake(ctx, level, bands, max_cand=400):
        calls.append(level)
        raise sp.BuildFailed("sentinel")
    monkeypatch.setattr(sp, "_build_i4_long", fake)
    ctx, _ = _ctx("M3", allow=False)
    with pytest.raises(sp.BuildFailed):
        sp.build_i4(ctx, "long", max_cand=3)
    assert calls == []                                    # off: the old path (random straight / dwell fallback) is taken
    ctx, _ = _ctx("M3", allow=True)
    with pytest.raises(sp.BuildFailed, match="sentinel"):
        sp.build_i4(ctx, "long", max_cand=3)
    assert calls == ["long"]
    with pytest.raises(sp.BuildFailed):                   # short / medium never use it, whatever the flag
        sp.build_i4(ctx, "short", max_cand=3)
    assert calls == ["long"]


def test_i4_pattern_pre_min():
    t = np.arange(0, 6.0, 0.05)
    infov = np.ones(len(t), bool)
    blocked = (t >= 1.0) & (t < 3.0)                       # 1.0 s visible before, 3.0 s after
    assert ss.i4_pattern((infov, blocked), t) is not None
    assert ss.i4_pattern((infov, blocked), t, pre_min=1.0) is not None
    blocked2 = (t >= 0.7) & (t < 3.0)                      # only 0.7 s visible before
    assert ss.i4_pattern((infov, blocked2), t) is not None
    assert ss.i4_pattern((infov, blocked2), t, pre_min=1.0) is None
    assert ss.i4_pattern((infov, blocked2), t, pre_min=0.5) is not None


def test_smooth_dist_matches_speed_program():
    """the analytic stop / start distance used by the search equals motion.speed_program's smoothstep ramp"""
    from scot_bench import motion as mo
    for v, a in ((1.0, 1.0), (1.4, 1.5), (1.2, 1.5)):
        path = mo.build_path([[0.0, 0.0], [12.0, 0.0], [14.0, 0.0]], {1: 1.0}, True, None)
        prog = mo.speed_program(path, v, a)
        t_stop = prog.time_at_s(12.0 - 1e-6)
        for tau in (0.3, 0.8, 1.2, 2.0):
            s = float(prog.s_at(np.array([t_stop - tau]))[0])
            assert 12.0 - s == pytest.approx(float(sp._smooth_dist(tau, v, a)), abs=0.03)


def test_m4_cell_build_job(tmp_path, monkeypatch):
    """M4 through the cell builder (clutter first, S1 layout, every study check of build_job); allow_hidden_dwell wired in by the matrix key via the test (the make_study_scenes
    wiring is the WP-E file change in wpC_report.md)."""
    import yaml
    mx = C.load_matrix()
    mx.pop("cell_by_id")
    mx["nominal_robot"] = NOMINAL
    mx["occlusion"]["allow_hidden_dwell"] = True
    mx["cells"].append({"id": "M4_I4_low_S1", "map": "M4", "int": "I4", "dens": "low", "static": "S1"})
    path = str(tmp_path / "matrix.yaml")
    yaml.safe_dump(mx, open(path, "w"), sort_keys=False)
    orig = sp.StudyCtx.__init__

    def init(self, *a, **k):
        k.setdefault("allow_hidden_dwell", True)
        orig(self, *a, **k)
    monkeypatch.setattr(sp.StudyCtx, "__init__", init)
    C._BUNDLES.clear()
    mx2 = C.load_matrix(path)
    rec = M.build_job((path, "M4_I4_low_S1", 3, C.load_skins(mx2), str(tmp_path), 600))
    assert rec["ok"], rec.get("error")
    d = yaml.safe_load(rec["text"])
    pr = d["study"]["params"]
    assert pr["mode"] == "walk_dwell_walk" and pr["occlusion_designed_s"] >= 2.8 and pr["i4_pre_s"] >= 1.0 and pr["i4_post_s"] >= 0.5 and pr["i4_dwell_in_meta"]
