"""scene_stats.person_occlusion (scenes round, plan M-D): person-blocked-by-person runs on the nominal path."""
import os

import numpy as np
import pytest
import yaml

from scot_bench import scene_stats as ss
from scot_bench import study_primitives as sp
from scot_bench.scenario import scenario_from_dict
from scot_bench.trajectory import Trajectory

SCENES = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "harness", "arena", "scot", "scenes", "study_v1"))


def _runs(name):
    f = os.path.join(SCENES, "M1_I3_low_S1", "study1_M1_I3_low_S1_%s.yaml" % name)
    if not os.path.exists(f):
        pytest.skip("scene file missing")
    raw = yaml.safe_load(open(f))
    scn = scenario_from_dict(raw)
    nom = ss.Nominal.from_scene(raw)
    pids = [p.id for p in scn.pedestrians if p.is_person]
    return ss.person_occlusion(ss.trajs_of(scn), nom, ss.static_polys(scn), ids=pids)


@pytest.mark.parametrize("seed,dur", [("s3", 2.85), ("s7", 2.80)])
def test_i3_across_has_one_person_person_run(seed, dur):
    r = _runs(seed)
    runs = [(i, x) for i, v in r.items() for x in v]
    assert len(runs) == 1
    pid, x = runs[0]
    assert pid == 102 and x["by"] == [101]
    assert abs(x["dur"] - dur) <= 0.05


@pytest.mark.parametrize("seed", ["s1", "s2", "s5", "s6", "s9", "s10"])
def test_i3_against_has_none(seed):
    assert all(not v for v in _runs(seed).values())


def test_synthetic_one_behind_another():
    nom = ss.Nominal([0.0, 0.0], [10.0, 0.0])
    t = ss.time_grid(nom)
    xy = lambda x, y: np.tile(np.array([x, y], float), (len(t), 1))
    trajs = {1: Trajectory(t, xy(4.0, 0.0)), 2: Trajectory(t, xy(7.0, 0.05)), 3: Trajectory(t, xy(5.0, 2.0))}
    r = ss.person_occlusion(trajs, nom, [])
    assert r[2] and r[2][0]["by"] == [1]          # 2 stands behind 1 on the camera ray while it is in the FOV
    assert not r[1] and not r[3]


# ------------------------------------------------------------------------------------------------ n_peds / scene clock (scenes round, M-B, M-C)
def test_n_peds_scene_clock_map_empty():
    from test_study_primitives import MAP_EMPTY, _ctx, _scene, empty_clutter
    from scot_bench.survivability import load_map
    ctx = _ctx(5, load_map(MAP_EMPTY), clutter=empty_clutter(), start=(5.0, 12.0, 0.0), goal=(18.0, 12.0), map_name="map_empty")
    ctx.clock, ctx.n_peds = "scene", 5
    scene = _scene(ctx, "I3", sp.build_i3, "mid", size=2, mode="against")
    st = scene["study"]
    assert sum(1 for p in scene["pedestrians"] if "kind" not in p) == 5 and st["n_peds"] == 5
    assert list(st["sync_groups"]) == ["g1"]                       # one scene clock
    assert st["density"]["level_person_occl"] <= st["density"]["level_static_only"] <= 5


def test_n_peds_below_core_fails():
    from test_study_primitives import MAP_EMPTY, _ctx, empty_clutter
    from scot_bench.survivability import load_map
    ctx = _ctx(5, load_map(MAP_EMPTY), clutter=empty_clutter(), start=(5.0, 12.0, 0.0), goal=(18.0, 12.0), map_name="map_empty")
    ctx.n_peds = 1
    with pytest.raises(sp.BuildFailed):
        sp.make_scene(ctx, "I3", sp.build_i3, "s", 5, "low", attempts=2, size=2, mode="against")


def test_build_i7_map_empty_level_and_split():
    from test_study_primitives import MAP_EMPTY, _ctx, _scene, empty_clutter
    from scot_bench.survivability import load_map
    ctx = _ctx(3, load_map(MAP_EMPTY), clutter=empty_clutter(), start=(5.0, 12.0, 0.0), goal=(18.0, 12.0), map_name="map_empty")
    ctx.clock, ctx.route_extension = "scene", "sink"
    bands = ss.occlusion_bands(dict(ss.COAST_S, scot_max=ss.COAST_S["scot_min"]))
    scene = _scene(ctx, "I7", sp.build_i7, "low", level="medium", bands=bands, size=3, mode="across", attempts=6)
    p = scene["study"]["params"]
    lo, hi = bands["medium"]
    assert lo <= p["person_occlusion_designed_s"] < hi and len(p["exit_headings_deg"]) == 3
    hd = sorted(p["exit_headings_deg"])
    assert min(np.diff(hd + [hd[0] + 360.0])) >= 34.0          # the members leave in distinct directions
    assert list(scene["study"]["sync_groups"]) == ["g1"]
