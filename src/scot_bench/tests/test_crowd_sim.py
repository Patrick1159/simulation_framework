"""crowd_sim (scenes round WP-E): offline social-force crowd background replayed open loop."""
import numpy as np
import pytest
import yaml

from scot_bench import crowd_sim as cs
from scot_bench import scene_stats as ss
from scot_bench import study_checks as sc
from scot_bench import study_primitives as sp
from scot_bench.scenario import scenario_from_dict
from scot_bench.survivability import load_map
from scot_bench.trajectory import Trajectory
from scot_bench.validator import standing_intervals, validate_scenario
from test_study_primitives import MAP_EMPTY, _ctx, empty_clutter, synthetic_corridor, pillars   # noqa: F401


def _empty_ctx(seed=5, n=8):
    ctx = _ctx(seed, load_map(MAP_EMPTY), clutter=empty_clutter(), start=(5.0, 12.0, 0.0), goal=(18.0, 12.0), map_name="map_empty")
    ctx.clock, ctx.route_extension, ctx.n_peds, ctx.bg_mode = "scene", "sink", n, "crowd"
    return ctx


def _plan(a, b, v0=1.2, t_on=0.0):
    return cs._Plan(np.array([a, b], float), v0, t_on, 0)


def _field(ctx):
    return cs._Field(ctx.clear_fn, cs._field_bounds(ctx), cs.PARAMS["grid_res"])


def test_head_on_pair_keeps_gap_and_reaches_goals():
    ctx = _empty_ctx()
    f = _field(ctx)
    plans = [_plan((6.0, 12.0), (18.0, 12.0)), _plan((18.0, 12.0), (6.0, 12.0))]      # exactly head-on, no lateral offset
    xy = cs.simulate(plans, [], 0.25, f, 16.0, 0.05)
    d = np.linalg.norm(xy[0] - xy[1], axis=1)
    assert d.min() >= 0.85 - 1e-6, d.min()
    assert np.linalg.norm(xy[0, -1] - [18.0, 12.0]) < 1.0 and np.linalg.norm(xy[1, -1] - [6.0, 12.0]) < 1.0


def test_scripted_agent_is_a_one_way_obstacle():
    ctx = _empty_ctx()
    f = _field(ctx)
    t = 0.05 * np.arange(int(round(16.0 / 0.05)) + 1)
    sxy = np.stack([6.0 + 1.0 * t, np.full_like(t, 12.0)], 1)                           # scripted walker along y = 12
    ag = sp.Agent(id=1, kind="person", skin="a", radius=0.25, xy=sxy.copy(), t_on=0.0, meta={})
    plans = [_plan((18.0, 12.0), (6.0, 12.0))]                                          # walks straight into it
    xy = cs.simulate(plans, [ag], 0.25, f, 16.0, 0.05)
    assert np.array_equal(ag.xy, sxy)                                                   # the scripted agent is not affected by construction
    assert np.min(np.linalg.norm(xy[0] - sxy, axis=1)) >= 0.85 - 1e-6


def test_corridor_wall_clearance(tmp_path):
    from test_study_primitives import synthetic_corridor
    st, d, mp = synthetic_corridor(tmp_path)
    ctx = _ctx(3, load_map(mp), st, [], map_name="synthetic")
    ctx.clock, ctx.route_extension, ctx.n_peds, ctx.bg_mode = "scene", "sink", 6, "crowd"
    agents = []
    r = cs.add_crowd(ctx, agents, 6)
    assert r["n_persons"] == 6, r
    for a in agents:
        assert float(np.min(ctx.exact_clear_fn(a.xy))) >= 0.25 + 0.2 - 1e-6


def test_same_seed_identical():
    outs = []
    for _ in range(2):
        ctx = _empty_ctx(seed=7)
        ag = []
        cs.add_crowd(ctx, ag, 5)
        outs.append([(a.id, a.xy.round(6).tolist(), a.meta["t_start"]) for a in ag])
    assert outs[0] == outs[1] and len(outs[0]) == 5


def test_forced_standstill_becomes_yield_dwell_and_validates(monkeypatch):
    real = cs.simulate

    def warped(plans, scripted, radius, field, duration, dt, p=cs.PARAMS):
        xy = real(plans, scripted, radius, field, duration, dt, p).copy()
        t = dt * np.arange(xy.shape[1])
        ss_ = lambda x: x * x * (3 - 2 * x)
        i = 0                                                                            # the person's own path re-timed: it stands for ~1.5 s, 3 s after its onset
        t0 = plans[i].t_on + 3.0
        rate = 1.0 - (np.clip(ss_(np.clip((t - t0) / 1.0, 0, 1)) - ss_(np.clip((t - t0 - 2.5) / 1.0, 0, 1)), 0, 1))     # smooth stop between t0 + 1 and t0 + 2.5 s
        tau = np.concatenate([[0.0], np.cumsum(0.5 * (rate[1:] + rate[:-1]) * dt)])
        tt = np.where(t < t0, t, t0 + (tau - tau[int(round(t0 / dt))]))
        xy[i] = np.stack([np.interp(tt, t, xy[i][:, 0]), np.interp(tt, t, xy[i][:, 1])], -1)
        return xy

    monkeypatch.setattr(cs, "simulate", warped)
    ctx = _empty_ctx(seed=7, n=4)
    scene = sp.make_scene(ctx, "I1", sp.build_i1, "t_crowd", 1, "low", attempts=3)
    res = sc.check_scene(scene, clearance_fn=ctx.clear_fn)
    assert all(c.ok for c in res), sc.summarize(res)
    dw = [d for p in scene["pedestrians"] for d in p["trajectory"]["meta"].get("dwells", []) if d[2] == "yield"]
    assert dw and any(abs(d[1] - d[0]) >= 1.0 for d in dw), dw
    scn = scenario_from_dict(yaml.safe_load(yaml.safe_dump(scene)))
    assert validate_scenario(scn, clearance_fn=ctx.clear_fn, held_onset=True).ok
    assert scene["study"]["n_peds"] == 4 and list(scene["study"]["sync_groups"]) == ["g1"]
    assert all("crowd" in p["trajectory"]["meta"]["tags"] for p in scene["pedestrians"] if p["id"] not in scene["study"]["params"]["design_core_ids"])
    # without the "yield" dwell the same motion is rejected (standing only inside designed dwells)
    raw = yaml.safe_load(yaml.safe_dump(scene))
    for p in raw["pedestrians"]:
        p["trajectory"]["meta"]["dwells"] = []
    assert "stands_still" in validate_scenario(scenario_from_dict(raw), clearance_fn=ctx.clear_fn, held_onset=True).kinds()
