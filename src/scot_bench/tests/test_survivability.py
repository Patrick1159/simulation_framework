import os

import numpy as np
import pytest

from scot_bench import survivability as sv
from scot_bench.difficulty import survivability_at
from scot_bench.scenario import make_crossing_scenario
from scot_bench.trajectory import build_trajectories, trajectories_to_gt

OPEN = lambda pts: np.full(len(np.asarray(pts).reshape(-1, 2)), 1e9)   # no static obstacles


def _walker(x0, y0, vx, vy, T=30.0, dt=0.05):
    t = np.arange(0, T + 1e-9, dt)
    return (t, np.stack([x0 + vx * t, y0 + vy * t], 1))


def test_paper_fig4c_toy():
    """Paper Fig. 4c: two static robots, T_max = 3; one is never hit, the other is hit after 2 s ->
    S = (T_max + 2) / 2 = 2.5.  Robots at (0,5) and (0,-5), obstacle r=0.5 heading -x from x=2+0.5 ... robot r=0."""
    pts = np.array([[0.0, 5.0], [0.0, -5.0]])
    gt = {1: _walker(2.0, -5.0, -1.0, 0.0, T=10.0)}            # centre distance to robot 2 = 2 -> contact (r_obs+r_rob=0) at t=2
    r = survivability_at(pts, gt, 0.0, 0.0, t_max=3.0, t_start=0.0)
    assert r.times.tolist() == pytest.approx([3.0, 2.0])
    assert r.S == pytest.approx(2.5)


def test_empty_scene_is_tmax():
    rep = sv.survivability_region({}, 0.25, [0, 0], [10, 0], OPEN, 0.25, 0.0, t_max=12.0)
    assert rep.S == pytest.approx(12.0) and rep.difficulty_0_10 == pytest.approx(0.0) and rep.frac_cells_hit == 0.0


def test_more_and_denser_pedestrians_lower_S():
    base = {1: _walker(5.0, -8.0, 0.0, 1.0)}
    S = lambda gt: sv.survivability_region(gt, 0.25, [0, 0], [10, 0], OPEN, 0.25, 0.0, half_width=4.0).S
    s1 = S(base)
    two = dict(base); two[2] = _walker(7.0, 8.0, 0.0, -1.0)
    s2 = S(two)
    many = dict(two); many[3] = _walker(3.0, 6.0, 0.5, -1.0); many[4] = _walker(8.5, -6.0, -0.5, 1.0)
    s4 = S(many)
    assert 12.0 > s1 > s2 > s4
    # denser timing: the same walker starting closer in time-to-contact (starts nearer the route) lowers S
    near = {1: _walker(5.0, -3.0, 0.0, 1.0)}
    assert S(near) < s1
    # faster walker covers more cells before T_max
    fast = {1: _walker(5.0, -8.0, 0.0, 2.0)}
    assert S(fast) < s1


def test_static_cells_excluded():
    """Cells within robot_radius of a static obstacle are not sampled (our extension)."""
    wall = np.array([[4.0, -1.0], [6.0, -1.0], [6.0, 1.0], [4.0, 1.0]])
    clear = sv.static_clearance_fn(None, [wall])
    pts, n_reg = sv.region_cells([0, 0], [10, 0], 2.0, 0.5, clear, 0.25)
    assert len(pts) < n_reg
    assert not np.any((pts[:, 0] > 3.75) & (pts[:, 0] < 6.25) & (np.abs(pts[:, 1]) < 1.25))
    # a free cell right at the wall's margin is kept
    assert np.any((np.abs(pts[:, 0] - 3.75) < 1e-6) | (pts[:, 0] < 3.75))


def test_region_and_default_W():
    assert sv.default_half_width(0.25, 0.25) == pytest.approx(0.5 + 1.4 * 4.0)
    pts, n = sv.region_cells([0, 0], [10, 0], 1.0, 0.5, OPEN, 0.25)
    assert n == len(pts)
    d = np.where(pts[:, 0] < 0, np.hypot(pts[:, 0], pts[:, 1]), np.where(pts[:, 0] > 10, np.hypot(pts[:, 0] - 10, pts[:, 1]), np.abs(pts[:, 1])))
    assert d.max() <= 1.0 + 1e-9
    assert len(pts) > 4 * 10 * 2 * 0.9          # area ~ 2W*L + pi W^2 over cell area 0.25


def test_time_origin_and_hold():
    """Obstacle still outside at the origin, arrives later; after the recorded GT ends it is held."""
    t = np.array([100.0, 110.0, 112.0])
    gt = {1: (t, np.array([[5.0, 5.0], [5.0, 5.0], [5.0, 3.0]]))}       # waits 10 s, then moves -y 1 m/s... to y=3
    pt = np.array([[5.0, 3.0]])
    r = survivability_at(pt, gt, 0.25, 0.25, 12.0, t_start=100.0, max_gap=1e9)
    assert r.times[0] == pytest.approx(11.5, abs=0.01)                  # contact at distance 0.5: y=3.5 at t=111.5 (->11.5 s)
    r2 = survivability_at(pt, gt, 0.25, 0.25, 12.0, t_start=110.0, max_gap=1e9)
    assert r2.times[0] == pytest.approx(1.5, abs=0.01)


def test_pre_run_vs_post_run_on_scripted_scene():
    """Pre-run (script) and post-run (GT sampled at 50 Hz with 0.12 s clock lag, as t_go vs script clock)
    S agree: the only difference is the time shift of the origin and the GT sampling."""
    scn = make_crossing_scenario(variant="A_continue", lateral_offset=0.6)
    gt = trajectories_to_gt(build_trajectories(scn))
    rad = {p.id: p.radius for p in scn.pedestrians}
    s = np.array(scn.robot.start[:2]); g = np.array(scn.robot.goal[:2])
    pre = sv.survivability_region(gt, rad, s, g, OPEN, 0.25, 0.0, half_width=4.0, source="script")
    # 'recorded' GT: resampled at 20 ms, absolute clock offset 1000 s, script started 0.12 s before t_go
    ts = np.arange(0.0, gt[next(iter(gt))][0][-1], 0.02)
    rec = {k: (ts + 1000.0, np.stack([np.interp(ts, t, xy[:, 0]), np.interp(ts, t, xy[:, 1])], 1)) for k, (t, xy) in gt.items()}
    post0 = sv.score_run(rec, rad, s, g, 1000.0, OPEN, 0.25, half_width=4.0)
    post_lag = sv.score_run(rec, rad, s, g, 1000.12, OPEN, 0.25, half_width=4.0)
    assert post0.S == pytest.approx(pre.S, abs=0.02)                    # same origin: only GT resampling differs
    assert abs(post_lag.S - pre.S) < 0.25                               # 0.12 s origin lag moves S by < the lag
    assert post_lag.extras["script_origin_minus_t_go_s"] is not None


def test_occgrid_matches_threshold_rule(tmp_path):
    pil = pytest.importorskip("PIL.Image")
    img = np.full((40, 60), 255, np.uint8)
    img[:, 0] = 0; img[:, -1] = 0; img[0, :] = 0; img[-1, :] = 0      # border wall
    img[10:20, 30:32] = 0                                              # pillar
    img[25:30, 10:15] = 205                                            # unknown gray block: NOT free
    pil.fromarray(img, "L").save(str(tmp_path / "map.png"))
    (tmp_path / "map.yaml").write_text("image: map.png\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    m = sv.OccGrid(str(tmp_path))
    # world (x, y): pixel col = x/0.1, row = h-1-y/0.1
    assert m.signed_clearance([[1.0, 3.0]])[0] > 0.2                  # free
    assert m.signed_clearance([[3.05, 2.5]])[0] < 0.0                 # inside the pillar
    assert m.signed_clearance([[1.2, 1.2]])[0] < 0.0                  # unknown gray block counts as non-free (rows 25-29 -> y 0.9-1.4, cols 10-14 -> x 1.0-1.5)
    assert m.signed_clearance([[-5.0, 1.0]])[0] < 0.0                 # outside the image
    clear = sv.static_clearance_fn(m, [])
    pts, _ = sv.region_cells([0.8, 3.0], [5.0, 3.0], 2.0, 0.25, clear, 0.25)
    assert len(pts) > 0 and np.all(clear(pts) >= 0.25 - 1e-9)


def test_score_scenario_roundtrip(tmp_path):
    scn = make_crossing_scenario(variant="A_continue", lateral_offset=0.6)
    d = scn.to_dict()
    rep = sv.score_scenario(d, half_width=3.0)
    rep_wide = sv.score_scenario(d, half_width=30.0)
    assert 0 < rep.S < 12.0 and rep.half_width_W == 3.0
    assert rep_wide.S >= rep.S                                          # a wider region adds mostly never-hit cells
    assert set(rep.obstacle_radius) == {p.id for p in scn.pedestrians}
