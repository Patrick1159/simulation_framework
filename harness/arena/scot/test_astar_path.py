"""ROS-free tests of arena_astar_path.py on a synthetic 10 x 6 m map (0.05 m): python3 -m pytest -q scot/test_astar_path.py"""
import math
import os
import sys

import numpy as np
import pytest
import yaml
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arena_astar_path as A   # noqa: E402
import map_check               # noqa: E402


@pytest.fixture()
def omap(tmp_path):
    h, w = 120, 200                                   # 6 x 10 m
    img = np.full((h, w), 254, np.uint8)
    img[:3, :] = img[-3:, :] = 0
    img[:, :3] = img[:, -3:] = 0
    img[40:80, 95:105] = 0                            # a 0.5 m wide wall piece across the middle, 2 m long (rows 40-80 => y 2..4 m)
    Image.fromarray(img).save(tmp_path / "map.png")
    yaml.safe_dump({"image": "map.png", "resolution": 0.05, "origin": [0.0, 0.0, 0.0], "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.196}, open(tmp_path / "map.yaml", "w"))
    return map_check.OccMap(str(tmp_path))


def test_straight_in_empty_space(omap):
    r = A.plan(omap, [], (1.0, 1.0), (9.0, 1.0), 0.25)
    assert abs(r["length_m"] - 8.0) < 0.1 and r["min_clearance_m"] >= 0.25
    assert r["points"][0][0] == pytest.approx(1.0) and r["points"][-1][0] == pytest.approx(10.0, abs=0.1)     # 1 m extension past the goal


def test_goes_around_wall_and_keeps_inflation(omap):
    r = A.plan(omap, [], (1.0, 3.0), (9.0, 3.0), 0.25)
    assert r["length_m"] > 8.4                         # detour around the wall piece (y 2..4)
    assert r["min_clearance_m"] > 0.25                 # never inside the inscribed radius
    ys = r["dense"][:, 1]
    assert ys.max() > 4.2 or ys.min() < 1.8


def test_clutter_is_in_the_map(omap):
    free_len = A.plan(omap, [], (1.0, 1.0), (9.0, 1.0), 0.25)["length_m"]
    box = np.array([[4.8, 0.5], [5.4, 0.5], [5.4, 1.5], [4.8, 1.5]])
    r = A.plan(omap, [box], (1.0, 1.0), (9.0, 1.0), 0.25)
    assert r["length_m"] > free_len + 0.1 and r["n_blocked_by_clutter"] > 0


def test_no_path_raises(omap):
    wall = np.array([[0.0, 2.9], [10.0, 2.9], [10.0, 3.1], [0.0, 3.1]])      # closes the hall
    with pytest.raises(RuntimeError):
        A.plan(omap, [wall], (1.0, 1.0), (9.0, 5.0), 0.25)


def test_goal_snap_and_ref_resample(omap):
    box = np.array([[8.9, 0.8], [9.3, 0.8], [9.3, 1.2], [8.9, 1.2]])          # goal (9, 1) inside the clutter
    r = A.plan(omap, [box], (1.0, 1.0), (9.0, 1.0), 0.25, snap=0.9)
    assert r["goal_moved_m"] > 0.0
    d = np.diff(r["points"], axis=0)
    assert np.all(np.hypot(d[:, 0], d[:, 1]) > 0.1)    # strictly increasing arc length for the T-MPC spline


def test_known_static_lookup_matches_planning_map(omap, tmp_path):
    """known_static.KnownStatic = non-free map cells + clutter footprints, uninflated (the planner grid of static_decay_gate.py)."""
    import known_static
    csvp = tmp_path / "clutter.csv"
    csvp.write_text("id,cls,shape,role,x,y,yaw_rad,sx_m,sy_m,r_m,h_m,occludes,polygon_xy\nc1,low,box,layout,5.0,1.0,0,0.4,0.4,,0.3,0,4.8 0.8;5.2 0.8;5.2 1.2;4.8 1.2\n")
    k = known_static.KnownStatic(str(tmp_path), str(csvp))
    xs, ys = np.array([5.0, 7.0, 0.05, 5.0, -3.0]), np.array([1.0, 1.0, 3.0, 3.0, 3.0])
    got = k.lookup(xs, ys)
    assert list(got) == [True, False, True, True, False]      # clutter, free, map border, the wall piece (y 2..4 at x 4.75..5.25), outside the image
