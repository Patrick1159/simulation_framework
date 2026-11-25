#!/usr/bin/env python3
"""make_spawn_scene.py: the omen 1-up spawn test scene of the skin set (map_empty, one pedestrian per skin of skin_table.yaml, no study machinery).
Robot drives (-1,-10) -> (-1,6) (local coordinates, arena offset 15,12 as the other map_empty scenes); the pedestrians walk head-on in two side lanes
(x = +1.6 and x = -3.6, i.e. 2.6 m beside the robot route, inside the 87 deg field of view at 3 to 6 m) at 0.9 m/s, each lane is a convoy: pedestrian l of a lane starts at y = 11 - 0.9 l (local) and all move from GO at 0.9 m/s, so the gaps stay 0.9 m (validator: no delayed starts, gap >= 0.3 m beyond the radii); a path continues past its last waypoint for the whole 16 s (map_check follows it).
  make_spawn_scene.py [--table skin_table.yaml] [--out scenes/skins_test/skins_spawn_map_empty.yaml]"""
import argparse
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument("--table", default=os.path.join(HERE, "..", "skin_table.yaml"))
ap.add_argument("--out", default=os.path.join(HERE, "..", "..", "scenes", "skins_test", "skins_spawn_map_empty.yaml"))
a = ap.parse_args()
ids = [r["skin_id"] for r in yaml.safe_load(open(a.table))["skins"]]
peds = []
for i, sid in enumerate(ids):
    lane = 1.6 if i % 2 == 0 else -3.6
    y0 = 11.0 - 0.9 * (i // 2)
    peds.append({"id": i + 1, "skin": sid, "radius": 0.25, "trajectory": {"type": "waypoints", "points": [[lane, y0], [lane, y0 - 14.4]], "speed": 0.9, "t_start": 0.0, "dwell": False}})
scene = {"scenario_id": "skins_spawn_map_empty", "world": "map_empty", "seed": 1, "duration": 16.0, "dt": 0.05,
         "robot": {"start": [-1.0, -10.0, 1.5707963267948966], "goal": [-1.0, 6.0], "radius": 0.25},
         "camera": {"h_fov_deg": 87.0, "min_depth": 0.3, "max_depth": 7.0, "min_range": 0.3, "max_range": 7.0},
         "limits": {"v_max": 2.0, "a_max": 2.0}, "map_bounds": None, "occluders": [], "pedestrians": peds,
         "design": {"note": "skin spawn test: one pedestrian per skin, head-on in two side lanes"},
         "arena": {"offset": [15.0, 12.0], "map": "map_empty", "world": "map_empty", "dummy_goal": [30.0, 1.0],
                   "note": "robot/pedestrian coordinates are local; world = local + offset; map frame = world frame"}}
yaml.safe_dump(scene, open(a.out, "w"), sort_keys=False)
print("wrote", a.out, len(peds), "pedestrians")
