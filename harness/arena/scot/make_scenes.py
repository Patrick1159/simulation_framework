#!/usr/bin/env python3
"""Generate the Arena mirrored crossing scenes (A: continue, B: turn back) with scot_bench.
  PYTHONPATH=<scot_bench>/src python3 make_scenes.py OUT_DIR [--tag slow --ped-speed 0.6 --t-cross 14 --duration 30]
Local scenario frame: crossing centre at (0,0), pedestrians walk along x, robot drives +y at x=-1 from y=-6.
Sets: (1) `--vref V` (pilot, 2026-11-06): pedestrians at 1.2 m/s (literature 1.0-1.4), t_cross derived from the robot reference
velocity so that the robot is d_pre (2.5 m) before the pedestrians' line when the pair meets:
    t_cross = t_lag + (|robot_y0| - d_pre) / vref        (t_lag = measured start-up lag, --t-lag)
scene id `arena_cross_off0.6_v<V>_{A,B}`; robot starts at y0 = -10 (default with --vref).
  PYTHONPATH=<scot_bench>/src python3 make_scenes.py OUT_DIR --vref 1.2 --t-lag 3.0
(2) legacy: the default (ped 1.2 m/s, t_cross 6 s, robot y0 -6) and the retired `slow` set (ped 0.6 m/s, t_cross 14 s, duration 30,
for T-MPC at 0.3 m/s): files are kept, do not use.
Arena world frame = local + arena.offset (map_empty spans x 0.5..30, y 0.5..23.5)."""
import os
import sys

import yaml

from scot_bench.scenario import dump_scenario, make_crossing_scenario, mirror_pair, Occluder

import argparse
ap = argparse.ArgumentParser()
ap.add_argument("out")
ap.add_argument("--tag", default="", help="suffix of the scenario id, e.g. slow")
ap.add_argument("--ped-speed", type=float, default=1.2)
ap.add_argument("--t-cross", type=float, default=6.0)
ap.add_argument("--duration", type=float, default=16.0)
ap.add_argument("--robot-y0", type=float, default=None, help="default -6, or -10 with --vref")
ap.add_argument("--vref", type=float, default=None, help="robot reference velocity [m/s]; derives t_cross, duration and the id tag")
ap.add_argument("--d-pre", type=float, default=2.5, help="robot distance before the pedestrians' line when the pair meets [m]")
ap.add_argument("--t-lag", type=float, default=3.0, help="measured start-up lag of the robot after GO [s]")
a = ap.parse_args()
out, t_cross = a.out, a.t_cross
y0 = a.robot_y0 if a.robot_y0 is not None else (-10.0 if a.vref else -6.0)
goal_y = 6.0
if a.vref:
    assert a.vref > 0 and abs(y0) > a.d_pre
    t_cross = a.t_lag + (abs(y0) - a.d_pre) / a.vref
    if not a.tag:
        a.tag = "v%g" % a.vref
    a.duration = t_cross + 14.0   # GT horizon: pair crossing + B's turn back + margin
    reach = a.ped_speed * t_cross
    print("vref %.2f t_lag %.2f y0 %.1f d_pre %.1f -> t_cross %.2f s, pedestrians start %.1f m from the crossing centre (local x +-%.1f, world x %.1f..%.1f)"
          % (a.vref, a.t_lag, y0, a.d_pre, t_cross, reach, reach, 15.0 - reach, 15.0 + reach))
    if reach > 14.5:
        sys.exit("pedestrians would start outside the map (world x 0.5..30): move the robot start closer / lower t_lag")
os.makedirs(out, exist_ok=True)
OFFSET = [15.0, 12.0]
occ = [Occluder("occ1", [[1.6, -2.0], [2.6, -2.0], [2.6, -1.0], [1.6, -1.0]]),      # near the crossing, robot side
       Occluder("occ2", [[-5.8, -2.4], [-4.8, -2.4], [-4.8, -1.6], [-5.8, -1.6]]),  # side clutter, outside the corridor
       Occluder("occ3", [[5.0, 3.4], [6.2, 3.4], [6.2, 4.0], [5.0, 4.0]]),
       Occluder("occ4", [[-5.2, 3.2], [-4.6, 3.2], [-4.6, 3.8], [-5.2, 3.8]]),
       Occluder("occ5", [[3.4, 5.0], [4.4, 5.0], [4.4, 5.8], [3.4, 5.8]])]
base = make_crossing_scenario("arena_cross_off0.6" + (("_" + a.tag) if a.tag else ""), world="map_empty", seed=0,
                              duration=a.duration, centre=(0.0, 0.0),
                              angle_deg=0.0, lateral_offset=0.6, speed=a.ped_speed, t_cross=t_cross,
                              robot_start=(-1.0, y0, 1.5708), robot_goal=(-1.0, goal_y), occluders=occ)
# same skin for both pedestrians (Arena actor1), appearance is NOT a cue in these scenes
for p in base.pedestrians:
    p.skin = "arena_actor1"
base.camera.h_fov_deg, base.camera.min_depth, base.camera.max_depth = 87.0, 0.3, 7.0   # sensing range = axial depth z
A, B = mirror_pair(base)
for s in (A, B):
    p = os.path.join(out, "%s.yaml" % s.scenario_id)
    dump_scenario(s, p)
    d = yaml.safe_load(open(p))
    if a.vref:
        d["design"] = {"vref": a.vref, "d_pre": a.d_pre, "t_lag": a.t_lag, "robot_y0": y0,
                       "t_cross": "t_lag + (|y0| - d_pre) / vref"}
    d["arena"] = {"offset": OFFSET, "world": "map_empty", "dummy_goal": [0.2, 0.2],
                  "note": "robot/pedestrian/occluder coordinates are local; world = local + offset"}
    yaml.safe_dump(d, open(p, "w"), sort_keys=False)
    print("wrote", p)
