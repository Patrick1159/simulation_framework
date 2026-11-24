#!/usr/bin/env python3
"""Per-map mirrored crossing scenes (A: continue, B: turn back) for the standard Arena maps, ONE hand-picked route per map (2026-11-07,
task B of reviews/arena_eval_alignment.md). Same builder and conventions as make_scenes.py (scene frame local, world = local + arena.offset,
robot drives along local +y at x=-1 or along +x at y=-1, pedestrians cross along the other axis; t_cross = t_lag + (d - d_pre)/vref).
  PYTHONPATH=<scot_bench>/src python3 make_map_scenes.py OUT_DIR [--maps arena_corridor,...] [--vref 1.2] --maps-root <worlds dir or scratch copy>
The pedestrian speed is capped so that the pedestrians START inside the free band across the route (`reach = speed * t_cross <= W`, W = free
half-width at the crossing centre, clearance 0.45 m): the primitive starts every pedestrian at constant speed `speed*t_cross` away from the
crossing centre, so a narrow space forces a short run-up and/or a slower pedestrian (see ROUTES comments and docker/arena/README.md).
Occluders of the map_empty layout are kept where their centre has >= 1.0 m clearance in the map (others dropped). This is the manual route set
for the harness bring-up; the seed-wise scene sampler is a separate component.
Pre-roll (2026-11-08): a pedestrian whose designed pose at GO is visible from the robot start pose gets a `pre_roll` (sample_scenes.py docstring);
it must stay on free map space (clearance 0.45 m). A route where the backwards extended path leaves the free space (a corridor as narrow as
arena_corridor: the crossing starts at the wall) cannot satisfy the rule: it is reported and its files are NOT (re)written."""
import argparse
import math
import os
import sys

import numpy as np
import yaml

from scot_bench.scenario import Occluder, dump_scenario, make_crossing_scenario, mirror_pair
from scot_bench.validator import PreRollInfeasible, required_pre_rolls, validate_scenario, with_pre_rolls

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import map_check as mc  # noqa: E402

# route: crossing centre in WORLD coordinates, heading of the robot (deg: 90 = +y, 0 = +x), run-up d before the crossing line [m],
# goal distance beyond it, robot lane (local lateral coordinate, -1 as in map_empty), speed cap of the pedestrians [m/s]
ROUTES = {
    # 30 x 23 m open box (shipped). Robot y -10 -> +6 at x=0 (world 14), crossing at (15,12): the v1.2 pilot geometry.
    "map_empty": dict(centre=(15.0, 12.0), heading=90, d=10.0, goal=6.0, cap=1.2, lane=-1.0),
    # central hall is a furniture maze (blocks x -10..-6.5, x -4..3): route up the 1.6 m wide channel between them at x=-5.75, crossing line y=5.5
    # along x in the 1.2-1.9 m wide band north of the blocks (ped lines y=5.2/5.8 keep 0.3 m clearance: marginal)
    "arena_hospital_small": dict(centre=(-4.75, 5.5), heading=90, d=10.0, goal=4.5, cap=1.2, lane=-1.0),
    # 29.6 x 4.4 m corridor (x -16.3..13.3, y -2.1..2.3): route along x at y=-0.9, centre of the pedestrians' short line (0.1) mid-corridor.
    # Only a 5 m run-up fits (reach 1.9 m) and the pedestrians are slow: the crossing primitive barely fits a corridor of this width.
    "arena_corridor": dict(centre=(-6.0, 0.1), heading=0, d=5.0, goal=6.0, cap=1.2, lane=-1.0),
    # two 16 x 16 m rooms joined by an 8 m wide, 31 m long corridor (x -4..4): route at x=-1 from the corridor (y 12) into the top room (y 15.1..31.1),
    # crossing line y=22 across the room (x -8..8): reach 7.5 m forces the pedestrians to 1.0 m/s at d = 10 m.
    "arena_rooms1": dict(centre=(0.0, 22.0), heading=90, d=10.0, goal=6.0, cap=1.2, lane=-1.0),
}
OCC = [("occ1", [[1.6, -2.0], [2.6, -2.0], [2.6, -1.0], [1.6, -1.0]]),
       ("occ2", [[-5.8, -2.4], [-4.8, -2.4], [-4.8, -1.6], [-5.8, -1.6]]),
       ("occ3", [[5.0, 3.4], [6.2, 3.4], [6.2, 4.0], [5.0, 4.0]]),
       ("occ4", [[-5.2, 3.2], [-4.6, 3.2], [-4.6, 3.8], [-5.2, 3.8]]),
       ("occ5", [[3.4, 5.0], [4.4, 5.0], [4.4, 5.8], [3.4, 5.8]])]


def rot(p, heading):
    """local layout is authored for heading +y (90); rotate it for heading +x (0) by -90 deg: (x, y) -> (y, -x)"""
    return [p[1], -p[0]] if heading == 0 else [p[0], p[1]]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--maps", default=",".join(ROUTES))
    ap.add_argument("--maps-root", default=mc.DEFAULT_ROOT)
    ap.add_argument("--vref", type=float, default=1.2)
    ap.add_argument("--t-lag", type=float, default=0.75)
    ap.add_argument("--d-pre", type=float, default=2.5)
    ap.add_argument("--ped-speed", type=float, default=1.2)
    ap.add_argument("--robot-radius", type=float, default=0.25)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    for mp in a.maps.split(","):
        R = ROUTES[mp]
        m = mc.load(mp, a.maps_root)
        cx, cy = R["centre"]
        hx = math.cos(math.radians(R["heading"])); hy = math.sin(math.radians(R["heading"]))
        nx, ny = -hy, hx
        W = min(_run(m, (cx, cy), (nx, ny), 0.45), _run(m, (cx, cy), (-nx, -ny), 0.45))
        t_cross = a.t_lag + (R["d"] - a.d_pre) / a.vref
        speed = min(R["cap"], a.ped_speed, math.floor(W / t_cross * 20) / 20.0)
        reach = speed * t_cross
        if speed < 0.5 or reach > W + 1e-6:
            sys.exit("%s: pedestrians cannot start inside the free band (W %.2f, t_cross %.2f)" % (mp, W, t_cross))
        lane = R["lane"]
        start = rot([lane, -R["d"]], R["heading"]) + [math.radians(R["heading"])]
        goal = rot([lane, R["goal"]], R["heading"])
        angle = 0.0 if R["heading"] == 90 else 90.0
        occ = []
        for oid, poly in OCC:
            poly_l = [rot(p, R["heading"]) for p in poly]
            c = np.mean(poly_l, 0) + np.array(R["centre"])
            if m.clearance(*c) >= 1.0 and abs(c[0] - cx) + abs(c[1] - cy) > 1.5:
                occ.append(Occluder(oid, poly_l))
        # after the event A keeps walking (actors have no collision: they would walk into a wall) and trajectories are held at the last sample:
        # end the script while the far end point is still inside the free band (map_empty: the pilot value t_cross + 14)
        dur_after = min(14.0, (W - 0.2) / speed)
        sid = "arena_cross_%s_v%g" % (mp, a.vref)
        base = make_crossing_scenario(sid, world=mp, seed=0, duration=t_cross + dur_after, centre=(0.0, 0.0), angle_deg=angle,
                                      lateral_offset=0.6, speed=speed, t_cross=t_cross, robot_start=tuple(start), robot_goal=tuple(goal), occluders=occ)
        for p in base.pedestrians:
            p.skin = "arena_actor1"
        base.camera.h_fov_deg, base.camera.min_depth, base.camera.max_depth = 87.0, 0.3, 7.0
        try:
            pre = required_pre_rolls(base, free_fn=lambda xy: np.array([m.clearance(p[0] + cx, p[1] + cy) >= 0.45 for p in np.asarray(xy, float)]))
        except PreRollInfeasible as e:
            print("INFEASIBLE %s: %s (no scene written; the existing file, if any, is rejected by the validator)" % (mp, e))
            continue
        base = with_pre_rolls(base, pre)
        rep = validate_scenario(base)
        if not rep.ok:
            sys.exit("%s: %s" % (mp, rep))
        A, B = mirror_pair(base)
        for s in (A, B):
            fp = os.path.join(a.out, "%s.yaml" % s.scenario_id)
            dump_scenario(s, fp)
            d = yaml.safe_load(open(fp))
            d["design"] = {"vref": a.vref, "d_pre": a.d_pre, "t_lag": a.t_lag, "run_up_d": R["d"], "ped_speed": speed, "free_halfwidth_W": W,
                           "reach": reach, "pre_roll": {str(k): v for k, v in pre.items()}, "t_cross": "t_lag + (d - d_pre) / vref", "heading_deg": R["heading"]}
            d["arena"] = {"offset": [cx, cy], "map": mp, "world": mp, "dummy_goal": _dummy_goal(m, (cx, cy)),
                          "note": "robot/pedestrian/occluder coordinates are local; world = local + offset; map frame = world frame"}
            yaml.safe_dump(d, open(fp, "w"), sort_keys=False)
            print("wrote", fp, "| W %.2f t_cross %.2f speed %.2f reach %.2f occluders %d" % (W, t_cross, speed, reach, len(occ)))


def _run(m, c, d, need, step=0.1, maxl=60):
    s = 0.0
    while s < maxl and m.clearance(c[0] + d[0] * s, c[1] + d[1] * s) >= need:
        s += step
    return s - step


def _dummy_goal(m, c):
    """Arena's dummy goal: a free cell INSIDE the map, off the route and >= 8 m from the crossing centre (reaching the Arena goal resets the
    world; MBF is killed anyway). Picks the free cell with clearance >= 0.5 m that is farthest from the route centre within 25 m."""
    best, bd = None, -1.0
    x0, x1, y0, y1 = m.bounds()
    for x in np.arange(x0 + 1, x1, 1.0):
        for y in np.arange(y0 + 1, y1, 1.0):
            dd = math.hypot(x - c[0], y - c[1])
            if m.clearance(x, y) >= 0.5 and 8.0 <= dd <= 25.0 and dd > bd:
                best, bd = (float(x), float(y)), dd
    return list(best) if best else [float(c[0]), float(c[1])]


if __name__ == "__main__":
    main()
