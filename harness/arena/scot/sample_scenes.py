#!/usr/bin/env python3
"""Per-seed scene sampler for the SCOT mirrored crossing in Arena (Task A of the Arena-alignment plan).

  PYTHONPATH=<scot_bench>/src python3 sample_scenes.py OUT_DIR --map map_empty --seeds 1 2 3 [--vref 1.2] [--skins arena_actor1,arena_actor2]

From (map, seed) it deterministically samples ONE crossing scene and writes it for both variants (A_continue, B_turn_back); A and B share
every sampled value, only `variant` differs (the RNG is seeded from (map, seed) and never sees the variant). Per variant two files:
  <scenario_id>.yaml   scot_bench scene (validator, labeler, metrics, arena_scene_node) incl. `sampled:` (seed + all values) and
                       `arena:` (offset, occluder name map, `occluders_by: arena`)
  <scenario_id>.json   Arena scenario JSON (robots[0].start/goal, obstacles.static with Arena models, obstacles.dynamic=[]) plus the
                       extra top-level block `scot_crossing` (ignored by Arena's loader, read by us). Copied into
                       simulation-setup/worlds/<map>/scenarios/ by the run script and selected through dynamic_reconfigure.
Local frame: crossing centre (0,0), robot drives +y; world = local + arena.offset (translation only).

Distributions (all uniform, ranges are CLI-overridable constants below):
  ped speed U[1.0,1.4] m/s (one speed for the pair: the crossing primitive has one) | crossing angle U[-25,25] deg |
  lateral offset U[0.55,1.0] m (>= 2 x ped radius) | t_cross = t_lag + (|y0|-d_pre)/vref + U[-0.5,0.5] s (t_lag 0.75, d_pre 2.5) |
  robot start x = -1+U[-0.3,0.3], along-route y0 = -10+U[-1,1], yaw = heading to goal + U[-0.1,0.1] rad, goal fixed (-1,6) |
  skins: each pedestrian drawn uniformly from --skins | occluders: with probability p_block (0.7) a blocking occluder is sampled
  (rejection sampling until the nominal robot (v_ref, straight line) loses sight of >= 1 pedestrian for 0.6..3 s before the event),
  otherwise none; plus n_extra ~ U{1,3} clutter models that must NOT occlude (< 0.05 s). Blocker and clutter model uniform over the `occludes` models of
  static_models.json (shelf, pallet2, pallet_jack_3, warehouse_shelf: solid >= 1.1 m; low models would be solid polygons for the labeler); yaw U[0,2pi) (clutter) / U[0,pi) (blocker).
Pre-roll (2026-11-08): no pedestrian may stand in view before it moves. The script clock t = 0 is the robot's GO; a pedestrian whose pose P(0) is
  visible from the robot start pose (axial depth <= max_depth, |bearing| <= h_fov/2: scot_bench.labeler.ped_visibility, the one visibility
  definition) gets a `pre_roll` = the smallest time such that P(-pre_roll), its own path extended backwards at its constant speed, is invisible
  (scot_bench.validator.required_pre_rolls); it walks from there before GO and is at P(0) exactly at GO, so t_cross and the crossing geometry are
  unchanged. The extended path must stay on map free space (MAP_MARGIN), else the seed is rejected (RuntimeError, like any other infeasibility);
  the pre-roll path is part of the keep-out for occluders. `sampled.pre_roll` records {ped id: seconds}; the validator re-checks the pre-go
  visibility of the final scene (kind `visible_before_motion`).
Constraints (rejection): occluder footprint >= 0.9 m from the robot route, >= 0.55 m from both pedestrian trajectories (A and B), >= 0.4 m
  from other occluders, all footprints and the whole pedestrian trajectories / robot route on map free space with margin (distance transform
  of the Arena map png/yaml), robot start/goal free; the scot_bench validator must accept both variants.
LIBRARY MODE (2026-11-08, spec_motion_library.md): ``--library`` samples continuous scripted-pedestrian episodes from the motion library
(scot_bench.motion_episode: waypoint graph, primitives P1-P8, labels, pre-run survivability) instead of the mirrored crossing; one scene per (map, seed),
world-frame coordinates, `timed` pedestrian trajectories the scene node replays exactly:
  PYTHONPATH=<scot_bench>/src python3 sample_scenes.py OUT_DIR --library --map arena_rooms1 --seeds 1 2 3 [--s-range 2 6] --maps-root <worlds dir>
``--s-range lo hi`` resamples (new salt) until the pre-run difficulty (survivability, 0-10) is inside: exposes the stratification, does not fix a design.
Maps: MAPS below (offset, site, goal, dummy goal); a map is plugged in by adding a profile whose route is free along +y; the map image
  comes from --maps-root/<map>/{map.png,map.yaml} (default: <this dir>/maps, copies of simulation-setup/worlds/<map>/map/).
"""
import argparse
import json
import math
import os
import sys
import zlib

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt

from scot_bench import geometry as geo
from scot_bench.labeler import FovParams, ped_visibility
from scot_bench.scenario import dump_scenario, make_crossing_scenario, mirror_pair, Occluder, scenario_from_dict
from scot_bench.trajectory import build_trajectories, crossing_geometry
from scot_bench.validator import PreRollInfeasible, required_pre_rolls, validate_scenario, with_pre_rolls

HERE = os.path.dirname(os.path.abspath(__file__))
MAPS = {   # offset: world = local + offset; goal/start in local coords; dummy_goal: world, inside the wall (Arena must never reach it)
    "map_empty": dict(offset=[15.0, 12.0], goal=[-1.0, 6.0], route_x=-1.0, y0_nominal=-10.0, dummy_goal=[0.2, 0.2]),
}
RANGES = dict(speed=(1.0, 1.4), angle_deg=(-25.0, 25.0), lateral_offset=(0.55, 1.0), t_jitter=(-0.5, 0.5),
              start_x=(-0.3, 0.3), start_y0=(-1.0, 1.0), start_yaw=(-0.1, 0.1))
ROBOT_R, PED_R = 0.25, 0.25   # robot disc radius = planner settings.yaml robot_radius (scot_disc; 0.3 for the Jackal queue), GT pedestrian radius
MIN_ROUTE_CLEAR, MIN_PED_CLEAR, MIN_OCC_GAP, MAP_MARGIN = 0.9, 0.55, 0.4, 0.45


class MapGrid:
    """Occupancy of an Arena map (ROS map_server convention: negate 0, free if p < free_thresh)."""

    def __init__(self, root, name):
        d = os.path.join(root, name)
        y = yaml.safe_load(open(os.path.join(d, "map.yaml")))
        g = np.array(Image.open(os.path.join(d, y["image"])).convert("RGBA").convert("L"), float)
        p = (255.0 - g) / 255.0 if not y.get("negate", 0) else g / 255.0
        self.free = p < y["free_thresh"]
        self.res, self.origin, self.h = float(y["resolution"]), y["origin"], g.shape[0]
        self.dist = distance_transform_edt(self.free) * self.res          # distance to the nearest non-free cell [m]

    def clearance(self, xy):
        """distance to the nearest non-free cell at world points (N,2); 0 outside the map"""
        xy = np.atleast_2d(np.asarray(xy, float))
        c = np.floor((xy[:, 0] - self.origin[0]) / self.res).astype(int)
        r = self.h - 1 - np.floor((xy[:, 1] - self.origin[1]) / self.res).astype(int)
        ok = (c >= 0) & (c < self.dist.shape[1]) & (r >= 0) & (r < self.dist.shape[0])
        out = np.zeros(len(xy))
        out[ok] = self.dist[r[ok], c[ok]]
        return out


def load_models(path=None):
    d = json.load(open(path or os.path.join(HERE, "static_models.json")))
    return {k: v for k, v in d["models"].items() if v.get("usable", True)}


def place(poly, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    p = np.asarray(poly, float)
    return np.stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]], 1)


def poly_dist(a, b):
    """distance between two convex-ish polygons (0 if they overlap): vertices to edges both ways"""
    def d(P, Q):
        return min(float(geo.points_polygon_distance(P, Q).min()), 1e9)
    if geo.points_in_polygon(a, b).any() or geo.points_in_polygon(b, a).any():
        return 0.0
    return min(d(a, b), d(b, a))


def line_clear(poly, pts):
    return float(geo.points_polygon_distance(np.asarray(pts, float), poly).min())


def nominal_robot(start, goal, vref, t_lag, t):
    s = np.array(start[:2]); g = np.array(goal[:2]); L = np.linalg.norm(g - s); u = (g - s) / L
    sd = np.clip(vref * (t - t_lag), 0.0, L)
    return s[None, :] + sd[:, None] * u[None, :], math.atan2(u[1], u[0])


def occlusion_seconds(scn_a, occ_polys, vref, t_lag, fov, pre=3.0):
    """nominal (v_ref straight line) seconds each pedestrian is in the FOV but blocked by a polygon, in [t_event-pre, t_event]"""
    trajs = build_trajectories(scn_a)
    c = next(iter(scn_a.crossings.values())); te = crossing_geometry(c)["t_event"]
    t = np.arange(max(0.0, te - pre), te + 1e-9, 0.05)
    cam_xy, yaw = nominal_robot(scn_a.robot.start, scn_a.robot.goal, vref, t_lag, t)
    cam_xy = cam_xy + 0.18 * np.array([math.cos(yaw), math.sin(yaw)])[None, :]       # depth camera ~0.18 m ahead of base_link
    gt = {pid: (tr.t, tr.xy) for pid, tr in trajs.items()}
    vis = ped_visibility(gt, t, cam_xy, np.full(len(t), yaw), [("o%d" % i, p) for i, p in enumerate(occ_polys)], fov,
                         {p.id: p.radius for p in scn_a.pedestrians})
    dt = 0.05
    return {pid: float((v[0] & v[1]).sum() * dt) for pid, v in vis.items()}


def sample_scene(map_name, seed, vref, models, skins, grid, p_block=0.7, t_lag=0.75, d_pre=2.5, max_tries=400):
    prof = MAPS[map_name]
    off = np.array(prof["offset"], float)
    rng = np.random.default_rng([int(seed), zlib.crc32(map_name.encode())])       # never sees the variant
    U = lambda k: float(rng.uniform(*RANGES[k]))
    v = dict(seed=int(seed), map=map_name, vref=float(vref), t_lag=t_lag, d_pre=d_pre)
    v["ped_speed"] = U("speed"); v["angle_deg"] = U("angle_deg"); v["lateral_offset"] = U("lateral_offset")
    v["t_jitter"] = U("t_jitter")
    y0 = prof["y0_nominal"] + U("start_y0"); x0 = prof["route_x"] + U("start_x")
    goal = list(prof["goal"])
    head = math.atan2(goal[1] - y0, goal[0] - x0)
    v["robot_start"] = [x0, y0, head + U("start_yaw")]; v["robot_goal"] = goal
    v["t_cross_rule"] = t_lag + (abs(y0) - d_pre) / vref
    v["t_cross"] = v["t_cross_rule"] + v["t_jitter"]
    v["skins"] = [str(rng.choice(skins)), str(rng.choice(skins))]
    v["duration"] = v["t_cross"] + 14.0
    base = make_crossing_scenario("tmp", world=map_name, seed=seed, duration=v["duration"], centre=(0.0, 0.0), angle_deg=v["angle_deg"],
                                  lateral_offset=v["lateral_offset"], speed=v["ped_speed"], t_cross=v["t_cross"],
                                  robot_start=tuple(v["robot_start"]), robot_goal=tuple(goal), occluders=[])
    base.camera.h_fov_deg, base.camera.min_depth, base.camera.max_depth = 87.0, 0.3, 7.0
    fov = FovParams(87.0, 0.3, 7.0)
    try:    # pre-roll so that no pedestrian waits in view (no occluders yet: conservative, occluders can only hide more)
        pre = required_pre_rolls(base, free_fn=lambda xy: grid.clearance(np.asarray(xy, float) + off) >= MAP_MARGIN)
    except PreRollInfeasible as e:
        raise RuntimeError("seed %d: %s" % (seed, e))
    v["pre_roll"] = {str(k): float(x) for k, x in pre.items()}
    base = with_pre_rolls(base, pre)
    A, B = mirror_pair(base)
    tr_a, tr_b = build_trajectories(A, with_pre_roll=True), build_trajectories(B, with_pre_roll=True)
    # map checks: pedestrian paths (both variants) and the robot route on free space
    route = np.stack([np.linspace(x0, goal[0], 80), np.linspace(y0, goal[1], 80)], 1)
    te = crossing_geometry(A.crossings["c1"])["t_event"]
    ped_pts = np.concatenate([tr.xy[tr.t <= te + 5.0] for tr in list(tr_a.values()) + list(tr_b.values())])   # until 5 s after the event (afterwards they walk off scene)
    v["map_ok"] = bool(grid.clearance(ped_pts + off).min() >= MAP_MARGIN and grid.clearance(route + off).min() >= ROBOT_R + 0.2)
    v["map_min_clearance_ped_path"] = float(grid.clearance(ped_pts + off).min())
    # scene horizon: the pedestrians keep walking after the event and would leave the map; end the scene before the first sample whose
    # clearance drops below the margin (the harness checks the pedestrian path over the whole scene duration), but never before t_event + 5 s
    t_bad = np.inf
    for tr in list(tr_a.values()) + list(tr_b.values()):
        bad = np.nonzero(grid.clearance(tr.xy + off) < MAP_MARGIN)[0]
        if len(bad):
            t_bad = min(t_bad, float(tr.t[bad[0]]))
    v["t_leave_map"] = None if not np.isfinite(t_bad) else t_bad
    v["duration"] = float(math.floor(min(v["duration"], t_bad - 0.1) / 0.05) * 0.05)
    if v["duration"] < te + 5.0:
        raise RuntimeError("seed %d: pedestrians leave the map at t=%.1f s, before t_event+5 s (%.1f s)" % (seed, t_bad, te + 5.0))
    if not v["map_ok"]:
        raise RuntimeError("seed %d: pedestrian paths (to t_event+5 s) / robot route leave the free space of %s (clearance ped %.2f)"
                           % (seed, map_name, v["map_min_clearance_ped_path"]))
    names = sorted(models)
    tall = [n for n in names if models[n].get("occludes", True)]
    keep_out = [route] + [tr.xy for tr in list(tr_a.values()) + list(tr_b.values())]
    ped_xy = np.concatenate([tr.xy for tr in list(tr_a.values()) + list(tr_b.values())])

    def candidate(region, yaw_hi, pool=None):
        m = str(rng.choice(pool or tall)); x = float(rng.uniform(region[0], region[1])); y = float(rng.uniform(region[2], region[3]))
        yaw = float(rng.uniform(0.0, yaw_hi))
        return dict(model=m, x=x, y=y, yaw=yaw, poly=place(models[m]["polygon"], x, y, yaw))

    def feasible(c, placed):
        p = c["poly"]
        if line_clear(p, route) < MIN_ROUTE_CLEAR or line_clear(p, ped_xy) < MIN_PED_CLEAR:
            return False
        if grid.clearance(p + off).min() < MAP_MARGIN or grid.clearance(((p.mean(0)) + off)[None, :])[0] < MAP_MARGIN:
            return False
        if geo.points_in_polygon(np.array([v["robot_start"][:2], goal]), p).any():
            return False
        return all(poly_dist(p, q["poly"]) >= MIN_OCC_GAP for q in placed)

    placed, tries, blocking = [], 0, None
    want_block = bool(rng.random() < p_block)
    v["occlusion_target"] = "blocking" if want_block else "clear"
    if want_block:
        while tries < max_tries and not placed:
            tries += 1
            c = candidate((-3.5, 4.5, -5.0, 1.0), math.pi)
            if not feasible(c, []):
                continue
            sec = occlusion_seconds(A, [c["poly"]], vref, t_lag, fov)
            if 0.6 <= max(sec.values()) <= 3.0:
                c["role"] = "blocker"; c["nominal_occlusion_s"] = sec; placed.append(c)
        if not placed:
            v["occlusion_target"] = "clear (blocker search failed after %d tries)" % tries
    n_extra = int(rng.integers(1, 4)); tries2 = 0
    while len(placed) < n_extra + (1 if placed else 0) and tries2 < max_tries:
        tries2 += 1
        c = candidate((-7.0, 7.0, -8.0, 8.0), 2 * math.pi)
        if not feasible(c, placed):
            continue
        sec = occlusion_seconds(A, [c["poly"]], vref, t_lag, fov)
        if max(sec.values()) >= 0.05:
            continue
        c["role"] = "clutter"; c["nominal_occlusion_s"] = sec; placed.append(c)
    allsec = occlusion_seconds(A, [c["poly"] for c in placed], vref, t_lag, fov) if placed else {p.id: 0.0 for p in A.pedestrians}
    v["nominal_occlusion_s_all"] = {str(k): float(x) for k, x in allsec.items()}
    for i, c in enumerate(placed):
        c["id"] = "occ%d" % (i + 1)
    return v, placed, off, prof


def build_outputs(v, placed, off, prof, models, outdir, variant_ids=("A", "B")):
    sid = "arena_%s_v%g_s%d" % (v["map"], v["vref"], v["seed"])
    occ = [Occluder(c["id"], c["poly"].round(4).tolist()) for c in placed]
    base = make_crossing_scenario(sid, world=v["map"], seed=v["seed"], duration=v["duration"], centre=(0.0, 0.0), angle_deg=v["angle_deg"],
                                  lateral_offset=v["lateral_offset"], speed=v["ped_speed"], t_cross=v["t_cross"],
                                  robot_start=tuple(v["robot_start"]), robot_goal=tuple(v["robot_goal"]), occluders=occ)
    base.camera.h_fov_deg, base.camera.min_depth, base.camera.max_depth = 87.0, 0.3, 7.0
    for p, sk in zip(base.pedestrians, v["skins"]):
        p.skin = sk
    base = with_pre_rolls(base, {int(k): x for k, x in v["pre_roll"].items()})
    pair = mirror_pair(base)
    files = []
    for s in pair:
        rep = validate_scenario(s)
        if not rep.ok:
            raise RuntimeError("%s rejected by the validator: %s" % (s.scenario_id, rep))
        d = s.to_dict()
        d["design"] = {"vref": v["vref"], "d_pre": v["d_pre"], "t_lag": v["t_lag"], "robot_y0": v["robot_start"][1],
                       "t_cross": "t_lag + (|y0| - d_pre) / vref + t_jitter", "t_cross_rule": v["t_cross_rule"], "t_jitter": v["t_jitter"]}
        names = {c["id"]: "scot_%s" % c["id"] for c in placed}
        d["arena"] = {"offset": [float(x) for x in off], "world": v["map"], "dummy_goal": prof["dummy_goal"], "occluders_by": "arena",
                      "occluder_names": names,
                      "note": "robot/pedestrian/occluder coordinates are local; world = local + offset; occluders are spawned by Arena's task generator from obstacles.static"}
        d["sampled"] = dict(v, occluders=[dict(id=c["id"], model=c["model"], x=c["x"], y=c["y"], yaw=c["yaw"], role=c["role"],
                                               nominal_occlusion_s={str(k): x for k, x in c["nominal_occlusion_s"].items()}) for c in placed])
        arena = {"robots": [{"start": [v["robot_start"][0] + off[0], v["robot_start"][1] + off[1], v["robot_start"][2]],
                             "goal": [prof["dummy_goal"][0], prof["dummy_goal"][1], 0.0]}],
                 "obstacles": {"static": [{"name": names[c["id"]], "model": c["model"], "pos": [round(c["x"] + off[0], 4), round(c["y"] + off[1], 4), round(c["yaw"], 4)]}
                                          for c in placed], "dynamic": []},
                 "scot_crossing": {"variant": d["crossings"]["c1"]["variant"], "seed": v["seed"], "centre": [float(x) for x in off],
                                   "angle_deg": v["angle_deg"], "lateral_offset": v["lateral_offset"], "speed": v["ped_speed"],
                                   "t_cross": v["t_cross"], "t_jitter": v["t_jitter"], "skins": v["skins"],
                                   "true_goal": [v["robot_goal"][0] + off[0], v["robot_goal"][1] + off[1]],
                                   "frame": "world = local + offset; centre is the world position of the local crossing centre",
                                   "scene_yaml": s.scenario_id + ".yaml"}}
        yp, jp = (os.path.join(outdir, s.scenario_id + ext) for ext in (".yaml", ".json"))
        yaml.safe_dump(d, open(yp, "w"), sort_keys=False)
        json.dump(arena, open(jp, "w"), indent=1)
        files += [yp, jp]
    return files


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--map", default="map_empty")
    ap.add_argument("--seeds", type=int, nargs="+", required=True)
    ap.add_argument("--vref", type=float, default=1.2)
    ap.add_argument("--skins", default="arena_actor1,arena_actor2", help="comma list of skin ids (arena_<dynamic entity dir>)")
    ap.add_argument("--maps-root", default=os.path.join(HERE, "maps"))
    ap.add_argument("--models", default=None, help="static_models.json (default: next to this script)")
    ap.add_argument("--p-block", type=float, default=0.7)
    ap.add_argument("--library", action="store_true", help="motion-library episodes (continuous scripted pedestrians) instead of the mirrored crossing")
    ap.add_argument("--s-range", type=float, nargs=2, default=None, help="library mode: keep episodes whose pre-run difficulty (0-10) is in [lo, hi]")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    if a.library:
        from scot_bench.motion_episode import dump_episode, sample_episode
        for sd in a.seeds:
            ep = sample_episode(a.map, sd, a.maps_root, vref=a.vref, s_range=tuple(a.s_range) if a.s_range else None)
            print("wrote", dump_episode(ep, a.out), "| primitives", ep.notes["plan"], "| S %.2f difficulty %.2f | encounters %d" % (
                ep.survivability["S"], ep.survivability["difficulty_0_10"], ep.labels["encounters_robot"]))
        return
    grid, models, skins = MapGrid(a.maps_root, a.map), load_models(a.models), a.skins.split(",")
    for sd in a.seeds:
        v, placed, off, prof = sample_scene(a.map, sd, a.vref, models, skins, grid, p_block=a.p_block)
        for f in build_outputs(v, placed, off, prof, models, a.out):
            print("wrote", f)
        print("seed %d: speed %.2f angle %.1f offset %.2f t_cross %.2f start (%.2f,%.2f) occ %s target %s nominal_occl %s" % (
            sd, v["ped_speed"], v["angle_deg"], v["lateral_offset"], v["t_cross"], v["robot_start"][0], v["robot_start"][1],
            [(c["model"], c["role"]) for c in placed], v["occlusion_target"], v["nominal_occlusion_s_all"]))


if __name__ == "__main__":
    main()
