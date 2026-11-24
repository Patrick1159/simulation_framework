"""Episode sampler of the motion library (spec_motion_library.md task 4): one scene per (map, seed).

    ep = sample_episode("arena_rooms1", seed=3, maps_root=...)      # -> Episode(scene dict, labels, survivability, notes)
    dump_episode(ep, "out_dir")                                     # -> out_dir/<scenario_id>.yaml

Deterministic from (map, seed) (and the salt used by the survivability stratification). Frame: WORLD (scene offset [0, 0]); the scene yaml carries
``arena.map`` so the harness resolves the same occupancy map. What is sampled, in this order:
  1. static occluders (map_empty only: 1-3 boxes, the other maps bring their own walls / furniture), then the waypoint graph on map U occluders;
  2. robot start / goal: straight segment 9-14 m on free space (clearance >= robot radius + 0.45 m), yaw = heading; the NOMINAL robot path is that segment at
     v_ref after the start-up lag t_lag (0.75 s measured; the reference path the trigger publishes is the same segment);
  3. pedestrian count n (map profile), primitive mix: 1-2 robot-relevant pedestrians (P7 / P6; the corridor profile only P6), with probability 0.5 (corridor: 1.0) one pair
     (P8 follow / group / ped-ped cross), the rest from P1-P5 with weights P1 .10, P2 .20, P3 .15, P4 .25, P5 .30 (P1 at most once: the tracker-loading
     primitives P2-P5 and P8 are the majority by construction);
  4. every candidate pedestrian (pair) is added only if the validator accepts the partial scene (routes on free space, onset <= GO, invisible pre-go pose,
     no ped-ped interpenetration / undesignated near passes, robot keep-out, standing only in designed dwells, GT velocity).
Derived labels per episode (not generated; nominal robot = straight line at v_ref): Francis categories (frontal approach / overtaking / parallel /
intersection / perpendicular / blind corner), Euro NCAP style origin side (near = right of the robot, far = left, longitudinal), turn / stop / pair counts,
occlusion fraction, plus the pre-run survivability ``score_scenario`` (S, difficulty 0-10).
The final sampling design (which strata, how many per cell) belongs to the Arena-aligned protocol (reviews/arena_eval_alignment.md): ``s_range`` only exposes
stratification by survivability difficulty.
"""
import math
import os
import zlib
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np
import yaml

from . import motion as mo
from . import motion_library as ml
from .labeler import FovParams, fov_mask, ped_visibility
from .scenario import CAMERA_AHEAD, Occluder, scenario_from_dict
from .survivability import load_map, score_scenario, static_clearance_fn
from .trajectory import build_trajectories
from .validator import validate_scenario
from .waypoint_graph import WaypointGraph, free_bounds

VERSION = "motion-library-1"
ROBOT_R, PED_R = 0.25, 0.25
ROBOT_CLEAR = ROBOT_R + 0.45
T_LAG = 0.75              # [s] measured start-up lag (README: 0.74 s)
SKINS = ("arena_actor1", "arena_actor2")
PROFILES = {
    "map_empty": dict(n=(4, 7), boxes=(1, 3), rr=("P6", "P7")),
    "arena_rooms1": dict(n=(3, 6), boxes=(0, 0), rr=("P6", "P7")),
    "arena_hospital_small": dict(n=(3, 6), boxes=(0, 0), rr=("P6", "P7")),
    "arena_corridor": dict(n=(3, 4), boxes=(0, 0), rr=("P6",), pair_p=1.0),   # 4.4 m wide: only P6 (a crossing starts at the wall), always one pair (P8)
}
SINGLE_W = {"P1": 0.10, "P2": 0.20, "P3": 0.15, "P4": 0.25, "P5": 0.30}


@dataclass
class Episode:
    scene: dict
    labels: dict
    survivability: dict
    notes: dict = field(default_factory=dict)
    scn: object = None


def _round_dt(x, dt=0.05):
    return math.floor(x / dt + 1e-9) * dt


# ------------------------------------------------------------------------------------------------ robot, occluders
def _sample_robot(rng, graph, clear_fn, tries=600):
    nodes = graph.nodes
    ok = [i for i in range(graph.n) if graph.clearance[i] >= ROBOT_CLEAR + 0.1]
    for _ in range(tries):
        p = nodes[int(rng.choice(ok))] + rng.uniform(-0.4, 0.4, 2)
        ang = float(rng.uniform(0, 2 * math.pi))
        L = float(rng.uniform(9.0, 14.0))
        q = p + L * np.array([math.cos(ang), math.sin(ang)])
        pts = p[None, :] + np.linspace(0, 1, int(L / 0.1) + 1)[:, None] * (q - p)[None, :]
        if float(np.min(clear_fn(pts))) >= ROBOT_CLEAR:
            return p, q, ang
    raise RuntimeError("no free straight 9-14 m robot route")


def _sample_boxes(rng, occ, n, p0, p1):
    polys = []
    x0, x1, y0, y1 = free_bounds(occ)
    seg = p1 - p0
    for _ in range(300):
        if len(polys) >= n:
            break
        c = np.array([rng.uniform(x0, x1), rng.uniform(y0, y1)])
        w, h, yaw = rng.uniform(0.6, 1.4), rng.uniform(0.6, 1.4), rng.uniform(0, math.pi)
        if occ.signed_clearance(c[None, :])[0] < 2.0:
            continue
        t = np.clip(np.dot(c - p0, seg) / np.dot(seg, seg), 0, 1)
        if np.linalg.norm(c - (p0 + t * seg)) < 2.0 or any(np.linalg.norm(c - q.mean(0)) < 2.5 for q in polys):
            continue
        cs, sn = math.cos(yaw), math.sin(yaw)
        corners = np.array([[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]])
        polys.append(c + corners @ np.array([[cs, sn], [-sn, cs]]))
    return polys


# ------------------------------------------------------------------------------------------------ assembling
def _ped_entry(pid, skin, rz: ml.Realized):
    return {"id": pid, "skin": skin, "radius": PED_R,
            "trajectory": {"type": "timed", "t0": round(rz.t0, 4), "dt": 0.05, "xy": np.round(rz.xy, 4).tolist(), "meta": rz.meta}}


def _scene_dict(sid, map_name, seed, duration, start, goal, polys, peds, pairs, extra):
    d = {"scenario_id": sid, "world": map_name, "seed": int(seed), "duration": float(duration), "dt": 0.05,
         "robot": {"start": [float(v) for v in start], "goal": [float(v) for v in goal], "radius": ROBOT_R},
         "camera": {"h_fov_deg": 87.0, "min_depth": 0.3, "max_depth": 7.0, "min_range": 0.3, "max_range": 7.0},
         "limits": {"v_max": 2.0, "a_max": 2.0}, "map_bounds": None,
         "occluders": [{"id": "occ%d" % (i + 1), "polygon": np.round(p, 4).tolist()} for i, p in enumerate(polys)],
         "crossings": {}, "pedestrians": peds}
    if pairs:
        d["pairs"] = pairs
    d.update(extra)
    return d


def _dummy_goal(graph, start, goal):
    mid = (np.asarray(start[:2]) + np.asarray(goal)) / 2
    d = np.linalg.norm(graph.nodes - mid[None, :], axis=1)
    ok = np.nonzero((d >= 8.0) & (d <= 25.0))[0]
    if len(ok) == 0:
        return [float(mid[0]), float(mid[1])]
    i = ok[int(np.argmax(d[ok]))]
    return [float(graph.nodes[i][0]), float(graph.nodes[i][1])]


def sample_episode(map_name: str, seed: int, maps_root: str, vref: float = 1.2, salt: int = 0, max_attempts: int = 100,
                   s_range: Optional[Tuple[float, float]] = None) -> Episode:
    """One episode. ``s_range`` = (lo, hi) on the pre-run difficulty 0-10: attempts with other difficulty are resampled with a new salt (stratification
    exposed, the design of the strata is the protocol's job)."""
    prof = PROFILES[map_name]
    occ = load_map(map_name, maps_root)
    notes = {"attempts": 0}
    for att in range(max_attempts):
        notes["attempts"] = att + 1
        rng = np.random.default_rng([int(seed), zlib.crc32(map_name.encode()), int(salt), att])
        try:
            ep = _try_episode(map_name, seed, occ, maps_root, vref, prof, rng, notes)
        except (ml.NeedLeadIn, mo.PathInfeasible, mo.RouteTooShort, RuntimeError) as e:
            notes["last_error"] = repr(e)[:160]
            continue
        if s_range is not None and not (s_range[0] <= ep.survivability["difficulty_0_10"] <= s_range[1]):
            notes["rejected_by_difficulty"] = notes.get("rejected_by_difficulty", 0) + 1
            continue
        ep.notes = notes
        return ep
    raise RuntimeError("no valid episode for %s seed %d in %d attempts (%s)" % (map_name, seed, max_attempts, notes))


def _try_episode(map_name, seed, occ, maps_root, vref, prof, rng, notes) -> Episode:
    base_clear = static_clearance_fn(occ)
    g0 = WaypointGraph.build(base_clear, free_bounds(occ))
    p0, p1, yaw = _sample_robot(rng, g0, base_clear)
    nbox = int(rng.integers(prof["boxes"][0], prof["boxes"][1] + 1)) if prof["boxes"][1] > 0 else 0
    polys = _sample_boxes(rng, occ, nbox, p0, p1) if nbox else []
    clear_fn = static_clearance_fn(occ, polys)
    graph = WaypointGraph.build(clear_fn, free_bounds(occ)) if polys else g0
    if float(np.min(clear_fn(np.linspace(p0, p1, 100)))) < ROBOT_CLEAR:
        raise RuntimeError("box on the robot route")
    L = float(np.linalg.norm(p1 - p0))
    duration = _round_dt(max(20.0, T_LAG + L / vref + 10.0))
    start = (float(p0[0]), float(p0[1]), float(yaw))
    ctx = ml.Ctx(rng, graph, start, (float(p1[0]), float(p1[1])), vref, T_LAG, duration,
                 polys=[("occ%d" % (i + 1), p) for i, p in enumerate(polys)])
    # ---- plan the mix
    n = int(rng.integers(prof["n"][0], prof["n"][1] + 1))
    n_rr = 1 if n < 4 else int(rng.integers(1, 3))
    prims = [str(rng.choice(prof["rr"])) for _ in range(n_rr)]
    pair = None
    if n - n_rr >= 2 and rng.random() < prof.get("pair_p", 0.5):
        pair = str(rng.choice(["follow", "group", "cross"]))
    n_single = n - n_rr - (2 if pair else 0)
    w = np.array([SINGLE_W[k] for k in SINGLE_W])
    n_p1 = 0
    for _ in range(n_single):
        k = str(rng.choice(list(SINGLE_W), p=w / w.sum()))
        if k == "P1" and n_p1 >= 1:
            k = "P5"
        n_p1 += k == "P1"
        prims.append(k)
    notes["plan"] = prims + ([("pair:" + pair)] if pair else [])
    # ---- add pedestrians one at a time, keeping the partial scene valid
    peds, pairs = [], []
    nxt = [101]

    def candidate_scene(extra_peds, extra_pairs):
        d = _scene_dict("tmp", map_name, seed, duration, start, ctx.goal, polys, peds + extra_peds, pairs + extra_pairs, {})
        return scenario_from_dict(d)

    def try_add(entries, prs):
        scn = candidate_scene(entries, prs)
        rep = validate_scenario(scn, clearance_fn=clear_fn)
        return rep.ok, rep

    for prim in prims + ([("pair:" + pair)] if pair else []):
        done = False
        for it in range(12):
            try:
                if isinstance(prim, str) and prim.startswith("pair:"):
                    kinds = [pair] + [k for k in ("follow", "group", "cross") if k != pair]
                    a, b, desc = ml.PAIRS[kinds[it // 4 % 3]](ctx)     # the drawn pair type first; the others when it does not fit (narrow maps)
                    ia, ib = nxt[0], nxt[0] + 1
                    entries = [_ped_entry(ia, str(rng.choice(SKINS)), a), _ped_entry(ib, str(rng.choice(SKINS)), b)]
                    prs = [dict(desc, ids=[ia, ib])]
                else:
                    r = ml.make_single(ctx, prim)
                    entries, prs = [_ped_entry(nxt[0], str(rng.choice(SKINS)), r)], []
            except (ml.NeedLeadIn, mo.PathInfeasible, mo.RouteTooShort, ValueError):
                continue
            ok, rep = try_add(entries, prs)
            if ok:
                if prim in ("P6", "P7") or prim == "P7":
                    # robot-relevant by construction; check the nominal encounter distance
                    pass
                peds += entries
                pairs += prs
                nxt[0] += len(entries)
                done = True
                break
            notes.setdefault("validator_rejects", {})
            for k in rep.kinds():
                notes["validator_rejects"][k] = notes["validator_rejects"].get(k, 0) + 1
        if not done:
            raise RuntimeError("could not place %s" % (prim,))
    sid = "arena_lib_%s_v%g_s%d" % (map_name, vref, seed)
    extra = {
        "arena": {"offset": [0.0, 0.0], "map": map_name, "world": map_name, "dummy_goal": _dummy_goal(graph, start, ctx.goal),
                  "note": "world frame: scene coordinates = map coordinates (offset 0); occluders (map_empty only) are spawned as boxes by the scene node"},
        "design": {"vref": vref, "t_lag": T_LAG, "nominal_robot": "straight start -> goal at vref after t_lag (= the reference path of arena_ref_path.py)"},
        "library": {"version": VERSION, "map": map_name, "seed": int(seed), "primitives": ["%d:%s" % (e["id"], "/".join(e["trajectory"]["meta"]["tags"])) for e in peds], "graph": graph.summary(),
                    "conventions": "see scot_bench.motion / motion_library docstrings (a_tan 1.0, a_lat 1.0, R 1-2 m, omega 1.46 rad/s, dwell, p_stop)"},
    }
    d = _scene_dict(sid, map_name, seed, duration, start, ctx.goal, polys, peds, pairs, extra)
    scn = scenario_from_dict(d)
    rep = validate_scenario(scn, clearance_fn=clear_fn)
    if not rep.ok:
        raise RuntimeError("final scene rejected: %s" % rep)
    lab = derive_labels(scn, ctx, occ, d)
    if lab["encounters_robot"] < 1:
        raise RuntimeError("no robot-relevant encounter on the nominal path")
    d["labels"] = lab
    surv = score_scenario(d, map_name=map_name, maps_root=maps_root)
    d["survivability"] = {"S": round(surv.S, 3), "S_norm": round(surv.S_norm, 4), "difficulty_0_10": round(surv.difficulty_0_10, 3),
                          "n_cells": surv.n_cells, "half_width_W": round(surv.half_width_W, 2), "t_max": surv.t_max, "d_sample": surv.d_sample,
                          "robot_radius": surv.robot_radius, "source": "script (pre-run)", "frac_cells_hit": round(surv.frac_cells_hit, 3)}
    return Episode(d, lab, d["survivability"], {}, scn)


# ------------------------------------------------------------------------------------------------ labels
def los_blocked_by_map(occ, a, b, step=0.05) -> bool:
    n = max(2, int(np.linalg.norm(b - a) / step))
    pts = a[None, :] + np.linspace(0, 1, n)[:, None] * (b - a)[None, :]
    return bool(np.any(occ.signed_clearance(pts) < 0))


def _wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def derive_labels(scn, ctx: ml.Ctx, occ, scene_dict=None) -> dict:
    """Labels of the nominal encounter structure (see module docstring). Robot = straight line at v_ref after t_lag, time 0 = GO."""
    dt = 0.05
    T = ctx.t_nominal(ctx.L) + 1.0
    t = np.arange(0.0, T + 1e-9, dt)
    rb = ctx.nominal(t)
    yaw = float(ctx.start[2])
    cam = rb + CAMERA_AHEAD * np.array([math.cos(yaw), math.sin(yaw)])[None, :]
    trajs = build_trajectories(scn)
    gt = {pid: (tr.t, tr.xy) for pid, tr in trajs.items()}
    rad = {p.id: p.radius for p in scn.pedestrians}
    fov = FovParams(scn.camera.h_fov_deg, scn.camera.min_depth, scn.camera.max_depth)
    polys = [(o.id, np.asarray(o.polygon, float)) for o in scn.occluders]
    vis = ped_visibility(gt, t, cam, np.full(len(t), yaw), polys, fov, rad)
    e, nrm = ctx.e, ctx.n
    per, cats = {}, {"frontal_approach": 0, "overtaking": 0, "parallel": 0, "intersection": 0, "perpendicular": 0, "blind_corner": 0}
    ncap = {"near": 0, "far": 0, "longitudinal": 0}
    n_in_fov = n_blocked = 0
    meta = {p.id: p.trajectory.get("meta", {}) for p in scn.pedestrians}
    for pid, tr in trajs.items():
        p = tr.pos(t)
        d = np.linalg.norm(p - rb, axis=1)
        k = int(np.argmin(d))
        a, b = max(0, k - 10), min(len(t) - 1, k + 10)
        v = (p[b] - p[a]) / max(t[b] - t[a], 1e-9)
        psi = _wrap(math.degrees(math.atan2(v[1], v[0]) - math.atan2(e[1], e[0]))) if np.linalg.norm(v) > 0.05 else float("nan")
        infov, blocked, _by = vis[pid]
        map_block = np.array([infov[i] and los_blocked_by_map(occ, cam[i], p[i]) for i in range(0, len(t))])
        blk = (infov & blocked) | map_block
        n_in_fov += int(infov.sum())
        n_blocked += int(blk.sum())
        gap = float(d[k] - rad[pid] - ctx.r_robot)
        rel = d[k] <= 3.0
        cat = None
        if rel and not math.isnan(psi):
            if abs(psi) >= 135:
                cat = "frontal_approach"
            elif abs(psi) <= 45:
                along = (p - rb) @ e
                cat = "overtaking" if (along.min() < -0.5 and along.max() > 0.5 and (along[:k + 1].mean() * along[k:].mean() < 0)) else "parallel"
            else:
                cat = "perpendicular" if 75 <= abs(psi) <= 105 else "intersection"
            cats[cat] += 1
            if abs(psi) <= 45 or abs(psi) >= 135:
                ncap["longitudinal"] += 1
            # blind corner: blocked while in the frustum before first visible, first visible within 5 m
            vis_t = np.nonzero(infov & ~blk)[0]
            if len(vis_t) and blk[:vis_t[0]].any() and d[vis_t[0]] <= 5.0:
                cats["blind_corner"] += 1
        per[str(pid)] = {"tags": meta[pid].get("tags"), "min_center_dist_m": round(float(d[k]), 2), "min_gap_m": round(gap, 2), "t_min_s": round(float(t[k]), 2),
                         "psi_deg": None if math.isnan(psi) else round(psi, 1), "category": cat, "encounter": bool(rel),
                         "in_view_s": round(float(infov.sum() * dt), 1), "blocked_s": round(float(blk.sum() * dt), 1)}
    # Euro NCAP naming: psi < 0 means the pedestrian heads to the robot's right, i.e. it comes from the LEFT = far side (right-hand traffic: kerb on the right)
    ncap = {"near": 0, "far": 0, "longitudinal": ncap["longitudinal"]}
    for pid, r in per.items():
        if r["category"] in ("intersection", "perpendicular"):
            ncap["far" if r["psi_deg"] < 0 else "near"] += 1
    tags = [m.get("tags", []) for m in meta.values()]
    turns = sum(1 for m in meta.values() for tn in m.get("turns", []) if tn["angle_deg"] >= 45.0)
    stops = sum(1 for m in meta.values() for dw in m.get("dwells", []) if dw[2] == "dwell")
    reverses = sum(1 for m in meta.values() for dw in m.get("dwells", []) if dw[2] == "reverse")
    pair_cross = sum(1 for p in scn.pairs if p["type"] == "cross")
    prim_count = {}
    for tg in tags:
        k = tg[0].split("-")[0]
        prim_count[k] = prim_count.get(k, 0) + 1
    tracker_loading = sum(1 for tg in tags if tg[0].split("-")[0] in ("P2", "P3", "P4", "P5", "P8"))
    return {"n_ped": len(scn.pedestrians), "primitive_counts": prim_count, "tracker_loading_peds": tracker_loading,
            "encounters_robot": int(sum(1 for r in per.values() if r["encounter"])), "francis": cats, "euro_ncap": ncap,
            "turns_ge45": turns, "stops": stops, "turn_backs": reverses, "pairs": {"cross": pair_cross, "follow": sum(1 for p in scn.pairs if p["type"] == "follow"),
                                                                                     "group": sum(1 for p in scn.pairs if p["type"] == "group")},
            "occlusion_fraction": round(n_blocked / max(n_in_fov, 1), 3), "in_view_s": round(n_in_fov * dt, 1), "per_ped": per,
            "definition": "nominal robot = straight start->goal at v_ref after t_lag; encounter = centre distance <= 3 m; psi = ped heading - robot heading at the closest approach"}


def dump_episode(ep: Episode, out_dir: str) -> str:
    os.makedirs(out_dir, exist_ok=True)
    p = os.path.join(out_dir, ep.scene["scenario_id"] + ".yaml")
    with open(p, "w") as f:
        yaml.safe_dump(ep.scene, f, sort_keys=False, default_flow_style=None)
    return p
