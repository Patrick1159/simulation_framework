#!/usr/bin/env python3
"""Global reference path of the pilot: A* on the KNOWN static map, computed ONCE per episode before GO (`arena_scot_run.sh --ref-path astar`, the default).

Known static map = the Arena occupancy map of the building (walls, racks; every cell that is not free in the ROS map_server sense, as map_check.OccMap) plus the footprints of the
episode's spawned static clutter (scene yaml `arena.clutter`, world = local + arena.offset). No pedestrian, no perceived layer, no replanning: the path is a pure function of
(map, scene clutter, start, goal, robot radius), identical for every front end, and T-MPC gets it as /input/reference_path at GO (arena_trigger.py `_path_file`).

Inflation (the standard costmap rule, the same numbers as the former global costmap arena_global_costmap.yaml, so the clearance profile is the validated one):
  d(cell) = distance from the cell centre to the nearest non-free cell centre;
  d <= robot_radius (0.25 m, settings.yaml)                      : lethal, not traversable (inscribed radius);
  robot_radius < d <= inflation_radius (0.65 m)                  : traversal cost c = 252 * exp(-10 * (d - robot_radius));
  beyond                                                         : c = 0.
A* is 16-connected (8 neighbours + 8 knight moves) on the 0.05 m map grid, step cost = length * (1 + 0.06 * c(cell)) (navfn: neutral 50 + factor 3 * c, relative to 50), heuristic
= Euclidean distance (admissible, every step cost >= its length). The grid path is smoothed by a Gaussian (sigma 0.4 m) over its arc length, the ends fixed; a smoothed point inside a
lethal cell is not accepted: sigma is halved until every point is free (finally the raw path). The result is resampled to `spacing` (0.5 m) and extended `extension` (1 m) past the
goal, the same convention as arena_trigger.py's straight line (T-MPC needs strictly increasing arc length).
Start / goal in a lethal or non-free cell (clutter next to the goal): moved to the nearest traversable cell within `snap` (0.5 m), reported in the json; no traversable cell or no
path = exit 3, there is NO straight-line fallback.

Writes into --out-dir: ref_path_dense.csv (x,y,s; 0.1 m), ref_path_points.csv (x,y,yaw: exactly what T-MPC receives), ref_path_astar.json (inputs, inflation, length, min clearance,
expansions, planning time, clutter list). Numpy, scipy, PIL, yaml only (the arena venv); the clutter footprints come from scot_bench.static_layout when importable.
"""
import argparse
import heapq
import json
import math
import os
import sys
import time

import numpy as np
import yaml
from scipy import ndimage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import map_check  # noqa: E402
from known_static import rasterise_polygons  # noqa: E402

NB = [(1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1),
      (2, 1), (1, 2), (-1, 2), (-2, 1), (-2, -1), (-1, -2), (1, -2), (2, -1)]
NB_LEN = [math.hypot(a, b) for a, b in NB]


def build_cost(free, res, robot_radius, inflation_radius=0.65, scaling=10.0):
    """(dist [m] to the nearest non-free cell centre, cost grid float32 with inf = lethal)."""
    dist = ndimage.distance_transform_edt(free) * res
    cost = np.where(dist <= robot_radius, np.inf, np.where(dist <= inflation_radius, 252.0 * np.exp(-scaling * (dist - robot_radius)), 0.0)).astype(np.float64)
    cost[~free] = np.inf
    return dist, cost


def astar(cost, start_rc, goal_rc, res, cost_gain=0.06):
    """A* on the cost grid. Returns (list of (r, c), n_expanded) or (None, n)."""
    h, w = cost.shape
    sr, sc = start_rc
    gr, gc = goal_rc
    INF = float("inf")
    g = np.full((h, w), INF)
    parent = {}
    g[sr, sc] = 0.0
    heap = [(math.hypot(sr - gr, sc - gc) * res, sr, sc)]
    closed = np.zeros((h, w), bool)
    n_exp = 0
    while heap:
        f, r, c = heapq.heappop(heap)
        if closed[r, c]:
            continue
        closed[r, c] = True
        n_exp += 1
        if (r, c) == (gr, gc):
            path = [(r, c)]
            while (r, c) in parent:
                r, c = parent[(r, c)]
                path.append((r, c))
            return path[::-1], n_exp
        gcur = g[r, c]
        for (dr, dc), ln in zip(NB, NB_LEN):
            nr, nc = r + dr, c + dc
            if nr < 0 or nc < 0 or nr >= h or nc >= w or closed[nr, nc]:
                continue
            cc = cost[nr, nc]
            if cc == INF:
                continue
            if abs(dr) == 2 or abs(dc) == 2:       # knight move: the two cells it passes through (at 1/3 and 2/3) must not be lethal either
                if any(cost[int(math.floor(r + dr * t + 0.5)), int(math.floor(c + dc * t + 0.5))] == INF for t in (1 / 3.0, 2 / 3.0)):
                    continue
            elif dr != 0 and dc != 0 and (cost[r + dr, c] == INF or cost[r, c + dc] == INF):   # no corner cutting
                continue
            ng = gcur + ln * res * (1.0 + cost_gain * cc)
            if ng < g[nr, nc]:
                g[nr, nc] = ng
                parent[(nr, nc)] = (r, c)
                heapq.heappush(heap, (ng + math.hypot(nr - gr, nc - gc) * res, nr, nc))
    return None, n_exp


def resample_dense(pts, step):
    pts = np.asarray(pts, float)
    seg = np.hypot(*np.diff(pts, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    n = max(2, int(math.ceil(s[-1] / step)) + 1)
    ss = np.linspace(0.0, s[-1], n)
    return np.stack([np.interp(ss, s, pts[:, 0]), np.interp(ss, s, pts[:, 1])], 1), ss


def smooth(pts, step, sigma_m, lethal_at):
    """Gaussian smoothing over arc length with the ends fixed; sigma is halved until no smoothed point lies in a lethal cell (then returns the unsmoothed path)."""
    sigma = sigma_m
    while sigma >= 0.05:
        k = int(math.ceil(3 * sigma / step))
        x = np.arange(-k, k + 1) * step
        wgt = np.exp(-0.5 * (x / sigma) ** 2)
        wgt /= wgt.sum()
        pad = np.concatenate([np.repeat(pts[:1], k, 0), pts, np.repeat(pts[-1:], k, 0)])      # end padding: the end points stay (weights are symmetric around them)
        sm = np.stack([np.convolve(pad[:, i], wgt, mode="valid") for i in range(2)], 1)
        sm[0], sm[-1] = pts[0], pts[-1]
        if not lethal_at(sm).any():
            return sm, sigma
        sigma /= 2.0
    return pts, 0.0


def resample_ref(dense, spacing, ext):
    """Points every `spacing` along the path, then `ext` m straight on past its end along the tangent of the last 0.5 m; a last point closer than 0.25*spacing to its predecessor is dropped."""
    seg = np.hypot(*np.diff(dense, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    L = float(s[-1])
    a = np.array([np.interp(max(0.0, L - 0.5), s, dense[:, 0]), np.interp(max(0.0, L - 0.5), s, dense[:, 1])])
    u = dense[-1] - a
    u = u / max(np.hypot(*u), 1e-9)
    total = L + ext
    n = int(math.ceil(total / spacing))
    ss = [min(i * spacing, total) for i in range(n + 1)]
    pts = []
    for v in ss:
        if v <= L:
            pts.append([np.interp(v, s, dense[:, 0]), np.interp(v, s, dense[:, 1])])
        else:
            pts.append(list(dense[-1] + u * (v - L)))
    if len(pts) >= 3 and ss[-1] - ss[-2] < 0.25 * spacing:
        del pts[-2]
        del ss[-2]
    pts = np.array(pts)
    yaw = np.zeros(len(pts))
    for i in range(len(pts)):
        j, k = min(i + 1, len(pts) - 1), (i if i + 1 < len(pts) else i - 1)
        yaw[i] = math.atan2(pts[j][1] - pts[k][1], pts[j][0] - pts[k][0])
    return pts, yaw, L


def clutter_polys(scene):
    """Footprint polygons (world frame) of the scene's spawned static clutter. Returns (polygons, list of {id, cls, h} for the record)."""
    arena = scene.get("arena") or {}
    off = arena.get("offset", [0.0, 0.0])
    try:
        from scot_bench.static_layout import clutter_entries, entry_polygon
    except Exception as e:                    # no scot_bench: list-form entries only [cx, cy, sx, sy, h, yaw]
        sys.stderr.write("scot_bench not importable (%r): list-form clutter only\n" % (e,))
        out = []
        for c in arena.get("clutter", []) or []:
            if isinstance(c, (list, tuple)):
                cx, cy, sx, sy, _h, yaw = c[:6]
                co, si = math.cos(yaw), math.sin(yaw)
                out.append(np.array([[cx + off[0] + co * x - si * y, cy + off[1] + si * x + co * y] for x, y in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]))
        return out, []
    ents = clutter_entries(arena)
    return [entry_polygon(e, off) for e in ents], [{"id": e.get("id"), "cls": e.get("cls"), "shape": e.get("shape"), "x": e["x"] + off[0], "y": e["y"] + off[1], "h": e.get("h")} for e in ents]


def plan(m, polys, start, goal, robot_radius, inflation_radius=0.65, scaling=10.0, spacing=0.5, ext=1.0, snap=0.5, sigma=0.4):
    """Core (ROS-free). m = map_check.OccMap; polys = clutter polygons (world); start / goal = (x, y) world. Returns the result dict (arrays inside) or raises RuntimeError."""
    t0 = time.time()
    free = m.free.copy()
    if polys:
        free &= ~rasterise_polygons(free.shape, m.to_px, polys)
    dist, cost = build_cost(free, m.res, robot_radius, inflation_radius, scaling)
    ok = np.isfinite(cost)

    def cell(xy):
        r, c = m.to_px(*xy)
        return int(round(r)), int(round(c))

    def snap_cell(xy, what):
        r, c = cell(xy)
        if 0 <= r < m.h and 0 <= c < m.w and ok[r, c]:
            return (r, c), 0.0
        rr = int(math.ceil(snap / m.res))
        r0, r1, c0, c1 = max(0, r - rr), min(m.h, r + rr + 1), max(0, c - rr), min(m.w, c + rr + 1)
        sub = np.argwhere(ok[r0:r1, c0:c1])
        if len(sub) == 0:
            raise RuntimeError("%s (%.2f, %.2f) has no traversable cell within %.2f m (inflated map)" % (what, xy[0], xy[1], snap))
        sub = sub + [r0, c0]
        d = np.hypot(sub[:, 0] - r, sub[:, 1] - c) * m.res
        k = int(np.argmin(d))
        if d[k] > snap:
            raise RuntimeError("%s (%.2f, %.2f): nearest traversable cell is %.2f m away (> %.2f)" % (what, xy[0], xy[1], d[k], snap))
        return (int(sub[k][0]), int(sub[k][1])), float(d[k])

    s_rc, s_moved = snap_cell(start, "start")
    g_rc, g_moved = snap_cell(goal, "goal")
    path, n_exp = astar(cost, s_rc, g_rc, m.res)
    if path is None:
        raise RuntimeError("A* found no path (expanded %d cells)" % n_exp)

    def to_xy(rc):
        r, c = rc
        return (m.origin[0] + c * m.res, m.origin[1] + (m.h - 1 - r) * m.res)
    raw = np.array([to_xy(p) for p in path])
    raw = np.vstack([np.array(start)[None, :], raw[1:-1] if len(raw) > 2 else raw[:0], np.array(goal)[None, :]])   # the reference starts at the start and ends at the goal itself (T-MPC goal)
    dense, ss_ = resample_dense(raw, 0.05)

    def lethal_at(P):
        r = np.rint(m.h - 1 - (P[:, 1] - m.origin[1]) / m.res).astype(int)
        c = np.rint((P[:, 0] - m.origin[0]) / m.res).astype(int)
        inside = (r >= 0) & (r < m.h) & (c >= 0) & (c < m.w)
        out = np.ones(len(P), bool)
        out[inside] = ~free[r[inside], c[inside]] | (dist[r[inside], c[inside]] <= robot_radius - 1e-9)
        # points of the moved start / goal may lie in the inflated band by construction: they are the (fixed) ends and not tested
        out[0] = out[-1] = False
        return out
    sm, sig_used = smooth(dense, 0.05, sigma, lethal_at)
    dense10, ss10 = resample_dense(sm, 0.1)
    pts, yaw, L = resample_ref(dense10, spacing, ext)
    r = np.rint(m.h - 1 - (dense10[:, 1] - m.origin[1]) / m.res).astype(int).clip(0, m.h - 1)
    c = np.rint((dense10[:, 0] - m.origin[0]) / m.res).astype(int).clip(0, m.w - 1)
    return {"dense": dense10, "s": ss10, "points": pts, "yaw": yaw, "length_m": float(L), "straight_m": float(math.hypot(goal[0] - start[0], goal[1] - start[1])),
            "min_clearance_m": float(dist[r, c].min()), "n_expanded": int(n_exp), "plan_ms": (time.time() - t0) * 1000.0, "start_moved_m": s_moved, "goal_moved_m": g_moved,
            "smooth_sigma_m": float(sig_used), "n_blocked_by_clutter": int((m.free & ~free).sum())}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", required=True)
    ap.add_argument("--maps-root", default=map_check.DEFAULT_ROOT)
    ap.add_argument("--scene", required=True)
    ap.add_argument("--start", nargs=2, type=float, help="world x y (default: scene robot.start + offset)")
    ap.add_argument("--goal", nargs=2, type=float, help="world x y (default: scene robot.goal + offset)")
    ap.add_argument("--robot-radius", type=float, required=True)
    ap.add_argument("--inflation-radius", type=float, default=0.65)
    ap.add_argument("--cost-scaling", type=float, default=10.0)
    ap.add_argument("--spacing", type=float, default=0.5)
    ap.add_argument("--extension", type=float, default=1.0)
    ap.add_argument("--out-dir", required=True)
    a = ap.parse_args()
    scene = yaml.safe_load(open(a.scene))
    off = (scene.get("arena") or {}).get("offset", [0.0, 0.0])
    start = tuple(a.start) if a.start else (scene["robot"]["start"][0] + off[0], scene["robot"]["start"][1] + off[1])
    goal = tuple(a.goal) if a.goal else (scene["robot"]["goal"][0] + off[0], scene["robot"]["goal"][1] + off[1])
    m = map_check.load(a.map, a.maps_root)
    polys, rec = clutter_polys(scene)
    try:
        res = plan(m, polys, start, goal, a.robot_radius, a.inflation_radius, a.cost_scaling, a.spacing, a.extension)
    except RuntimeError as e:
        sys.stderr.write("astar_failed: %s\n" % e)
        return 3
    os.makedirs(a.out_dir, exist_ok=True)
    with open(os.path.join(a.out_dir, "ref_path_dense.csv"), "w") as f:
        f.write("x,y,s\n")
        for (x, y), s in zip(res["dense"], res["s"]):
            f.write("%.4f,%.4f,%.3f\n" % (x, y, s))
    with open(os.path.join(a.out_dir, "ref_path_points.csv"), "w") as f:
        f.write("x,y,yaw\n")
        for (x, y), w in zip(res["points"], res["yaw"]):
            f.write("%.4f,%.4f,%.5f\n" % (x, y, w))
    info = {"method": "astar_static_map", "frame": "world = odom = map", "map": a.map, "scene": os.path.basename(a.scene), "start": list(start), "goal": list(goal),
            "robot_radius_m": a.robot_radius, "inflation": {"lethal_d_le_m": a.robot_radius, "cost_radius_m": a.inflation_radius, "scaling": a.cost_scaling,
                                                           "cost": "252*exp(-scaling*(d-robot_radius)); d = cell-centre distance to the nearest non-free cell centre"},
            "connectivity": 16, "step_cost": "len*(1+0.06*cost)", "n_clutter_polygons": len(polys), "clutter": rec,
            "pedestrians_in_map": False, "replanning": False, "perception_layer": False}
    info.update({k: v for k, v in res.items() if k not in ("dense", "s", "points", "yaw")})
    json.dump(info, open(os.path.join(a.out_dir, "ref_path_astar.json"), "w"), indent=1)
    print("astar ok: length %.2f m (straight %.2f), min clearance %.2f m, %d cells expanded, %.0f ms, start/goal moved %.2f/%.2f m, clutter polygons %d" % (
        res["length_m"], res["straight_m"], res["min_clearance_m"], res["n_expanded"], res["plan_ms"], res["start_moved_m"], res["goal_moved_m"], len(polys)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
