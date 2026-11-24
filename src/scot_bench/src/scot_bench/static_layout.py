"""Static layers of a scene: the `arena.clutter` schema, polygons, per-scene statistics and the reproducible random layout sampler.

ROS-free (numpy, plus scipy only inside the connectivity check).  Shared by the scene node (spawn), arena_metrics (per-class clearance,
detection), survivability (polygons) and the study scene generator.  Plan: .planning/2026-11-20-harness-speedup/scene_build_plan.md section 3.

Schema of one `arena.clutter` entry (scenario-local coordinates, world = local + arena.offset, exactly as the old list form):

  list form (unchanged):   [cx, cy, sx, sy, h, yaw]                      -> a box, cls derived from h, occludes = (h >= 1.5)
  dict form:               {id, shape: box|cyl, x, y, yaw, sx, sy | r, h, cls: low|mid|tall|pole, occludes: bool,
                            color: [r, g, b, a], role: layout|i4_occluder|near_route}
                           every key but shape/x/y/h (and sx, sy | r) is optional; `id` defaults to ``clutter_<list index>``.

Height classes (spec): low h in (0.3, 0.5) boxes and bins; mid h in (0.9, 1.1); tall h in (1.8, 2.2); pole = thin cylinder (r 0.04-0.08), h 2.0.
Derivation when `cls` is absent: shape cyl with r <= 0.1 and h >= 1.5 -> pole; else h < 0.7 low, h < 1.5 mid, else tall.
`occludes` (default h >= OCCLUDE_H) = may hide a pedestrian from the level camera; only occluding entries are copied into `scn.occluders` by the
generator (`occluder_entries`).  `clutter_polygons` returns EVERY entry (it is the static footprint for clearance / collision / survivability).
A cylinder is a CYL_SIDES-gon whose vertices lie on the circle of radius r / cos(pi / CYL_SIDES) (circumscribed: contains the cylinder, so the
clearance is conservative by at most 2 percent of r).
"""
import math
import zlib
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from . import geometry as geo

CLASSES = ("low", "mid", "tall", "pole")
OCCLUDE_H = 1.5          # D4: an object occludes iff its height reaches this [m]
CYL_SIDES = 16
ROLES = ("layout", "i4_occluder", "near_route")
DEFAULT_COLOR = (0.4, 0.3, 0.2, 1.0)
SCHEMA_KEYS = ("id", "shape", "x", "y", "yaw", "sx", "sy", "r", "h", "cls", "occludes", "color", "role")
# S1 design counts per scene (D5), scaled by the map's free area relative to M2 (see scaled_counts)
S1_COUNTS = {"low": 4, "mid": 3, "tall": 3, "pole": 3}


class LayoutError(RuntimeError):
    pass


# ----------------------------------------------------------------------------- schema
def classify(shape: str, h: float, r: Optional[float] = None) -> str:
    if shape == "cyl" and r is not None and r <= 0.1 and h >= 1.5:
        return "pole"
    return "low" if h < 0.7 else ("mid" if h < 1.5 else "tall")


def _entry_from_list(c: Sequence, index: int) -> Dict:
    if len(c) != 6:
        raise ValueError("clutter list entry %d: expected [cx, cy, sx, sy, h, yaw], got %r" % (index, c))
    cx, cy, sx, sy, h, yaw = [float(v) for v in c]
    return _finish({"id": "clutter_%d" % index, "shape": "box", "x": cx, "y": cy, "yaw": yaw, "sx": sx, "sy": sy, "h": h}, index, "list")


def _finish(e: Dict, index: int, form: str) -> Dict:
    e = dict(e)
    e["index"] = index
    e["form"] = form
    e["id"] = str(e.get("id", "clutter_%d" % index))
    shape = e.get("shape", "box")
    if shape not in ("box", "cyl"):
        raise ValueError("clutter %s: shape must be box or cyl, got %r" % (e["id"], shape))
    e["shape"] = shape
    for k in ("x", "y", "h"):
        if k not in e:
            raise ValueError("clutter %s: key %r is required" % (e["id"], k))
        e[k] = float(e[k])
    e["yaw"] = float(e.get("yaw", 0.0))
    if e["h"] <= 0:
        raise ValueError("clutter %s: h must be > 0" % e["id"])
    if shape == "box":
        if "sx" not in e or "sy" not in e:
            raise ValueError("clutter %s: a box needs sx and sy" % e["id"])
        e["sx"], e["sy"] = float(e["sx"]), float(e["sy"])
        if e["sx"] <= 0 or e["sy"] <= 0:
            raise ValueError("clutter %s: sx, sy must be > 0" % e["id"])
        e["r"] = None
    else:
        if "r" not in e:
            raise ValueError("clutter %s: a cylinder needs r" % e["id"])
        e["r"] = float(e["r"])
        if e["r"] <= 0:
            raise ValueError("clutter %s: r must be > 0" % e["id"])
        e["sx"] = e["sy"] = 2.0 * e["r"]
    cls = e.get("cls") or classify(shape, e["h"], e["r"])
    if cls not in CLASSES:
        raise ValueError("clutter %s: cls must be one of %s, got %r" % (e["id"], CLASSES, cls))
    e["cls"] = cls
    e["occludes"] = bool(e["occludes"]) if e.get("occludes") is not None else e["h"] >= OCCLUDE_H
    col = e.get("color")
    if col is not None:
        col = [float(v) for v in col]
        if len(col) != 4 or any(not 0.0 <= v <= 1.0 for v in col):
            raise ValueError("clutter %s: color must be rgba in [0, 1]" % e["id"])
    e["color"] = col
    role = e.get("role") or "layout"
    if role not in ROLES:
        raise ValueError("clutter %s: role must be one of %s, got %r" % (e["id"], ROLES, role))
    e["role"] = role
    return e


def clutter_entries(arena: Optional[Dict]) -> List[Dict]:
    """Normalised entries of ``arena.clutter`` (list form and dict form may be mixed; `index` = position in the list).
    Every dict has all of SCHEMA_KEYS plus `index` and `form` ('list'|'dict')."""
    out, seen = [], set()
    for i, c in enumerate((arena or {}).get("clutter", []) or []):
        e = _entry_from_list(c, i) if isinstance(c, (list, tuple)) else _finish(c, i, "dict")
        if e["id"] in seen:
            raise ValueError("duplicate clutter id %r" % e["id"])
        seen.add(e["id"])
        out.append(e)
    return out


def entry_to_yaml(e: Dict) -> Dict:
    """Dict-form yaml of a normalised entry: the schema keys only, None values dropped, floats rounded to 4 decimals."""
    out = {}
    for k in SCHEMA_KEYS:
        v = e.get(k)
        if v is None or (k == "r" and e["shape"] == "box") or (k in ("sx", "sy") and e["shape"] == "cyl"):
            continue
        out[k] = [round(float(q), 4) for q in v] if k == "color" else (round(v, 4) if isinstance(v, float) else v)
    return out


def spawn_name(e: Dict) -> str:
    """Gazebo model name of an entry: ``clutter_<n>`` for the list form (as before 2026-11-21), ``clutter_<id>`` for the dict form."""
    if e.get("form") == "list" or str(e["id"]).startswith("clutter_"):
        return str(e["id"])
    return "clutter_%s" % e["id"]


def entry_polygon(e: Dict, off=(0.0, 0.0)) -> np.ndarray:
    """Footprint polygon (world frame = local + off). Box: vertex order (-sx/2,-sy/2), (sx/2,-sy/2), (sx/2,sy/2), (-sx/2,sy/2), rotated by yaw
    (the order the old list-form code used, so existing scenes give identical arrays)."""
    cx, cy = e["x"] + off[0], e["y"] + off[1]
    if e["shape"] == "cyl":
        rr = e["r"] / math.cos(math.pi / CYL_SIDES)
        a = 2.0 * math.pi * np.arange(CYL_SIDES) / CYL_SIDES
        return np.stack([cx + rr * np.cos(a), cy + rr * np.sin(a)], axis=1)
    c, s = math.cos(e["yaw"]), math.sin(e["yaw"])
    sx, sy = e["sx"], e["sy"]
    pts = [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)]
    return np.array([[cx + c * x - s * y, cy + s * x + c * y] for x, y in pts])


def clutter_polygons(arena: Optional[Dict], off=(0.0, 0.0)) -> List[Tuple[str, np.ndarray]]:
    """[(id, polygon)] of every clutter entry (static footprints). Replaces the three private list parsers (metrics, survivability, scene node)."""
    return [(e["id"], entry_polygon(e, off)) for e in clutter_entries(arena)]


def occluder_entries(arena: Optional[Dict], off=(0.0, 0.0)) -> List[Tuple[str, np.ndarray]]:
    """[(id, polygon)] of the entries with `occludes` true (what the generator copies into `scn.occluders`)."""
    return [(e["id"], entry_polygon(e, off)) for e in clutter_entries(arena) if e["occludes"]]


def circumradius(e: Dict) -> float:
    return float(e["r"]) if e["shape"] == "cyl" else 0.5 * math.hypot(e["sx"], e["sy"])


def class_counts(entries: Sequence[Dict]) -> Dict[str, int]:
    return {c: sum(1 for e in entries if e["cls"] == c) for c in CLASSES}


def scaled_counts(base: Dict[str, int], free_area: float, ref_area: float) -> Dict[str, int]:
    """Counts scaled by the map's free area relative to the reference map (D5), each class rounded, at least 1 where base > 0."""
    f = free_area / ref_area
    return {c: (max(1, int(round(n * f))) if n > 0 else 0) for c, n in base.items()}


# ----------------------------------------------------------------------------- geometry helpers
def poly_distance(a: np.ndarray, b: np.ndarray) -> float:
    """Minimum distance between two polygon regions (0 if they overlap or touch)."""
    a, b = geo.as_polygon(a), geo.as_polygon(b)
    ea = geo.segments_polygon_distance(a, np.roll(a, -1, axis=0), b).min()
    eb = geo.segments_polygon_distance(b, np.roll(b, -1, axis=0), a).min()
    return float(min(ea, eb))


def polyline_polygon_distance(path: np.ndarray, poly: np.ndarray) -> float:
    path = np.asarray(path, float).reshape(-1, 2)
    return float(geo.segments_polygon_distance(path[:-1], path[1:], geo.as_polygon(poly)).min())


def _boundary_samples(poly: np.ndarray) -> np.ndarray:
    return np.vstack([poly, 0.5 * (poly + np.roll(poly, -1, axis=0))])


def _static_clear(pts, map_clear: Optional[Callable], fixed_polys: Sequence[np.ndarray]) -> np.ndarray:
    pts = np.asarray(pts, float).reshape(-1, 2)
    d = np.full(len(pts), np.inf)
    if map_clear is not None:
        d = np.minimum(d, np.asarray(map_clear(pts), float))
    for p in fixed_polys:
        d = np.minimum(d, geo.points_polygon_distance(pts, p))
    return d


# ----------------------------------------------------------------------------- per-scene statistics
def layout_stats(arena: Optional[Dict], off=(0.0, 0.0), occ_map=None, route: Optional[Sequence] = None, half_width: float = 3.0,
                 fixed_polys: Sequence[np.ndarray] = (), robot_radius: float = 0.25, res: float = 0.05) -> Dict:
    """Per-scene static report (plan 3.3).  `occ_map`: anything with ``signed_clearance(xy)`` and ``bounds()`` (map_check.OccMap, survivability.OccGrid);
    `route` = [start_xy, goal_xy] (world) defines the operating region (band of +-half_width across the segment, along its length); `fixed_polys` = extra structure
    polygons (world).  Keys: counts (per class, role, total), coverage_region / coverage_map (area of the union of the object footprints over the
    free area, the free area being map-free cells not inside `fixed_polys`), min_gap_objects_m (min distance between two objects), min_gap_wall_m
    (object to map / structure), route_min_clearance_m / route_min_clearance_objects_m (robot centre line to static / to the objects only, minus
    robot_radius), n_objects_in_region.  Distances are polygon distances."""
    ents = clutter_entries(arena)
    polys = [entry_polygon(e, off) for e in ents]
    out = {"n_objects": len(ents), "counts": class_counts(ents),
           "counts_by_role": {r: sum(1 for e in ents if e["role"] == r) for r in ROLES}}
    # min gaps
    mg = None
    for i in range(len(polys)):
        for j in range(i + 1, len(polys)):
            if np.linalg.norm(polys[i].mean(0) - polys[j].mean(0)) > circumradius(ents[i]) + circumradius(ents[j]) + 3.0:
                continue
            d = poly_distance(polys[i], polys[j])
            mg = d if mg is None else min(mg, d)
    out["min_gap_objects_m"] = mg
    mw = None
    if (occ_map is not None or fixed_polys) and polys:
        mw = min(float(_static_clear(_boundary_samples(p), None if occ_map is None else occ_map.signed_clearance, fixed_polys).min()) for p in polys)
    out["min_gap_wall_m"] = mw
    # coverage on a grid
    def cover(x0, x1, y0, y1, region_mask_fn=None):
        xs = np.arange(x0 + res / 2, x1, res)
        ys = np.arange(y0 + res / 2, y1, res)
        if len(xs) == 0 or len(ys) == 0:
            return None, 0.0
        X, Y = np.meshgrid(xs, ys)
        P = np.stack([X.ravel(), Y.ravel()], 1)
        m = np.ones(len(P), bool) if region_mask_fn is None else region_mask_fn(P)
        if occ_map is not None:
            m &= np.asarray(occ_map.signed_clearance(P)) >= 0.0
        for p in fixed_polys:
            m &= ~geo.points_in_polygon(P, p)
        area = float(m.sum()) * res * res
        if area <= 0:
            return None, 0.0
        inside = np.zeros(len(P), bool)
        for p in polys:
            lo, hi = p.min(0), p.max(0)
            cand = m & (P[:, 0] >= lo[0]) & (P[:, 0] <= hi[0]) & (P[:, 1] >= lo[1]) & (P[:, 1] <= hi[1])
            if cand.any():
                idx = np.nonzero(cand)[0]
                inside[idx] |= geo.points_in_polygon(P[idx], p)
        return float((inside & m).sum()) * res * res / area, area
    if route is not None:
        a, b = np.asarray(route[0], float)[:2], np.asarray(route[1], float)[:2]
        ab = b - a
        L = float(np.linalg.norm(ab))
        u = ab / L
        nrm = np.array([-u[1], u[0]])

        def band(P):
            rel = P - a
            s, t = rel @ u, rel @ nrm
            return (s >= 0.0) & (s <= L) & (np.abs(t) <= half_width)      # the band the sampler draws from: along the route, +-half_width across
        c = np.array([a + half_width * nrm, a - half_width * nrm, b + half_width * nrm, b - half_width * nrm])
        cr, ar = cover(c[:, 0].min(), c[:, 0].max(), c[:, 1].min(), c[:, 1].max(), band)
        out["coverage_region"], out["region_free_area_m2"] = cr, ar
        out["n_objects_in_region"] = int(sum(1 for p in polys if band(p.mean(0)[None])[0]))
        rp = np.linspace(a, b, max(2, int(L / 0.05) + 1))
        sc = _static_clear(rp, None if occ_map is None else occ_map.signed_clearance, list(fixed_polys) + polys)
        out["route_min_clearance_m"] = float(sc.min() - robot_radius)
        so = _static_clear(rp, None, polys) if polys else np.array([np.inf])
        out["route_min_clearance_objects_m"] = float(so.min() - robot_radius) if np.isfinite(so.min()) else None
    if occ_map is not None:
        x0, x1, y0, y1 = occ_map.bounds()
        cm, am = cover(x0, x1, y0, y1)
        out["coverage_map"], out["map_free_area_m2"] = cm, am
    return out


# ----------------------------------------------------------------------------- reproducible random layout (plan 3.2)
def layout_rng(master_seed: int, cell_id: str, seed: int) -> np.random.Generator:
    """RNG stream of the static layer, separate from the pedestrian stream: default_rng([master_seed, crc32(cell_id), seed, crc32('static')])."""
    return np.random.default_rng([int(master_seed), zlib.crc32(cell_id.encode()), int(seed), zlib.crc32(b"static")])


def _draw_entry(rng, cls: str, eid: str, x: float, y: float) -> Dict:
    u = rng.uniform
    if cls == "low":
        h = u(0.3, 0.5)
        if rng.random() < 0.4:
            e = {"shape": "cyl", "r": u(0.2, 0.3)}
        else:
            e = {"shape": "box", "sx": u(0.3, 0.8), "sy": u(0.3, 0.8)}
    elif cls == "mid":
        h = u(0.9, 1.1)
        e = {"shape": "box", "sx": u(0.6, 1.4), "sy": u(0.6, 1.4)}
    elif cls == "tall":
        h = u(1.8, 2.2)
        if rng.random() < 0.3:
            e = {"shape": "cyl", "r": u(0.25, 0.6)}
        else:
            e = {"shape": "box", "sx": u(0.5, 1.2), "sy": u(0.5, 1.2)}
    elif cls == "pole":
        h = 2.0
        e = {"shape": "cyl", "r": u(0.04, 0.08)}
    else:
        raise ValueError(cls)
    e.update(id=eid, x=float(x), y=float(y), yaw=float(u(0.0, math.pi)), h=float(h), cls=cls)
    return _finish(e, -1, "dict")


_MAP_OK_CACHE: Dict = {}


def _connected(route_pts: Sequence[Sequence[float]], reach: Sequence[Sequence[float]], map_clear, fixed_polys, placed_polys,
               robot_radius: float, margin: float, region: Tuple[float, float, float, float], res: float = 0.05) -> bool:
    """Flood fill over the cells where a robot disc (robot_radius + margin) fits, in the bounding box `region`: every route and reach point must lie
    in the component of the first route point."""
    from scipy import ndimage
    x0, x1, y0, y1 = region
    xs = np.arange(x0 + res / 2, x1, res)
    ys = np.arange(y0 + res / 2, y1, res)
    X, Y = np.meshgrid(xs, ys)
    P = np.stack([X.ravel(), Y.ravel()], 1)
    thr = robot_radius + margin
    # the map part (distance-transform clearance of the occupancy map >= thr) depends only on the map and the region: computed once and reused by every layout draw
    key = (id(getattr(map_clear, "__self__", map_clear)), tuple(round(v, 4) for v in region), round(thr, 4), res)
    ok0 = _MAP_OK_CACHE.get(key)
    if ok0 is None:
        ok0 = np.ones(len(P), bool)
        if map_clear is not None:
            ok0 &= np.asarray(map_clear(P), float) >= thr
        if len(_MAP_OK_CACHE) > 16:
            _MAP_OK_CACHE.clear()
        _MAP_OK_CACHE[key] = ok0
    ok = ok0.copy()
    blocked = np.zeros(len(P), bool)
    for p in list(fixed_polys) + list(placed_polys):
        lo, hi = p.min(0) - thr - res, p.max(0) + thr + res
        cand = (P[:, 0] >= lo[0]) & (P[:, 0] <= hi[0]) & (P[:, 1] >= lo[1]) & (P[:, 1] <= hi[1])
        if cand.any():
            idx = np.nonzero(cand)[0]
            blocked[idx] |= geo.points_polygon_distance(P[idx], p) < thr
    ok &= ~blocked
    grid = ok.reshape(len(ys), len(xs))
    lab, n = ndimage.label(grid)
    pts = [route_pts[0]] + list(route_pts[1:]) + list(reach)
    labs = []
    for q in pts:
        c = int((q[0] - x0) / res)
        r = int((q[1] - y0) / res)
        if not (0 <= r < len(ys) and 0 <= c < len(xs)) or lab[r, c] == 0:
            return False
        labs.append(lab[r, c])
    return len(set(labs)) == 1


def sample_layout(rng, route: Sequence, counts: Dict[str, int], map_clear: Optional[Callable] = None, fixed_polys: Sequence[np.ndarray] = (),
                  keepouts: Sequence[np.ndarray] = (), preplaced: Sequence[Dict] = (), id_prefix: str = "S1", half_width: float = 3.0,
                  wall_clear: float = 0.3, wall_side_p: float = 0.5, pair_gap: float = 0.6, min_route_clear: float = 0.9,
                  near_route: Optional[Dict[str, int]] = None, near_route_range: Tuple[float, float] = (0.3, 0.6),
                  avoid_paths: Sequence[np.ndarray] = (), path_clear: float = 0.45, reach: Sequence = (), robot_radius: float = 0.25,
                  conn_margin: float = 0.05, accept: Optional[Callable[[List[Dict]], bool]] = None, tries_per_object: int = 400,
                  max_layout_attempts: int = 200, role_of_class: Optional[Dict[str, str]] = None) -> Tuple[List[Dict], Dict]:
    """One random static layout per call (plan 3.2).  Returns (entries, log): normalised dict entries (ids ``<id_prefix>_<cls><nn>``) and the
    rejection counts by reason (summed over the attempts).  Never returns fewer objects than `counts`: raises LayoutError instead.

    route = [start_xy, goal_xy] (world/scenario coordinates, the same frame as map_clear / polygons).  counts = objects per class to place IN
    ADDITION to `preplaced` (normalised entries kept as they are, e.g. an i4_occluder); to keep the totals use ``counts - class_counts(preplaced)``
    in the caller.  Candidate positions are uniform in the band of +-half_width around the route; reject on
      wall      min over the footprint boundary of the static clearance (map_clear and fixed_polys) < wall_clear; with probability wall_side_p the
                object is instead required to stand flush at the wall (clearance in [0.02, 0.15])
      gap       polygon distance to a placed object < pair_gap
      keepout   overlap with a polygon of `keepouts` (door / aisle mouths, plus a 0.05 m margin)
      route     polygon distance to the route segment < min_route_clear (except `near_route` objects: counts per class whose distance must lie in
                near_route_range; they get role 'near_route')
      ped       polygon distance to any polyline of `avoid_paths` < path_clear
      accept    the optional callback(list of all entries) returns False (S2 extras: the generator checks the designed occlusion interval etc.)
    After all objects are placed a flood fill over the cells where the robot disc (robot_radius + conn_margin) fits must connect the route and
    every point of `reach` (source/sink regions); otherwise the whole layout is resampled (max_layout_attempts)."""
    a, b = np.asarray(route[0], float)[:2], np.asarray(route[1], float)[:2]
    ab = b - a
    L = float(np.linalg.norm(ab))
    u = ab / L
    nrm = np.array([-u[1], u[0]])
    near_route = dict(near_route or {})
    fixed_polys = [geo.as_polygon(p) for p in fixed_polys]
    keepouts = [geo.as_polygon(p) for p in keepouts]
    pre = [dict(e) for e in preplaced]
    pre_polys = [entry_polygon(e) for e in pre]
    route_seg = np.stack([a, b])
    log: Dict[str, int] = {}
    corners = np.array([a - half_width * u + half_width * nrm, a - half_width * u - half_width * nrm,
                        b + half_width * u + half_width * nrm, b + half_width * u - half_width * nrm])
    allp = np.vstack([corners] + ([np.asarray(reach, float).reshape(-1, 2)] if len(reach) else []))
    region = (float(allp[:, 0].min() - 0.5), float(allp[:, 0].max() + 0.5), float(allp[:, 1].min() - 0.5), float(allp[:, 1].max() + 0.5))
    rp = [a + (b - a) * f for f in np.linspace(0, 1, 5)]

    def bump(k):
        log[k] = log.get(k, 0) + 1

    def try_place(e, poly, placed, placed_polys, is_near, wall_side):
        bs = _boundary_samples(poly)
        sc = float(_static_clear(bs, map_clear, fixed_polys).min())
        if wall_side:
            if not (0.02 <= sc <= 0.15):
                return "wall"
        elif sc < wall_clear:
            return "wall"
        for q in placed_polys:
            if poly_distance(poly, q) < pair_gap:
                return "gap"
        for k in keepouts:
            if poly_distance(poly, k) < 0.05:
                return "keepout"
        dr = polyline_polygon_distance(route_seg, poly)
        if is_near:
            if not (near_route_range[0] <= dr <= near_route_range[1]):
                return "near_route"
        elif dr < min_route_clear:
            return "route"
        for pth in avoid_paths:
            if polyline_polygon_distance(pth, poly) < path_clear:
                return "ped"
        return None

    for attempt in range(max_layout_attempts):
        placed, placed_polys = list(pre), list(pre_polys)
        todo = []
        for cls in CLASSES:
            for k in range(int(counts.get(cls, 0))):
                todo.append((cls, k, k < int(near_route.get(cls, 0))))
        # near-route objects first (their window is the narrowest), then tall to small
        todo.sort(key=lambda t: (not t[2], ("tall", "mid", "low", "pole").index(t[0])))
        failed = False
        n_by_cls = {c: 0 for c in CLASSES}
        for cls, k, is_near in todo:
            ok = False
            for _ in range(tries_per_object):
                s = rng.uniform(0.0, L)
                lat = rng.uniform(-half_width, half_width)
                if is_near:   # a near-route object sits beside the route, in its middle part
                    s = rng.uniform(0.25 * L, 0.75 * L)
                    lat = rng.choice([-1.0, 1.0]) * rng.uniform(0.2, 1.4)
                pos = a + s * u + lat * nrm
                n_by_cls[cls] += 1
                eid = "%s_%s%02d" % (id_prefix, cls, n_by_cls[cls])
                e = _draw_entry(rng, cls, eid, pos[0], pos[1])
                wall_side = (not is_near) and rng.random() < wall_side_p
                poly = entry_polygon(e)
                why = try_place(e, poly, placed, placed_polys, is_near, wall_side)
                if why is not None:
                    bump(why)
                    n_by_cls[cls] -= 1
                    continue
                if is_near:
                    e["role"] = "near_route"
                cand = placed + [e]
                if accept is not None and not accept(cand):
                    bump("accept")
                    n_by_cls[cls] -= 1
                    continue
                placed, placed_polys = cand, placed_polys + [poly]
                ok = True
                break
            if not ok:
                bump("object_failed")
                failed = True
                break
        if failed:
            bump("attempt_failed")
            continue
        if not _connected(rp, reach, map_clear, fixed_polys, placed_polys, robot_radius, conn_margin, region):
            bump("connectivity")
            continue
        new = placed[len(pre):]
        for i, e in enumerate(new):
            e["index"] = i
        log["attempts"] = attempt + 1
        return new, log
    raise LayoutError("no layout for counts %s after %d attempts, rejections %s" % (counts, max_layout_attempts, log))
