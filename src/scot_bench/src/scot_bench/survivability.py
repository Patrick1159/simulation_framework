"""Survivability of a dynamic scene on a static map (Shi, Chen et al., IROS 2024, arXiv 2404.14848).

What the paper defines (quotes from the arXiv v1 text, Sec. IV-A.5 and Sec. V):
  * "We assume that static robots are placed at sampled positions and calculate their average
    survival time. The survival time is defined as the duration from the initial time step until one
    obstacle moves into and collides with the static robot".
  * Eq. (6)  Survivability = (1/N) sum_i min(t_i, T_max);  "t_i is the surviving time of the robot at
    the i-th sample, N is the number of robot samples, and T_max is the upper bound of the survival
    time for normalization. The N positions are sampled from a uniform grid with d_sample as the
    distance between two grid points."
  * "in the real-world tests, there is no need to actually 'place' static robots on the map. We can
    record the trajectories of all obstacles and calculate the Survivability by replaying these
    trajectories and recording survival time in these replays."  -> post-run use of recorded GT.
  * Setting: "Only disc-shaped dynamic obstacles are employed", robot = "a 2D circle with a radius of
    1m", maps "50m x 50m" with NO static obstacles; d_sample 12.5 m (9 samples per map) vs 10 m
    (16 samples): SRCC 0.932 -> 0.941. T_max is not given in the text (Fig. 4c example uses T_max = 3 s;
    the authors' code uses 12 s).
  * Normalisation (Sec. V-B): "Normalization scales the metric value so that D(M_i) in [0, 10]. Reverse
    will let D(M_i) = 10 - D(M_i) for some metrics to ensure that the high metric always indicates
    difficult maps" (survivability is a reversed metric: long survival = easy).

What we add (NOT in the paper, to be stated as our extension wherever S is reported):
  1. Static clutter: a cell is sampled only if the robot disc fits there, i.e. its signed distance to the
     static obstacles (occupancy-map non-free cells, unknown cells counted as non-free, plus the
     footprints of our occluders/clutter) is >= robot_radius.
  2. Operating region instead of the whole map: only cells within W of the straight start->goal
     segment (the reference path the harness publishes, arena_ref_path.py) are sampled, because
     Arena maps are much larger than the scene (rooms1 130 x 130 m, scene ~16 m) and a
     whole-map mean tends to T_max for every scene.  W is derived, see :func:`default_half_width`.
  3. Time origin = robot start ("go"); obstacles = pedestrian discs of the radius used by the GT /
     collision metric.

The result depends on (d_sample, T_max, W, robot radius, obstacle radius); report them with S.
"""
import dataclasses
import math
import os
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from . import geometry as geo
from .difficulty import SurvivabilityResult, first_hit_times
from .io_csv import GT

# ----------------------------------------------------------------------------- parameters
D_SAMPLE = 0.5      # [m] grid spacing; authors' code value. Paper: d_sample 12.5 -> 10 m changes SRCC 0.932 -> 0.941 (insensitive)
T_MAX = 12.0        # [s] authors' code value (paper text gives none; Fig. 4c toy example uses 3 s)
V_PED_MAX = 1.4     # [m/s] upper end of the scripted pedestrian speed range (sample_scenes.RANGES speed 1.0-1.4)
PLAN_HORIZON = 4.0  # [s] decision horizon (labeler.label_run plan_horizon = T-MPC horizon)


def default_half_width(robot_radius: float, obstacle_radius: float, v_ped_max: float = V_PED_MAX,
                       horizon: float = PLAN_HORIZON) -> float:
    """Half-width W of the operating region around the start->goal segment.

    W = r_robot + r_obs + v_ped_max * horizon.  Reading: a pedestrian that starts farther than W from
    the route cannot touch a robot that stays on the route within one planning horizon, so it can
    not enter any decision of a perception-based planner; cells farther than W are therefore not
    part of the robot's operating region.  (0.25 + 0.25 + 1.4 * 4 = 6.1 m.)  This is a modelling
    choice, not from the paper (the paper has no region: the whole 50 m x 50 m map is sampled);
    ``sensitivity_W`` reports S(W) so a reader can see how much depends on it.
    """
    return float(robot_radius + obstacle_radius + v_ped_max * horizon)


# ----------------------------------------------------------------------------- static free space
class OccGrid(object):
    """ROS map_server occupancy image as a signed-clearance field (mirror of harness map_check.OccMap).

    free = trinary rule p=(255-v)/255 < free_thresh; every other cell (occupied AND unknown gray) is
    non-free; outside the image is non-free.  ``signed_clearance`` is the distance [m] from a point to
    the nearest non-free cell boundary (free cell: EDT distance - res/2; non-free or outside: -res/2).
    Resolution = the map's (0.05-0.1 m for the Arena maps); the clearance is exact up to res/2."""

    def __init__(self, map_dir: str):
        import yaml
        from PIL import Image
        from scipy import ndimage
        y = yaml.safe_load(open(os.path.join(map_dir, "map.yaml")))
        self.name = os.path.basename(os.path.normpath(map_dir))
        self.res = float(y["resolution"])
        self.origin = [float(v) for v in y["origin"]]
        v = np.array(Image.open(os.path.join(map_dir, y["image"])).convert("L"), float)
        if y.get("negate", 0):
            v = 255 - v
        p = (255.0 - v) / 255.0
        self.free = p < float(y.get("free_thresh", 0.196))
        self.h, self.w = self.free.shape
        self.dist = ndimage.distance_transform_edt(self.free) * self.res

    def signed_clearance(self, xy) -> np.ndarray:
        xy = np.asarray(xy, float).reshape(-1, 2)
        c = np.rint((xy[:, 0] - self.origin[0]) / self.res).astype(int)
        r = np.rint(self.h - 1 - (xy[:, 1] - self.origin[1]) / self.res).astype(int)
        ins = (r >= 0) & (r < self.h) & (c >= 0) & (c < self.w)
        out = np.full(len(xy), -0.5 * self.res)
        rr, cc = r[ins], c[ins]
        out[ins] = np.where(self.free[rr, cc], self.dist[rr, cc] - 0.5 * self.res, -0.5 * self.res)
        return out

    def bounds(self):
        return (self.origin[0], self.origin[0] + self.w * self.res, self.origin[1], self.origin[1] + self.h * self.res)


def load_map(name_or_dir: str, maps_root: Optional[str] = None) -> OccGrid:
    """``name_or_dir`` is a directory with map.yaml, or an Arena map name resolved as
    <maps_root>/<name>/map (Arena layout) or <maps_root>/<name>."""
    if os.path.isfile(os.path.join(name_or_dir, "map.yaml")):
        return OccGrid(name_or_dir)
    for cand in (os.path.join(maps_root or "", name_or_dir, "map"), os.path.join(maps_root or "", name_or_dir)):
        if os.path.isfile(os.path.join(cand, "map.yaml")):
            return OccGrid(cand)
    raise FileNotFoundError("map %r not found (root %r)" % (name_or_dir, maps_root))


def static_clearance_fn(occ_map=None, polygons: Sequence[np.ndarray] = ()) -> Callable[[np.ndarray], np.ndarray]:
    """Signed distance of points to the union of the map's non-free cells and the polygons (world frame).
    Free space for a robot of radius r is {clearance >= r}.  ``occ_map`` is anything with
    ``signed_clearance(xy)`` (OccGrid or harness map_check.OccMap)."""
    polys = [geo.as_polygon(p) for p in polygons]
    boxes = [(p.min(axis=0), p.max(axis=0)) for p in polys]

    def fn(pts):
        pts = np.asarray(pts, float).reshape(-1, 2)
        d = np.full(len(pts), np.inf)
        if occ_map is not None:
            d = np.minimum(d, occ_map.signed_clearance(pts))
        for poly, (lo, hi) in zip(polys, boxes):
            # a polygon can only lower d of the points whose bounding-box distance to it is below the current d (exact: box distance <= polygon distance)
            g = np.hypot(np.maximum(0.0, np.maximum(lo[0] - pts[:, 0], pts[:, 0] - hi[0])), np.maximum(0.0, np.maximum(lo[1] - pts[:, 1], pts[:, 1] - hi[1])))
            idx = np.nonzero(g < d)[0]
            if len(idx):
                d[idx] = np.minimum(d[idx], geo.points_polygon_distance(pts[idx], poly))
        return d
    if occ_map is not None:      # no point outside the map is free: (x0, x1, y0, y1) of the map plus one cell, for region_cells(bounds=)
        r = occ_map.res
        fn.bounds = (occ_map.origin[0] - r, occ_map.origin[0] + (occ_map.w + 1) * r, occ_map.origin[1] - r, occ_map.origin[1] + (occ_map.h + 1) * r)
    return fn


# ----------------------------------------------------------------------------- region and sampling
def region_cells(start_xy, goal_xy, half_width: float, d_sample: float, clearance: Callable,
                 robot_radius: float, bounds=None) -> Tuple[np.ndarray, int]:
    """World-aligned grid (cell centres at (k+0.5)*d_sample) of the capsule {dist(p, segment start-goal)
    <= half_width}, kept where clearance(p) >= robot_radius.  Returns (points, n_in_region).
    ``bounds`` (x0, x1, y0, y1): only grid lines inside it are built (same points when no point outside it
    is free, e.g. clearance.bounds of a map; a 1 km half-width is 16 million cells otherwise); n_in_region
    then counts only those."""
    s, g = np.asarray(start_xy, float)[:2], np.asarray(goal_xy, float)[:2]
    lo = np.minimum(s, g) - half_width
    hi = np.maximum(s, g) + half_width
    xs = (np.floor(lo[0] / d_sample) + 0.5 + np.arange(int(np.ceil((hi[0] - lo[0]) / d_sample)) + 2)) * d_sample
    ys = (np.floor(lo[1] / d_sample) + 0.5 + np.arange(int(np.ceil((hi[1] - lo[1]) / d_sample)) + 2)) * d_sample
    if bounds is not None:
        xs = xs[(xs >= bounds[0]) & (xs <= bounds[1])]
        ys = ys[(ys >= bounds[2]) & (ys <= bounds[3])]
    X, Y = np.meshgrid(xs, ys)
    pts = np.stack([X.ravel(), Y.ravel()], axis=1)
    pts = pts[geo._point_segment_dist(pts, s, g) <= half_width + 1e-9] if len(pts) else pts
    n_region = len(pts)
    free = clearance(pts) >= robot_radius - 1e-9
    return pts[free], n_region


@dataclass
class SurvivabilityReport:
    S: float
    S_norm: float
    difficulty_0_10: float
    n_cells: int                 # sampled (free) cells
    n_region: int                # cells in the capsule before the free-space filter
    frac_cells_hit: float        # share of cells with t_i < T_max
    t_max: float
    d_sample: float
    half_width_W: float
    robot_radius: float
    obstacle_radius: Dict[int, float]
    t_origin: float              # absolute time of the time origin (post-run: t_go; pre-run: 0 = script clock)
    gt_span_after_origin_s: float  # time covered by the obstacle trajectories after the origin (held afterwards)
    source: str                  # 'script' | 'gt'
    start_xy: List[float] = field(default_factory=list)
    goal_xy: List[float] = field(default_factory=list)
    map: Optional[str] = None
    extras: dict = field(default_factory=dict)

    def to_dict(self):
        d = dataclasses.asdict(self)
        d["obstacle_radius"] = {str(k): v for k, v in self.obstacle_radius.items()}
        return d


def survivability_region(gt: GT, radii, start_xy, goal_xy, clearance: Callable, robot_radius: float,
                         t_origin: float, t_max: float = T_MAX, d_sample: float = D_SAMPLE,
                         half_width: Optional[float] = None, source: str = "gt",
                         map_name: Optional[str] = None, v_ped_max: float = V_PED_MAX,
                         horizon: float = PLAN_HORIZON, max_gap: float = 1.0, clip: bool = False) -> SurvivabilityReport:
    """Eq. (6) on the sampled free cells of the operating region.  ``gt``: id -> (t, xy) obstacle
    centres in the world frame (absolute time), held at their last sample afterwards; ``radii``: float
    or {id: radius}.  Cells overlapping an obstacle disc (centre distance <= r_obs + robot_radius, the
    collision criterion of arena_metrics) at the origin get t_i = 0."""
    mean_r = float(np.mean(list(radii.values()))) if isinstance(radii, dict) and radii else (
        float(radii) if not isinstance(radii, dict) else 0.25)
    W = default_half_width(robot_radius, mean_r, v_ped_max, horizon) if half_width is None else float(half_width)
    pts, n_region = region_cells(start_xy, goal_xy, W, d_sample, clearance, robot_radius, getattr(clearance, "bounds", None) if clip else None)
    if len(pts) == 0:
        raise ValueError("no free cell in the operating region (W=%.2f)" % W)
    gt_win = {k: _window(t, xy, t_origin, t_origin + t_max, max_gap) for k, (t, xy) in gt.items()}
    gt_win = {k: v for k, v in gt_win.items() if v is not None}
    th = first_hit_times(pts, gt_win, radii, robot_radius, t_origin, max_gap=max_gap + 1e9) if gt_win else np.full(len(pts), np.inf)
    ti = np.minimum(th - t_origin, t_max)
    S = float(ti.mean())
    span = max([float(t[-1]) for t, _ in gt.values()] or [t_origin]) - t_origin
    rad = {k: (radii[k] if isinstance(radii, dict) else float(radii)) for k in gt}
    return SurvivabilityReport(
        S=S, S_norm=S / t_max, difficulty_0_10=10.0 * (1.0 - S / t_max), n_cells=len(pts), n_region=n_region,
        frac_cells_hit=float((ti < t_max - 1e-9).mean()), t_max=float(t_max), d_sample=float(d_sample),
        half_width_W=float(W), robot_radius=float(robot_radius), obstacle_radius=rad, t_origin=float(t_origin),
        gt_span_after_origin_s=float(span), source=source,
        start_xy=[float(v) for v in np.asarray(start_xy)[:2]], goal_xy=[float(v) for v in np.asarray(goal_xy)[:2]],
        map=map_name)


def _window(t, xy, t0, t1, max_gap):
    """Samples of one obstacle trajectory needed for [t0, t1], plus one neighbour each side, and the
    last sample extended to t1 (held), so that first_hit_times sees the hold phase.  Gaps in a
    recorded GT longer than max_gap are bridged linearly (the trajectories are the commanded GT)."""
    t = np.asarray(t, float)
    xy = np.asarray(xy, float)
    if len(t) == 0:
        return None
    if t[-1] < t1:                                   # hold the last position
        t = np.append(t, t1)
        xy = np.vstack([xy, xy[-1]])
    if t[0] > t0:                                    # hold the first position back to the origin
        t = np.insert(t, 0, t0)
        xy = np.vstack([xy[0], xy])
    i0 = max(int(np.searchsorted(t, t0, side="right")) - 1, 0)
    i1 = min(int(np.searchsorted(t, t1, side="left")) + 1, len(t))
    t, xy = t[i0:i1], xy[i0:i1]
    return (t, xy) if len(t) >= 2 else None


def sensitivity(gt: GT, radii, start_xy, goal_xy, clearance, robot_radius, t_origin,
                widths: Sequence[Optional[float]] = (1.0, 2.0, 3.0, None, 10.0, 1e3), t_max: float = T_MAX,
                d_sample: float = D_SAMPLE) -> List[dict]:
    """S for a list of half-widths (None = default W); 1e3 = the whole free map within reach."""
    out = []
    for w in widths:
        r = survivability_region(gt, radii, start_xy, goal_xy, clearance, robot_radius, t_origin, t_max, d_sample, w, clip=True)   # n_region is not reported here
        out.append({"W": r.half_width_W, "S": r.S, "difficulty_0_10": r.difficulty_0_10, "n_cells": r.n_cells,
                    "frac_cells_hit": r.frac_cells_hit})
    return out


# ----------------------------------------------------------------------------- pre-run (scenario script)
def scenario_gt(scn, offset=(0.0, 0.0), horizon: Optional[float] = None) -> GT:
    """Scripted pedestrian trajectories of a scenario as a GT dict in the world frame (local + offset),
    time = script clock (0 at go).  Positions are held after scn.duration (as the scene node does)."""
    from .trajectory import build_trajectories, trajectories_to_gt
    if horizon is not None and horizon > scn.duration:
        scn = dataclasses.replace(scn, duration=float(horizon))
    gt = trajectories_to_gt(build_trajectories(scn))
    off = np.asarray(offset, float)
    return {k: (t, xy + off) for k, (t, xy) in gt.items()}


def score_scenario(scene, map_name: Optional[str] = None, maps_root: Optional[str] = None, occ_map=None,
                   robot_radius: Optional[float] = None, t_max: float = T_MAX, d_sample: float = D_SAMPLE,
                   half_width: Optional[float] = None, with_sensitivity: bool = False) -> SurvivabilityReport:
    """PRE-RUN survivability of a scenario yaml (path or dict) on its Arena map.  This is the function the
    scene sampler calls.  The scenario coordinates are local; world = local + scene ``arena.offset``.
    The map is taken from ``map_name`` (else the scene's ``arena.map``, else ``sampled.map``); with none
    the free space is only limited by the occluders.  No ROS needed.
        rep = score_scenario("scene.yaml", maps_root="/ws/src/arena/simulation-setup/worlds")
        rep.S, rep.difficulty_0_10 ...
    """
    import yaml
    from .scenario import load_scenario, scenario_from_dict
    raw = yaml.load(open(scene), Loader=yaml.CSafeLoader) if isinstance(scene, str) else scene
    scn = load_scenario(scene) if isinstance(scene, str) else scenario_from_dict(raw)
    arena = raw.get("arena", {}) or {}
    off = np.array(arena.get("offset", [0.0, 0.0]), float)
    name = map_name or arena.get("map") or (raw.get("sampled", {}) or {}).get("map")
    if occ_map is None and name:
        occ_map = load_map(name, maps_root)
    polys = [np.array(o.polygon, float) + off for o in scn.occluders]
    from .static_layout import clutter_polygons      # list form and dict form (box / cylinder), one parser for metrics, node and survivability
    polys.extend(p for _, p in clutter_polygons(arena, off))
    r_rob = float(scn.robot.radius if robot_radius is None else robot_radius)
    gt = scenario_gt(scn, off)
    rad = {p.id: p.radius for p in scn.pedestrians}
    clear = static_clearance_fn(occ_map, polys)
    s = np.array(scn.robot.start[:2]) + off
    g = np.array(scn.robot.goal[:2]) + off
    rep = survivability_region(gt, rad, s, g, clear, r_rob, 0.0, t_max, d_sample, half_width, "script", name)
    if with_sensitivity:
        rep.extras["sensitivity_W"] = sensitivity(gt, rad, s, g, clear, r_rob, 0.0, t_max=t_max, d_sample=d_sample)
    return rep


def _rect(cx, cy, sx, sy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)]
    return np.array([[cx + c * x - s * y, cy + s * x + c * y] for x, y in pts])


# ----------------------------------------------------------------------------- post-run (recorded GT)
def script_clock_origin(gt: GT, eps: float = 0.01) -> Optional[float]:
    """Absolute time at which the scripted pedestrians first move (> eps from their first pose): the
    scene node's script clock starts at /scot_arena/go, the metrics' t_go is the first goal message
    (a few 100 ms later), so S(t_origin = t_go) and S(script origin) differ by this shift."""
    ts = []
    for t, xy in gt.values():
        mv = np.nonzero(np.linalg.norm(xy - xy[0], axis=1) > eps)[0]
        if len(mv):
            ts.append(float(t[mv[0]]))
    return min(ts) if ts else None


def score_run(gt: GT, radii, start_xy, goal_xy, t_go: float, clearance: Callable, robot_radius: float,
              t_max: float = T_MAX, d_sample: float = D_SAMPLE, half_width: Optional[float] = None,
              map_name: Optional[str] = None, with_sensitivity: bool = False) -> SurvivabilityReport:
    """POST-RUN survivability from the recorded GT (csv/gt.csv, world frame, absolute time) with the time
    origin at the robot start t_go.  Same cells, same radii as :func:`score_scenario`."""
    rep = survivability_region(gt, radii, start_xy, goal_xy, clearance, robot_radius, t_go, t_max, d_sample,
                               half_width, "gt", map_name)
    t0 = script_clock_origin(gt)
    rep.extras["script_origin_minus_t_go_s"] = None if t0 is None else float(t0 - t_go)
    if with_sensitivity:
        rep.extras["sensitivity_W"] = sensitivity(gt, radii, start_xy, goal_xy, clearance, robot_radius, t_go,
                                                  t_max=t_max, d_sample=d_sample)
    return rep
