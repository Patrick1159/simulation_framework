"""Scripted-pedestrian builders for the study scene matrix (plan scene_build_plan.md sec. 4, 6, 8.2; Agent C).

One builder per interaction I1-I6, I9, I10. The motion library (``motion_library``) is NOT edited and mostly not used (it carries its pre-roll in
``t0 < 0``, which a progress-trigger start cannot retime); the path / speed-program machinery of ``motion`` is reused.

Conventions (see also ``scene_stats``):
* every agent is a ``timed`` trajectory on the grid t = 0, dt, ..., duration. It is HELD at its first sample (an invisible pose, checked along the route
  prefix by ``scene_stats.onset_hold_ok``) until its onset ``t_on >= tau*(0.5 m)``; there is NO pre-roll. One scene therefore runs under both start modes:
  ``time`` (script clock from GO) and ``progress`` (the clock of a sync group starts when the robot reaches progress s*).
* every agent carries ``start: {sync_group, s_trigger_m, tau_trigger_s}`` (ped entry key AND ``trajectory.meta.start``); members of one designed
  interaction share one sync group. ``study.sync_groups`` lists them.
* designed against the nominal robot (straight start -> goal, rest until t_lag = 0.75 s, then v_ref = 1.2 m/s). The camera sees 87 deg, axial depth 0.3-7 m.
* static input: a :class:`Structure` (``structure.json`` of agent A) plus clutter entries in the schema of plan sec. 3.1; polygons come from
  ``scot_bench.static_layout`` when agent B's module is importable, else from a local stub with the same contract.

Every builder returns a :class:`Built` (agents, pairs, events, info) or raises :class:`BuildFailed`. :func:`make_scene` retries a builder with fresh draws,
assembles the scene dict and validates it (``validate_scenario(..., held_onset=True)`` plus the study checks).
"""
import json
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from . import geometry as geo
from . import motion as mo
from . import scene_stats as ss
from .motion_library import _min_dist_lines
from .scenario import CAMERA_AHEAD, default_radius, scenario_from_dict
from .survivability import static_clearance_fn
from .trajectory import Trajectory
from .validator import PED_GAP_MARGIN, validate_scenario
from .waypoint_graph import WaypointGraph, free_bounds, segment_min_clearance

try:                                     # agent B's module (plan 3.1); a local stub with the same contract is used until it lands
    from . import static_layout as _SL
except Exception:                        # pragma: no cover
    _SL = None

DT = ss.DT
VREF, T_LAG = ss.VREF, ss.T_LAG
SPEED_PERSON = (1.0, 1.4)
SPEED_I10 = (0.3, 1.0)
BANDS_DENSITY = {"low": (1, 3), "mid": (4, 8), "high": (9, 15)}
SKINS = ("arena_actor1", "arena_actor2")
OCCLUDES_H = 1.5        # D4: an object occludes iff it is at least this tall
I10_SIZES = {"robot": lambda r: [0.5, 0.4, float(r.uniform(0.3, 0.5))],
             "cart": lambda r: [float(r.uniform(0.8, 1.0)), 0.5, 0.9],
             "box": lambda r: [0.3, 0.3, float(r.uniform(0.2, 0.3))]}
I10_COLOR = {"robot": [0.15, 0.15, 0.2, 1.0], "cart": [0.45, 0.3, 0.15, 1.0], "box": [0.75, 0.6, 0.35, 1.0]}


class BuildFailed(Exception):
    pass


def _rot(v, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def _rect(cx, cy, sx, sy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[cx + c * x - s * y, cy + s * x + c * y] for x, y in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))])


# ------------------------------------------------------------------------------------------------ static input
@dataclass
class Structure:
    """``structure.json`` as agent A writes it (plan 2.1): polygons with height / kind, fixed route, named regions, floor_z. Tolerant reader."""
    polys: List[dict] = field(default_factory=list)       # {id, kind, height, polygon}
    start: Optional[List[float]] = None                   # x, y, yaw
    goal: Optional[List[float]] = None
    route_pts: Optional[List[List[float]]] = None        # bent reference path (global planner) when given; else start -> goal
    regions: Dict[str, dict] = field(default_factory=dict)
    floor_z: float = 0.0
    name: str = ""

    @classmethod
    def from_dict(cls, d: dict) -> "Structure":
        items = list(d.get("polygons", []))
        for key, kind in (("walls", "wall"), ("racks", "rack"), ("pillars", "pillar"), ("jambs", "jamb")):
            for it in d.get(key, []):
                items.append(dict({"kind": kind}, **it))
        polys = []
        for k, it in enumerate(items):
            polys.append({"id": str(it.get("id", "s%d" % k)), "kind": it.get("kind", "wall"), "height": float(it.get("height", 2.5)),
                          "polygon": np.asarray(it["polygon"], float)})
        r = d.get("route") or (d.get("routes") or [None])[0]
        start = goal = None
        if r:
            s, g = list(r["start"]), list(r["goal"])
            if len(s) == 2:
                s.append(math.atan2(g[1] - s[1], g[0] - s[0]))
            start, goal = [float(v) for v in s], [float(v) for v in g[:2]]
        rp = None
        if r:
            for key in ("waypoints", "points", "polyline", "path"):
                if r.get(key):
                    rp = [[float(q[0]), float(q[1])] for q in r[key]]
        regs = d.get("regions", {})
        if isinstance(regs, list):
            regs = {str(x.get("id", i)): x for i, x in enumerate(regs)}
        return cls(polys, start, goal, rp, regs, float(d.get("floor_z", 0.0)), str(d.get("name", "")))

    @classmethod
    def load(cls, path: str) -> "Structure":
        return cls.from_dict(json.load(open(path)))

    def occluding(self):
        return [(p["id"], p["polygon"]) for p in self.polys if p["height"] >= OCCLUDES_H]

    def all_polys(self):
        return [p["polygon"] for p in self.polys]


def clutter_entries(clutter) -> List[dict]:
    """Normalised clutter dicts (plan 3.1). The legacy list form [cx, cy, sx, sy, h, yaw] is accepted."""
    if _SL is not None and hasattr(_SL, "clutter_entries"):
        try:
            return _SL.clutter_entries({"clutter": list(clutter)})
        except Exception:
            pass
    out = []
    for k, c in enumerate(clutter):
        if isinstance(c, dict):
            e = dict(c)
        else:
            e = {"shape": "box", "x": c[0], "y": c[1], "sx": c[2], "sy": c[3], "h": c[4], "yaw": c[5]}
        e.setdefault("id", "c%d" % k)
        e.setdefault("shape", "box")
        e.setdefault("yaw", 0.0)
        h = float(e.get("h", 1.0))
        e.setdefault("cls", "pole" if e["shape"] == "cyl" and e.get("r", 1.0) <= 0.1 else "low" if h < 0.7 else "mid" if h < 1.5 else "tall")
        e.setdefault("occludes", h >= OCCLUDES_H)
        e.setdefault("role", "layout")
        out.append(e)
    return out


def clutter_polygon(e: dict) -> np.ndarray:
    if e.get("shape", "box") == "cyl":
        a = np.linspace(0, 2 * math.pi, 16, endpoint=False)
        return np.stack([e["x"] + e["r"] * np.cos(a), e["y"] + e["r"] * np.sin(a)], 1)
    return _rect(e["x"], e["y"], e["sx"], e["sy"], e.get("yaw", 0.0))


# ------------------------------------------------------------------------------------------------ fast clearance (opt-in)
_RASTER_CACHE: Dict = {}


def raster_clearance_fn(occ, struct_polys, clutter_polys=(), res: float = 0.025, key=None):
    """Clearance of ``static_clearance_fn(occ, struct_polys + clutter_polys)`` with the structure polygons replaced by a once-per-map distance transform
    (raster of ``res`` m, bilinear lookup, error <= ~res); the clutter polygons stay exact (few, bounding-box culled). Used for the builders' many
    waypoint-graph and free-line queries; the study checks still use the exact function."""
    from scipy import ndimage
    ck = (key, res)
    ent = _RASTER_CACHE.get(ck) if key is not None else None
    if ent is None:
        x0, x1, y0, y1 = occ.bounds()
        nx, ny = int(np.ceil((x1 - x0) / res)), int(np.ceil((y1 - y0) / res))
        inside = np.zeros((ny, nx), bool)
        for poly in struct_polys:
            poly = geo.as_polygon(poly)
            lo, hi = poly.min(0), poly.max(0)
            c0, c1 = max(0, int((lo[0] - x0) / res) - 1), min(nx, int((hi[0] - x0) / res) + 2)
            r0, r1 = max(0, int((lo[1] - y0) / res) - 1), min(ny, int((hi[1] - y0) / res) + 2)
            if c1 <= c0 or r1 <= r0:
                continue
            gx, gy = np.meshgrid(x0 + (np.arange(c0, c1) + 0.5) * res, y0 + (np.arange(r0, r1) + 0.5) * res)
            inside[r0:r1, c0:c1] |= geo.points_in_polygon(np.stack([gx.ravel(), gy.ravel()], 1), poly).reshape(gx.shape)
        dist = np.maximum(ndimage.distance_transform_edt(~inside) * res - 0.5 * res, 0.0)
        ent = (x0, y0, nx, ny, dist)
        if key is not None:
            _RASTER_CACHE[ck] = ent
    x0, y0, nx, ny, dist = ent
    clutter = [geo.as_polygon(q) for q in clutter_polys]
    boxes = [(q.min(0), q.max(0)) for q in clutter]

    def fn(pts):
        pts = np.asarray(pts, float).reshape(-1, 2)
        d = np.asarray(occ.signed_clearance(pts), float)
        fx, fy = (pts[:, 0] - x0) / res - 0.5, (pts[:, 1] - y0) / res - 0.5
        inb = (fx >= 0) & (fx <= nx - 1) & (fy >= 0) & (fy <= ny - 1)
        if inb.any():
            v = ndimage.map_coordinates(dist, [fy[inb], fx[inb]], order=1, mode="nearest")
            d[inb] = np.minimum(d[inb], v)
        for q, (lo, hi) in zip(clutter, boxes):
            g = np.hypot(np.maximum(0.0, np.maximum(lo[0] - pts[:, 0], pts[:, 0] - hi[0])), np.maximum(0.0, np.maximum(lo[1] - pts[:, 1], pts[:, 1] - hi[1])))
            idx = np.nonzero(g < d)[0]
            if len(idx):
                d[idx] = np.minimum(d[idx], geo.points_polygon_distance(pts[idx], q))
        return d
    return fn


# ------------------------------------------------------------------------------------------------ context
class StudyCtx(object):
    """Everything a builder needs: nominal robot, static geometry (clearance field, occluders), waypoint graph, rng."""

    def __init__(self, rng, occ=None, structure: Optional[Structure] = None, clutter: Sequence = (), start=None, goal=None, duration: Optional[float] = None,
                 map_name: str = "map_empty", vref: float = VREF, t_lag: float = T_LAG, allow_hidden_dwell: bool = False, graph_clear: float = 0.45, route=None):
        self.rng = rng
        self.occ = occ
        self.structure = structure or Structure()
        self.map_name = map_name
        start = start if start is not None else self.structure.start
        goal = goal if goal is not None else self.structure.goal
        if start is None or goal is None:
            raise ValueError("start / goal missing (neither given nor in the structure route)")
        start = list(start)
        route = route if route is not None else self.structure.route_pts
        self.nom = ss.Nominal(start, goal, vref, t_lag, route)
        self.route_pts = [list(map(float, q)) for q in self.nom.pts]
        self.start = (float(start[0]), float(start[1]), self.nom.yaw)
        self.goal = tuple(float(v) for v in goal[:2])
        self.vref, self.t_lag = float(vref), float(t_lag)
        self.dt = DT
        self.duration = float(duration) if duration is not None else math.ceil((self.nom.t_goal + 12.0) / DT - 1e-9) * DT      # D14
        self.r_ped, self.r_robot = 0.25, 0.25
        self.clutter = clutter_entries(clutter)
        self.clutter_polys = [clutter_polygon(e) for e in self.clutter]
        self.occluders = self.structure.occluding() + [("clu_%s" % e["id"], p) for e, p in zip(self.clutter, self.clutter_polys) if e.get("occludes")]
        self.clear_fn = static_clearance_fn(occ, self.structure.all_polys() + self.clutter_polys)
        self.exact_clear_fn = self.clear_fn           # the exact function, used by the final study checks
        self.fast_clear = False
        self.allow_hidden_dwell = allow_hidden_dwell
        self.extension_avoid = None
        self.d_in = None                 # straight approach leg [m] of an anchored walk (default 2.0; a narrow map sets it shorter)
        self.bg_window_s = None
        self.bg_axis_only = False
        self.bg_max_cand, self.bg_t_in_min, self.bg_lanes, self.i6_max_cand = 200, 0.0, False, 300     # background-density loop settings (the matrix overrides them)
        self.route_extension = "retrace"      # "sink": an agent whose script is shorter than the scene walks on to far graph nodes instead of retracing its last leg (see _sink_leg)
        self.rel_shifts = REL_SHIFTS          # relative group shifts a background candidate must survive (see _pair_ok); the matrix relaxes it for I6 high
        self.clock = "person"                 # "person" (default, study_v1 / pilot_v1): one sync group per background person; "scene": every agent of the scene shares one sync group / trigger
        self.scene_group = "g1"               # the group name of the scene clock
        self.n_peds = None                    # total number of persons in the scene (core + background); None = the density band decides (study_v1)
        self.person_occ_stats = False         # opt-in: study.params.person_occlusion_designed_s / n_person_occl_gt1s (scene_stats.person_occlusion)
        self.bg_mode = "walkers"              # background persons: "walkers" (add_background, scripted one-person walks) or "crowd" (crowd_sim.add_crowd: offline
                                              # social-force simulation among the background persons, replayed open loop; needs clock "scene" and n_peds)
        if occ is not None:
            bounds = free_bounds(occ)
        else:
            allp = np.vstack(self.structure.all_polys() + self.clutter_polys + [np.array([self.start[:2], self.goal])])
            bounds = (allp[:, 0].min() - 5, allp[:, 0].max() + 5, allp[:, 1].min() - 5, allp[:, 1].max() + 5)
        self._graph_clear = graph_clear
        self.graph = WaypointGraph.build(self.clear_fn, bounds, clear=graph_clear)
        self.next_id = 101
        self.stats: Dict[str, int] = {}

    def use_fast_clearance(self, key):
        """Opt-in: swap ``clear_fn`` (and rebuild the waypoint graph and the hidden-node cache) for the raster version; ``key`` names the map (cache key)."""
        if self.occ is None:
            return
        self.clear_fn = raster_clearance_fn(self.occ, self.structure.all_polys(), self.clutter_polys, key=key)
        self.graph = WaypointGraph.build(self.clear_fn, free_bounds(self.occ), clear=self._graph_clear)
        self._hidden = None
        self.fast_clear = True

    def count(self, key):
        self.stats[key] = self.stats.get(key, 0) + 1

    def speed(self):
        return float(self.rng.uniform(*SPEED_PERSON))

    def new_id(self):
        i = self.next_id
        self.next_id += 1
        return i

    def free_along(self, p, u, r, max_len=45.0, step=0.1) -> float:
        """Free length from p along u (clearance >= r + 0.2 m: the static_ped_clear margin), capped."""
        ts = np.arange(0.0, max_len + 1e-9, step)
        c = self.clear_fn(np.asarray(p, float)[None, :] + ts[:, None] * np.asarray(u, float)[None, :])
        bad = np.nonzero(c < r + 0.2)[0]
        return float(ts[bad[0] - 1]) if len(bad) and bad[0] > 0 else (0.0 if len(bad) else max_len)

    def hidden_nodes(self):
        """Waypoint-graph nodes invisible from every nominal pose up to progress 3 m (cached): candidate hold positions (pockets, aisles, rooms, arms)."""
        if getattr(self, "_hidden", None) is None:
            self._hidden = [i for i in range(self.graph.n) if not ss.held_visible(self.graph.nodes[i], self.r_ped, self.nom, self.occluders, 3.0)]
        return self._hidden

    def hold_ok(self, xy, r, t_on, s_star=None):
        return ss.onset_hold_ok(xy, r, t_on, self.nom, self.occluders, s_star)[0]


# ------------------------------------------------------------------------------------------------ agents
@dataclass
class Agent:
    id: int
    kind: str
    skin: str
    radius: float
    xy: np.ndarray                   # (K, 2) on the grid t = 0, dt, ... duration
    t_on: float
    meta: dict
    group: str = "g"
    size: Optional[List[float]] = None
    color: Optional[List[float]] = None
    start: Optional[dict] = None

    @property
    def is_person(self):
        return self.kind == "person"

    @property
    def hold_xy(self):
        return self.xy[0]

    def traj(self, dt=DT) -> Trajectory:
        return Trajectory(dt * np.arange(len(self.xy)), self.xy)

    def ped_dict(self, dt=DT) -> dict:
        meta = dict(self.meta)
        if self.start:
            meta["start"] = dict(self.start)
        d = {"id": int(self.id), "skin": self.skin, "radius": float(self.radius)}
        if not self.is_person:
            d.update(kind=self.kind, size=[float(v) for v in self.size])
            if self.color is not None:
                d["color"] = [float(v) for v in self.color]
        d["trajectory"] = {"type": "timed", "t0": 0.0, "dt": dt, "xy": np.round(self.xy, 4).tolist(), "meta": meta}
        if self.start:
            d["start"] = dict(self.start)
        return d


@dataclass
class Built:
    agents: List[Agent]
    pairs: List[dict] = field(default_factory=list)
    events: List[dict] = field(default_factory=list)
    info: dict = field(default_factory=dict)


def _guard(ctx):
    """the post-encounter guard of the walker being built (anchored_walk switches it off for background pedestrians: they only fill the density band and are covered by the scene rule of pilot_validity.py)."""
    g = getattr(ctx, "ext_guard", None)
    return g if (g and getattr(ctx, "_ext_guard_on", False)) else None


def _leg_guard_ok(ctx: StudyCtx, leg, t_cur: float, v: float, guard: dict) -> bool:
    """Post-encounter guard of a sink leg (opt-in, ``ctx.ext_guard = {"keep_m", "allowance_s"[, "leave_offsets_s"]}``). The walker reaches the start of ``leg`` at script time ``t_cur`` and walks it at
    ``v``; it leaves ``delta`` later (turn in place at the corner <= pi / 1.46 s, acceleration ramp ~ 1 s: delta in leave_offsets_s, default 0 / 1.5 / 3 / 4.5 s). At every sample of the leg
    (time t_k = t_cur + delta + length_k / v) the walker must keep ``keep_m`` from the stretch [s_at(t_k - allowance_s), s_at(t_k)] of the nominal robot route, i.e. wherever a robot that is up to
    ``allowance_s`` late can be at that time (after its arrival it stands at the goal: the stretch ends at the goal). A leg that starts inside keep_m (the walker is still at the scripted encounter) is exempt until it first gets clear of it
    and must get clear; a leg that starts clear never comes back inside."""
    nom = ctx.nom
    R = getattr(ctx, "_guard_R", None)
    if R is None:
        sg = np.arange(0.0, nom.L + 1e-9, 0.1)
        R = ctx._guard_R = (sg, np.array([nom.point(float(q), 0.0) for q in sg], float))
    sg, Rp = R
    L_ = [np.asarray(q, float) for q in leg]
    P, ell, e0 = [], [], 0.0
    for a_, b_ in zip(L_[:-1], L_[1:]):
        seg = float(np.linalg.norm(b_ - a_))
        n_ = max(2, int(np.ceil(seg / 0.25)) + 1)
        fr = np.linspace(0.0, 1.0, n_)
        P.append(a_[None, :] + fr[:, None] * (b_ - a_)[None, :])
        ell.append(e0 + fr * seg)
        e0 += seg
    P, ell = np.vstack(P), np.concatenate(ell)
    A = float(guard["allowance_s"])
    waits = np.array(guard.get("wait_s", (1.5, 3.0, 4.5)), float)         # the walker may stand at the end of the leg (turn in place, ramp) before it leaves again: that spot must stay clear too
    n_leg = len(P)
    P = np.vstack([P, np.repeat(P[-1][None, :], len(waits), axis=0)])
    D = np.linalg.norm(P[:, None, :] - Rp[None, :, :], axis=2)            # (samples, route points), once per leg
    idx = np.arange(len(sg))[None, :]
    keep = float(guard["keep_m"])
    for delta in guard.get("leave_offsets_s", (0.0, 1.5, 3.0, 4.5)):
        tk = t_cur + float(delta) + np.concatenate([ell, ell[-1] + waits * max(v, 0.3)]) / max(v, 0.3)
        hi = np.clip(nom.s_at(tk), 0.0, nom.L)
        lo = np.minimum(np.clip(nom.s_at(np.maximum(tk - A, 0.0)), 0.0, nom.L), hi)
        i0 = (lo / 0.1).astype(int)
        i1 = np.minimum(np.ceil(hi / 0.1).astype(int) + 1, len(sg))
        i1 = np.maximum(i1, i0 + 1)
        d = np.where((idx >= i0[:, None]) & (idx < i1[:, None]), D, np.inf).min(axis=1)
        if d[0] >= keep:                       # already clear of every position the late robot can have: the leg never comes back inside keep
            if d.min() < keep - 0.2:
                return False
            continue
        far = np.nonzero(d >= keep)[0]         # still inside the encounter neighbourhood: exempt until the walker first gets clear of it, then as above
        if len(far) == 0 or d[far[0]:].min() < keep - 0.2:
            return False
    return True


def _sink_leg(ctx: StudyCtx, pts, anchor_idx: int, t_cur: Optional[float] = None, v: float = 1.2):
    """Route extension that does not retrace (opt-in, ``ctx.route_extension == "sink"``): from the last route point continue to a far node of the waypoint
    graph. Candidates are nodes >= 3 m from the last point and >= 1.5 m from everything already walked (and from the meeting point ``pts[anchor_idx]`` by
    >= 3 m, so that a pair that met does not meet again), preferring the heading of the last leg (turn <= 100 deg), then the largest distance; the pick is
    random among the best 4. Returns the points to append (graph route, string-pulled) or None."""
    g = ctx.graph
    cur = np.asarray(pts[-1], float)
    u = cur - np.asarray(pts[-2], float)
    nu = float(np.linalg.norm(u))
    if nu < 1e-9:
        return None
    u = u / nu
    walked = []
    for a_, b_ in zip(pts[:-1], pts[1:]):
        a_, b_ = np.asarray(a_, float), np.asarray(b_, float)
        n_ = max(2, int(np.ceil(np.linalg.norm(b_ - a_) / 0.5)) + 1)
        walked.append(a_[None, :] + np.linspace(0.0, 1.0, n_)[:, None] * (b_ - a_)[None, :])
    walked = np.vstack(walked)
    meet = np.asarray(pts[anchor_idx], float)
    d_walk = np.min(np.linalg.norm(g.nodes[:, None, :] - walked[None, :, :], axis=2), axis=1)
    d_cur = np.linalg.norm(g.nodes - cur[None, :], axis=1)
    d_meet = np.linalg.norm(g.nodes - meet[None, :], axis=1)
    ok = (d_walk >= 1.5) & (d_cur >= 3.0) & (d_meet >= 3.0)
    if not ok.any():
        return None
    others = getattr(ctx, "extension_avoid", None)         # xy samples of the agents already in the scene: the tail of this walk keeps off their paths where it can
    if others is not None and len(others):
        d_oth = np.min(np.linalg.norm(g.nodes[:, None, :] - others[None, :, :], axis=2), axis=1)
        if (ok & (d_oth >= 2.0)).any():
            ok &= d_oth >= 2.0
    try:
        i0 = g.nearest(cur, los=True)
    except ValueError:
        return None
    from scipy.sparse.csgraph import dijkstra
    dist = dijkstra(g.cost, directed=False, indices=i0)
    ok &= np.isfinite(dist)
    if not ok.any():
        return None
    cosang = ((g.nodes - cur[None, :]) @ u) / np.maximum(d_cur, 1e-9)
    fwd = ok & (cosang >= math.cos(math.radians(100.0)))
    pool = np.nonzero(fwd if fwd.any() else ok)[0]
    ord_all = pool[np.argsort(-dist[pool])]
    best = ord_all[:4]
    if _guard(ctx) and t_cur is not None:      # guarded: after the preferred (forward-heading) nodes, every other admissible node is a candidate (a pocket behind the walker)
        rest = np.nonzero(ok & ~np.isin(np.arange(len(ok)), pool))[0]
        ord_all = np.concatenate([ord_all, rest[np.argsort(-dist[rest])]])
    ju = int(ctx.rng.integers(len(best)))              # the one rng draw of the unguarded version (the stream, hence every later pedestrian, is unchanged by the guard)
    guard = _guard(ctx)
    j0 = int(best[ju])
    try:
        route = g.pull_string(np.vstack([cur[None, :], g.nodes[g.node_path(i0, j0)]]))
    except ValueError:
        return None
    if guard and t_cur is not None and not _leg_guard_ok(ctx, route, t_cur, v, guard):
        # the leg the unguarded generator would take fails the guard: take the first admissible leg in the same preference order (ju selects among up to 4 of them); none -> keep it (soft guard:
        # the scene rule of pilot_validity.py then rejects the seed, and the rng chain of every scene whose legs pass the guard is untouched)
        acc = []
        for jj in ord_all[:int(guard.get("max_cand", 24))]:
            try:
                rt_ = g.pull_string(np.vstack([cur[None, :], g.nodes[g.node_path(i0, int(jj))]]))
            except ValueError:
                continue
            if _leg_guard_ok(ctx, rt_, t_cur, v, guard):
                acc.append(rt_)
                if len(acc) >= 4:
                    break
        if acc:
            route = acc[ju % len(acc)]
            ctx.count("route:sink_guard_changed")
        else:
            ctx.count("route:sink_guard_none")
    ctx.count("route:sink_leg")
    return [np.asarray(q, float) for q in route[1:]]


def realize(ctx: StudyCtx, pts, v: float, anchor_idx: int, t_anchor: float, dwell=None, reverse=None):
    """Route polyline -> samples on the scene grid. The agent is at ``pts[anchor_idx]`` (route node) at script time ``t_anchor`` (arrival, before a
    dwell there); it is held at pts[0] until its onset ``t_on = t_anchor - (time from rest to the anchor)``. The route is extended by retracing its last leg
    (in-place turns: designed ``meta.dwells``) until the program outlasts the scene. Returns dict(xy, t_on, meta, length) or raises BuildFailed."""
    base = [np.asarray(p, float) for p in pts]
    dwell, rev = dict(dwell or {}), set(reverse or ())
    path = prog = None
    last_err = "no attempt"
    for trial in range(12):
        pts = list(base)
        ok = False
        for _ in range(14):
            try:
                path = mo.build_path(pts, dwell, True, ctx.clear_fn, reverse_nodes=rev)
                prog = mo.speed_program(path, v)
            except (mo.PathInfeasible, ValueError) as e:
                raise BuildFailed("path: %s" % e)
            tau = prog.time_at_s(path.node_s[anchor_idx])
            t_on = round((t_anchor - tau) / ctx.dt) * ctx.dt
            if t_on + prog.total_time >= ctx.duration + 0.5:
                dws = mo.program_events(path, prog, t_on)["dwells"]
                if not any(b_ > ctx.duration - 0.6 and a_ < ctx.duration for a_, b_, _ in dws):
                    ok = True
                    break
                break
            if ctx.route_extension == "sink":
                guard = _guard(ctx)
                t_cur = (t_on + prog.time_at_s(path.node_s[-1])) if guard else None
                ext = _sink_leg(ctx, pts, anchor_idx, t_cur, v)
                if ext is not None:
                    pts.extend(ext)
                    continue
                ctx.count("route:sink_fallback_retrace")
            u = pts[-1] - pts[-2]
            L = float(np.linalg.norm(u))
            Lp = min(L, 8.0) if trial == 0 else float(ctx.rng.uniform(2.5, max(2.6, min(L, 10.0))))
            pts.append(pts[-1] - u / L * Lp)
        if ok:
            break
        last_err = "t_on %.1f total %.1f" % (t_on, prog.total_time)
    else:
        raise BuildFailed("route does not outlast the scene without a dwell at its end (%s)" % last_err)
    if t_on < 0:
        raise BuildFailed("onset %.2f < 0" % t_on)
    t, xy, _ = mo.sample_on_grid(path, prog, t_on, ctx.duration, ctx.dt, t_first=0.0)
    ev = mo.program_events(path, prog, t_on)
    if any(b > ctx.duration - 0.6 and a < ctx.duration for a, b, _ in ev["dwells"]):
        raise BuildFailed("a dwell reaches the end of the scene")
    meta = dict(v=round(float(v), 3), t_start=round(float(t_on), 3), length_m=round(path.length, 2), t_anchor=round(float(t_anchor), 3), **ev)
    return {"xy": xy, "t_on": float(t_on), "meta": meta}


def anchored_walk(ctx: StudyCtx, xp, u, T: float, v: float, r: float, tags=("study",), dwell: float = 0.0, reverse: bool = False, d_in: float = 2.0,
                  allow_graph: bool = True, max_tries: int = 60, shift_xy=None, require_free_xy=None, exit_dir=None):
    d_in = ctx.d_in if (d_in == 2.0 and getattr(ctx, "d_in", None) is not None) else d_in
    ctx._ext_guard_on = bool(tags) and tags[0] != "background"
    """A walk that passes ``xp`` with heading ``u`` at script time ``T`` (arrival; ``dwell`` s standing there, or ``reverse``: stop, turn in place and
    walk back). Source search: (1) a hidden start on the straight line behind the approach, (2) a hidden waypoint-graph node with a graph route to the
    approach point. The start must be invisible along the route prefix (``onset_hold_ok``). Returns dict(xy, t_on, meta, route) or None."""
    xp, u = np.asarray(xp, float), np.asarray(u, float)
    u = u / np.linalg.norm(u)
    a = xp - d_in * u
    ex = u if exit_dir is None else np.asarray(exit_dir, float) / np.linalg.norm(exit_dir)
    fwd = ctx.free_along(xp, ex, r, 14.0)
    guard = _guard(ctx)
    if guard and guard.get("exit", True) and dwell <= 0.0 and not reverse and fwd >= getattr(ctx, "min_exit", 2.5):      # a designed exit that is too short stays a failure (line_not_free), as without the guard
        # post-encounter exit (sink guard, see _leg_guard_ok): the exit leg Y -> b must not end in the goal region (a dead end in front of the goal traps the walker next to the parked robot); if the designed exit does, the walker leaves
        # along the next admissible direction (approach direction, then +-route tangent, then +-normal); no rng is used, so a designed exit that ends outside the goal region is unchanged
        tg_ = ctx.nom.tangent(float(ctx.nom.L) * 0.5)
        nm_ = np.array([-tg_[1], tg_[0]])
        opts = [ex] + [np.asarray(c, float) for c in (u, tg_, -tg_, nm_, -nm_)]
        chosen = None
        for k_, ex_ in enumerate(opts):
            if k_ > 0 and any(float(np.dot(ex_, o_)) > 0.995 for o_ in opts[:k_]):
                continue
            f_ = ctx.free_along(xp, ex_, r, 14.0)
            if f_ < getattr(ctx, "min_exit", 2.5):
                continue
            if float(np.linalg.norm(xp + ex_ * f_ - np.asarray(ctx.goal, float))) >= float(guard["keep_m"]):      # the exit must not end in the goal region (dead end in front of the goal: the walker is trapped there)
                chosen = (ex_, f_)
                break
        if chosen is None:
            ctx.count("walk:exit_guard_none")           # soft: the designed exit stays (the scene rule rejects the seed if it is a violation)
        else:
            if chosen[0] is not ex:
                ctx.count("walk:exit_changed")
            ex, fwd = chosen
    if fwd < getattr(ctx, "min_exit", 2.5) or float(ctx.clear_fn(a[None, :])[0]) < r + 0.2 or ctx.free_along(a, u, r, d_in) < d_in - 0.15:
        ctx.count("walk:line_not_free")
        return None
    b = xp + ex * fwd
    back = ctx.free_along(a, -u, r, 45.0)
    cands = []
    for d in np.arange(1.0, back - 0.1, 1.0):
        cands.append(("ray", a - u * d))
    if allow_graph:
        nodes = ctx.graph.nodes
        hid = ctx.hidden_nodes()
        if hid:
            dist = np.linalg.norm(nodes[hid] - a[None, :], axis=1) + ctx.rng.uniform(0.0, 3.0, len(hid))
            cands += [("graph", nodes[hid[i]]) for i in np.argsort(dist)[:40]]
    order = ctx.rng.permutation(len(cands))
    tries = 0
    for ci in order:
        kind, S = cands[ci]
        if tries >= max_tries:
            break
        S = np.asarray(S, float)
        if shift_xy is not None:
            S_chk = S + shift_xy
        else:
            S_chk = S
        if float(ctx.clear_fn(S[None, :])[0]) < r + 0.2:
            continue
        if kind == "ray":
            route = [S, a, xp, b]
            L = float(np.linalg.norm(a - S)) + d_in
        else:
            try:
                i = ctx.graph.nearest(S)
                j = ctx.graph.nearest(a, los=True)
                gp = ctx.graph.route(i, j)
                pre = ctx.graph.pull_string(np.vstack([S[None, :], gp, a[None, :]]))
            except ValueError:
                continue
            route = [np.asarray(p, float) for p in pre] + [xp, b]
            L = float(sum(np.linalg.norm(route[k + 1] - route[k]) for k in range(len(route) - 2))) + d_in
        t_on_est = T - (L / v + 0.8 * v)
        if t_on_est < ctx.t_lag + 0.5 / ctx.vref - 0.2:
            ctx.count("walk:source_too_far_for_T")
            continue
        tries += 1
        if not ctx.hold_ok(S_chk, r, t_on_est):
            ctx.count("walk:source_visible")
            continue
        anchor_idx = len(route) - 2
        try:
            if reverse:
                back_pts = list(reversed(route[:anchor_idx]))
                rr = realize(ctx, route[:anchor_idx + 1] + back_pts, v, anchor_idx, T, dwell={anchor_idx: dwell} if dwell > 0 else {}, reverse={anchor_idx})
            else:
                rr = realize(ctx, route, v, anchor_idx, T, dwell={anchor_idx: dwell} if dwell > 0 else {})
        except BuildFailed as e:
            ctx.count("walk:realize_failed:" + str(e)[:150])
            continue
        if not ctx.hold_ok(S_chk, r, rr["t_on"]):
            ctx.count("walk:source_visible_after_realize")
            continue
        if require_free_xy is not None and not require_free_xy(rr["xy"]):
            continue
        rr["meta"]["tags"] = list(tags)
        rr["route"] = route
        ctx.count("walk:ok")
        return rr
    ctx.count("walk:no_source")
    return None


def finalize_groups(ctx: StudyCtx, agents: List[Agent]) -> bool:
    """Per sync group: s*, tau* from its earliest onset; every member's held pose must stay invisible up to max(s* + 2, s_on + 1) and tau* <= t_on."""
    groups = {}
    for a in agents:
        groups.setdefault(a.group, []).append(a)
    for g, mem in groups.items():
        s_on_min = min(ss.s_on_of(a.t_on, ctx.vref, ctx.t_lag) for a in mem)
        s_star, tau = ss.group_trigger(s_on_min, ctx.vref, ctx.t_lag)
        for a in mem:
            if tau > a.t_on + 1e-9:
                return False
            ok, _ = ss.onset_hold_ok(a.hold_xy, a.radius, a.t_on, ctx.nom, ctx.occluders, s_star)
            if not ok:
                return False
            a.start = {"sync_group": g, "s_trigger_m": float(s_star), "tau_trigger_s": float(round(tau, 4))}
    return True


def _mk_agent(ctx, rr, kind="person", skin=None, group="g", radius=None, size=None, color=None, pid=None):
    if skin is None:
        skin = str(ctx.rng.choice(SKINS)) if kind == "person" else ""
    r = ctx.r_ped if radius is None else radius
    return Agent(id=ctx.new_id() if pid is None else pid, kind=kind, skin=str(skin), radius=r, xy=rr["xy"], t_on=rr["t_on"], meta=rr["meta"], group=group, size=size, color=color)


REL_SHIFTS = tuple(np.arange(-6.0, 6.01, 1.5))


def _pair_ok(ctx, agents, cand: Agent, margin=PED_GAP_MARGIN + 0.05, skip_ids=()) -> bool:
    """Gap >= margin between the disc boundaries at the nominal timing AND for every relative group shift in +-6 s (plan 4.4 constraint 3: two groups of
    a progress-mode run are each delayed or advanced by up to 3 s)."""
    tc = cand.traj()
    for o in agents:
        if o.id in skip_ids:
            continue
        shifts = (0.0,) if o.group == cand.group else getattr(ctx, "rel_shifts", REL_SHIFTS)
        for dl in shifts:
            if dl == 0.0:
                xo = o.xy
            else:                                              # the shifted copies of an agent are cached on it (it is checked against every later candidate)
                cache = o.__dict__.setdefault("_shift_cache", {})
                xo = cache.get(dl)
                if xo is None:
                    xo = cache[dl] = ss.shifted(o.traj(), dl).xy
            dx = xo - cand.xy
            d = float(np.sqrt(np.min(dx[:, 0] * dx[:, 0] + dx[:, 1] * dx[:, 1])))
            if d - o.radius - cand.radius < margin:
                ctx.count("pair:gap_violation")
                return False
    return True


# ------------------------------------------------------------------------------------------------ I1 head-on, I10 head-on / crossing core
def _headon_anchor(ctx, lam_max=0.6):
    nom = ctx.nom
    s_m = float(ctx.rng.uniform(0.40, 0.65)) * nom.L
    lam = float(ctx.rng.uniform(0.0, lam_max)) * float(ctx.rng.choice([-1.0, 1.0]))
    xp = nom.point(s_m, lam)
    return xp, -nom.tangent(s_m), float(nom.t_of_s(s_m)), s_m, lam


def build_i1(ctx: StudyCtx) -> Built:
    """I1 head-on (control): one pedestrian walks against the robot, lateral offset U(0, 0.6) m at the nominal meeting point (D6)."""
    xp, u, T, s_m, lam = _headon_anchor(ctx)
    rr = anchored_walk(ctx, xp, u, T, ctx.speed(), ctx.r_ped, ("I1",))
    if rr is None:
        raise BuildFailed("I1: no hidden source")
    ag = _mk_agent(ctx, rr, group="g1")
    cl = ss.closest_to_robot(ag.traj(), ctx.nom)
    return Built([ag], [], [{"t": cl["t"], "kind": "robot_closest", "ids": [ag.id], "params": {"dist_m": round(cl["dist"], 3)}}],
                 {"s_meet_m": round(s_m, 2), "lateral_m": round(lam, 3), "design_core_ids": [ag.id]})


# ------------------------------------------------------------------------------------------------ I2 crossing pair
def build_i2(ctx: StudyCtx, delta: float, theta: float, similar: bool = False, skins: Optional[Tuple[str, str]] = None, s_y: Optional[float] = None,
             side: Optional[float] = None, exit_along: bool = False, lead_range: Optional[Tuple[float, float]] = None) -> Built:
    """I2: two pedestrians cross in front of the robot. delta = designed gap between the disc boundaries [m], theta = relative heading [deg]; the crossing
    point Y is ``lead`` U(3, 5) m ahead of the nominal robot at the crossing time, lateral U(-1, 1) m. The pair shares one sync group."""
    nom, r = ctx.nom, ctx.rng
    side = float(r.choice([-1.0, 1.0])) if side is None else float(side)
    lead = float(r.uniform(3.0, 5.0))
    lat = float(r.uniform(-1.0, 1.0))
    if s_y is None:
        t_c = float(r.uniform(ctx.t_lag + 2.0, nom.t_goal - 2.0))
        s_r = float(nom.s_at(t_c))
        s_y = min(s_r + lead, nom.L - 0.5)
    else:       # generator-chosen crossing point (a side pocket / aisle / door mouth of the map): the robot is ``lead`` m before it at t_c
        s_y = float(s_y)
        lat = side * float(r.uniform(0.0, 0.5))      # shifted towards the source side: the 2 m approach leg (a) stays inside a corridor whose pocket mouth is straight behind Y
        lead = float(r.uniform(*lead_range)) if lead_range else lead     # anchored crossings may use a shorter lead (>= 2 m): a hidden source in a narrow map needs the time
        lead = min(lead, s_y - 1.3)         # anchored point close to the start: shorten the robot's lead so that the robot has moved >= 1.3 m
        if lead < 2.0:
            raise BuildFailed("I2: anchored crossing point s=%.1f leaves no robot time" % s_y)
        t_c = float(nom.t_of_s(s_y - lead))
        if t_c > nom.t_goal - 1.0:
            raise BuildFailed("I2: anchored crossing point s=%.1f too late" % s_y)
    Y = nom.point(s_y, lat)
    m = side * nom.normal(s_y)
    ua, ub = _rot(m, -theta / 2.0), _rot(m, theta / 2.0)
    va, vb = ctx.speed(), ctx.speed()
    target = 2 * ctx.r_ped + delta
    best = None
    for dl in np.arange(0.0, 5.0, 0.01):
        dd = _min_dist_lines(ua, va, 0.0, ub, vb, dl)
        if best is None or abs(dd - target) < abs(best[1] - target):
            best = (dl, dd)
    if abs(best[1] - target) > 0.02:
        raise BuildFailed("I2: no arrival offset gives the designed gap")
    dl = best[0] * float(r.choice([-1.0, 1.0]))
    exA = exB = None
    if exit_along:      # narrow passage (3-4 m): after the meeting point the two walk off in opposite directions ALONG the route (no free line across it)
        tg = nom.tangent(s_y) * float(r.choice([-1.0, 1.0]))
        exA, exB = tg, -tg
    ra = anchored_walk(ctx, Y, ua, t_c, va, ctx.r_ped, ("I2", "a"), exit_dir=exA)
    rb = anchored_walk(ctx, Y, ub, t_c + dl, vb, ctx.r_ped, ("I2", "b"), exit_dir=exB) if ra else None
    if ra is None or rb is None:
        raise BuildFailed("I2: no hidden source")
    sk = skins or (tuple(r.choice(SKINS, 2, replace=False)) if not similar else (SKINS[0], SKINS[0]))
    A = _mk_agent(ctx, ra, skin=sk[0], group="g1")
    B = _mk_agent(ctx, rb, skin=sk[1], group="g1")
    pc = ss.pair_closest(A.traj(), B.traj())
    pairs = [{"type": "cross", "ids": [A.id, B.id], "gap_target_m": float(delta), "theta_deg": float(theta)}]
    ev = [{"t": pc["t"], "kind": "crossing", "ids": [A.id, B.id], "params": {"delta_m": delta, "theta_deg": theta, "gap_m": round(pc["dist"] - 2 * ctx.r_ped, 3)}}]
    return Built([A, B], pairs, ev, {"delta_m": delta, "theta_deg": theta, "similar_appearance": bool(similar), "lead_m": round(lead, 2),
                                      "lateral_m": round(lat, 3), "t_cross_s": round(t_c, 2), "design_core_ids": [A.id, B.id]})


# ------------------------------------------------------------------------------------------------ I3 group
def build_i3(ctx: StudyCtx, size: int, spacing: Optional[float] = None, mode: Optional[str] = None) -> Built:
    """I3: ``size`` (2 or 3) pedestrians side by side, centre spacing U(0.55, 1.0) m (D8), walking against the robot path ('against') or across it
    ('across'). The leader's straight path is translated rigidly for the other members, so the spacing is exact."""
    nom, r = ctx.nom, ctx.rng
    d = float(r.uniform(0.55, 1.0)) if spacing is None else float(spacing)
    mode = mode or str(r.choice(["against", "across"]))
    v = ctx.speed()
    if mode == "against":
        xp, u, T, s_m, _ = _headon_anchor(ctx, 0.3)
    else:
        t_c = float(r.uniform(ctx.t_lag + 2.0, nom.t_goal - 2.0))
        s_r = float(nom.s_at(t_c))
        s_y = min(s_r + float(r.uniform(3.0, 5.0)), nom.L - 0.5)
        xp = nom.point(s_y, float(r.uniform(-0.5, 0.5)))
        u = float(r.choice([-1.0, 1.0])) * nom.normal(s_y)
        T = t_c
    nrm = np.array([-u[1], u[0]])
    offs = [0.0, d] if size == 2 else [-d, 0.0, d]
    members = []
    rr0 = anchored_walk(ctx, xp, u, T, v, ctx.r_ped, ("I3", mode), allow_graph=False)
    if rr0 is None:
        raise BuildFailed("I3: no straight hidden source")
    for o in offs:
        xy = rr0["xy"] + o * nrm[None, :]
        if float(np.min(ctx.clear_fn(xy))) < ctx.r_ped + 0.05 or not ctx.hold_ok(xy[0], ctx.r_ped, rr0["t_on"]):
            raise BuildFailed("I3: member off free space / visible")
        members.append(dict(rr0, xy=xy, meta=dict(rr0["meta"], offset_m=o)))
    sk = r.permutation(len(SKINS))
    ags = [_mk_agent(ctx, rm, skin=SKINS[int(sk[i % len(SKINS)])], group="g1") for i, rm in enumerate(members)]
    pairs = [{"type": "group", "ids": [ags[i].id, ags[j].id]} for i in range(len(ags)) for j in range(i + 1, len(ags))]
    cl = ss.closest_to_robot(ags[len(ags) // 2].traj(), nom)
    return Built(ags, pairs, [{"t": cl["t"], "kind": "robot_closest", "ids": [a.id for a in ags], "params": {"dist_m": round(cl["dist"], 3), "centre_agent": ags[len(ags) // 2].id}}],
                 {"group_size": size, "spacing_m": round(d, 3), "mode": mode, "design_core_ids": [a.id for a in ags]})


# ------------------------------------------------------------------------------------------------ I7 group crossing the route, then splitting
def _i7_proxy(ctx, xp, u, nrm, offs, v, T):
    """Straight-line proxies of the group members through xp (heading u, arrival T): {id: Trajectory} on the scene grid."""
    t = ss.time_grid(ctx.nom, ctx.duration)
    return {k + 1: Trajectory(t, (xp + o * nrm)[None, :] + (t - T)[:, None] * v * u[None, :]) for k, o in enumerate(offs)}


def _i7_sinks(ctx, P_list, u, min_turn_deg=35.0, max_first_turn_deg=110.0, min_sink_sep=2.0, tries=40):
    """One exit path per member from its split point P_j: a waypoint-graph route to a far node (>= 3 m from P_j), first-leg heading within ``max_first_turn_deg`` of
    the crossing heading ``u``, every pair of first-leg headings >= ``min_turn_deg`` apart and the sink nodes >= ``min_sink_sep`` apart. Returns a list of point
    lists (without the start P_j) or None."""
    g = ctx.graph
    from scipy.sparse.csgraph import dijkstra
    r = ctx.rng
    per = []
    for P in P_list:
        try:
            i0 = g.nearest(np.asarray(P, float), los=True)
        except ValueError:
            return None
        dist = dijkstra(g.cost, directed=False, indices=i0)
        d_cur = np.linalg.norm(g.nodes - np.asarray(P, float)[None, :], axis=1)
        ok = np.isfinite(dist) & (d_cur >= 3.0)
        per.append((i0, dist, np.nonzero(ok)[0]))
    chosen = []                                   # (route points incl. P, first-leg unit heading, sink xy)
    for m, P in enumerate(P_list):
        i0, dist, pool = per[m]
        if not len(pool):
            return None
        order = list(r.permutation(pool))[:tries]
        got = None
        for j in order:
            try:
                rt = g.pull_string(np.vstack([np.asarray(P, float)[None, :], g.nodes[g.node_path(i0, int(j))]]))
            except ValueError:
                continue
            h = rt[1] - rt[0]
            nh = float(np.linalg.norm(h))
            if nh < 1e-9:
                continue
            h = h / nh
            if math.degrees(math.acos(float(np.clip(h @ u, -1, 1)))) > max_first_turn_deg:
                continue
            if any(math.degrees(math.acos(float(np.clip(h @ c[1], -1, 1)))) < min_turn_deg or float(np.linalg.norm(rt[-1] - c[2])) < min_sink_sep for c in chosen):
                continue
            got = (rt, h, np.asarray(rt[-1], float))
            break
        if got is None:
            return None
        chosen.append(got)
    return chosen


def build_i7(ctx: StudyCtx, level: str, bands: Optional[dict] = None, size: int = 2, mode: str = "across", s_range: Optional[Tuple[float, float]] = None,
             side: Optional[float] = None, max_cand: int = 400) -> Built:
    """I7 (scenes round, plan M-A): ``size`` (2 or 3) persons side by side (centre spacing U(0.55, 1.0) m, along the route heading, as I3 'across') walk ACROSS the
    route in one sync group at one speed, so the member nearer to the robot hides the farther one; after the crossing (``d_s`` U(1.5, 2.5) m past the route) the
    members split to different sinks (first-leg headings >= 35 deg apart, sink nodes >= 2 m apart), so a hidden member re-emerges on its own path.
    Level: the longest person-person run of a core member on the nominal path (``scene_stats.person_occlusion``, all agents occlude) lies in the band of ``level``.
    Search: spacing, speed, crossing point, robot lead, side; a straight-line proxy filters (band), then the realised walks are re-measured.
    ``s_range`` / ``side``: generator-chosen crossing point (open region of M3 / M4), as for I2. Only mode 'across' is built ('file' is not implemented)."""
    if mode != "across":
        raise BuildFailed("I7: mode '%s' not implemented" % mode)
    bands = bands or ss.occlusion_bands()
    lo, hi = bands[level]
    nom, r = ctx.nom, ctx.rng
    offs_of = lambda d: [0.0, d] if size == 2 else [-d, 0.0, d]
    n_try = 0
    for it in range(max_cand):
        d = float(r.uniform(0.55, 1.0))
        v = ctx.speed()
        lat = float(r.uniform(-0.5, 0.5))
        sd = float(r.choice([-1.0, 1.0])) if side is None else float(side)
        lead = float(r.uniform(3.0, 5.0))
        if s_range is None:
            t_c = float(r.uniform(ctx.t_lag + 2.0, nom.t_goal - 2.0))
            s_y = min(float(nom.s_at(t_c)) + lead, nom.L - 0.5)
        else:
            s_y = float(r.uniform(*s_range))
            lead = min(lead, s_y - 1.3)
            if lead < 2.0:
                ctx.count("i7:no_robot_time")
                continue
            t_c = float(nom.t_of_s(s_y - lead))
            if t_c > nom.t_goal - 1.0:
                ctx.count("i7:too_late")
                continue
        xp = nom.point(s_y, lat)
        u = sd * nom.normal(s_y)
        nrm = np.array([-u[1], u[0]])
        offs = offs_of(d)
        px = _i7_proxy(ctx, xp, u, nrm, offs, v, t_c)
        tg_ = ss.time_grid(nom, ctx.duration)
        win = (tg_ >= t_c - float(ctx.d_in or 2.0) / v) & (tg_ <= t_c + 1.5 / v)          # the straight stretch that is walked: approach leg (d_in, default 2 m) before xp, 1.5 m after
        if min(float(np.min(ctx.clear_fn(tr.xy[win]))) for tr in px.values()) < ctx.r_ped + 0.05:
            ctx.count("i7:proxy_leaves_free_space")
            continue
        po = ss.person_occlusion(px, nom, ctx.occluders, ids=list(px))
        dur = max([x["dur"] for v_ in po.values() for x in v_], default=0.0)
        if not (lo - 1e-9 <= dur < hi):
            ctx.count("i7:proxy_out_of_band")
            continue
        n_try += 1
        ctx.count("i7:proxy_in_band")
        rr0 = anchored_walk(ctx, xp, u, t_c, v, ctx.r_ped, ("I7", mode), allow_graph=False, max_tries=30)
        if rr0 is None:
            ctx.count("i7:no_straight_source")
            continue
        S, a_pt = np.asarray(rr0["route"][0], float), np.asarray(rr0["route"][1], float)
        # split points: d_s past the route axis, on each member's own line
        d_s_want = float(r.uniform(1.5, 2.5))
        Ps, bad = [], False
        for o in offs:
            xo = xp + o * nrm
            f = ctx.free_along(xo, u, ctx.r_ped, 14.0)
            d_s = min(d_s_want, f - 0.2)
            if d_s < 1.0:
                bad = True
                break
            Ps.append(xo + u * d_s)
        if bad:
            ctx.count("i7:no_room_to_split")
            continue
        sinks = _i7_sinks(ctx, Ps, u)
        if sinks is None:
            ctx.count("i7:no_distinct_sinks")
            continue
        members, ok_all = [], True
        ctx.extension_avoid = None
        for o, (rt, h, snk) in zip(offs, sinks):
            pts = [S + o * nrm, a_pt + o * nrm, xp + o * nrm] + [np.asarray(q, float) for q in rt]
            if float(np.min(ctx.clear_fn(np.vstack([pts[0], pts[1]])))) < ctx.r_ped + 0.05 or not ctx.hold_ok(pts[0], ctx.r_ped, rr0["t_on"]):
                ctx.count("i7:member_source_bad")
                ok_all = False
                break
            try:
                rm = realize(ctx, pts, v, 2, t_c)
            except BuildFailed as e:
                ctx.count("i7:realize_failed:" + str(e)[:80])
                ok_all = False
                break
            if not ctx.hold_ok(pts[0], ctx.r_ped, rm["t_on"]):
                ctx.count("i7:member_source_visible_after_realize")
                ok_all = False
                break
            rm["meta"]["tags"] = ["I7", mode]
            rm["meta"]["offset_m"] = o
            members.append(rm)
        if not ok_all:
            continue
        sk = r.permutation(len(SKINS))
        ags = [_mk_agent(ctx, rm, skin=SKINS[int(sk[i % len(SKINS)])], group="g1") for i, rm in enumerate(members)]
        trajs = {a.id: a.traj() for a in ags}
        po = ss.person_occlusion(trajs, nom, ctx.occluders, ids=list(trajs))
        by_m = {a.id: max([x["dur"] for x in po[a.id]], default=0.0) for a in ags}
        dur = max(by_m.values())
        if not (lo - 1e-9 <= dur < hi):
            ctx.count("i7:realised_out_of_band_%d" % int(dur))
            ctx.next_id -= len(ags)
            continue
        pairs = [{"type": "group", "ids": [ags[i].id, ags[j].id]} for i in range(len(ags)) for j in range(i + 1, len(ags))]
        cl = ss.closest_to_robot(ags[len(ags) // 2].traj(), nom)
        runs_ = [dict(id=i, **{k: round(x[k], 2) for k in ("t0", "t1", "dur")}, by=x["by"]) for i, v_ in po.items() for x in v_]
        ev = [{"t": cl["t"], "kind": "robot_closest", "ids": [a.id for a in ags], "params": {"dist_m": round(cl["dist"], 3), "centre_agent": ags[len(ags) // 2].id}}]
        return Built(ags, pairs, ev, {"group_size": size, "spacing_m": round(d, 3), "mode": mode, "occlusion_level": level, "occlusion_band_s": [lo, hi],
                                      "person_occlusion_designed_s": round(dur, 2), "person_occlusion_runs": runs_, "split_xy": [[round(float(q), 3) for q in P_] for P_ in Ps],
                                      "sink_xy": [[round(float(q), 3) for q in sn[2]] for sn in sinks],
                                      "exit_headings_deg": [round(math.degrees(math.atan2(sn[1][1], sn[1][0])), 1) for sn in sinks], "design_core_ids": [a.id for a in ags]})
    raise BuildFailed("I7 %s: no group crossing with person occlusion in [%.1f, %.1f) after %d candidates (%d proxies in band)" % (level, lo, hi, max_cand, n_try))


# ------------------------------------------------------------------------------------------------ background / flow
def _in_view_series(ctx, agent: Agent):
    t, vis = ss.nominal_visibility({agent.id: agent.traj()}, ctx.nom, ctx.occluders, ids=[agent.id])
    return t, ss.visible_mask(vis[agent.id]).astype(int)


def current_n(ctx, agents: Sequence[Agent]) -> np.ndarray:
    ps = [a for a in agents if a.is_person]
    t = ss.time_grid(ctx.nom)
    if not ps:
        return np.zeros(len(t), int)
    _, vis = ss.nominal_visibility({a.id: a.traj() for a in ps}, ctx.nom, ctx.occluders, ids=[a.id for a in ps])
    return ss.view_count(vis, [a.id for a in ps])


def n_persons(agents) -> int:
    return sum(1 for a in agents if a.is_person)


def add_background(ctx: StudyCtx, agents: List[Agent], band: Tuple[int, int], axis_only: bool = False, max_cand: int = 200, hidden: bool = True,
                   group_prefix: str = "bg", t_in_min: float = 0.0, lanes: bool = False, window_s: Optional[float] = None, n_peds: Optional[int] = None) -> dict:
    """Add one-person interactions until the 1-s sustained in-view level reaches band[0]; a candidate that makes the level exceed band[1] or violates a
    pairwise gap is rejected. Candidates are placed where they enter the wedge during the encounter window (D11). Returns {level, added, tried}.
    ``n_peds`` (scenes round, M-C): stop when the scene has that many persons in total; the band is then no stop rule and no rejection rule (``level`` is
    reported). ``ctx.clock == "scene"``: the candidate joins the scene's sync group, so ``_pair_ok`` checks its gaps at the nominal timing only."""
    nom, r = ctx.nom, ctx.rng
    n = current_n(ctx, agents)
    level = ss.sustained_peak(n)
    added = tried = 0
    t_lo, t_hi = max(ctx.t_lag + 0.5, t_in_min), nom.t_goal - 1.0
    if window_s:         # all candidates enter the view within one window: persons that are in view at the same time are what the in-view level counts
        tc = float(r.uniform(t_lo + 0.5 * window_s, t_hi - 0.5 * window_s))
        t_lo, t_hi = tc - 0.5 * window_s, tc + 0.5 * window_s
    while (n_persons(agents) < n_peds if n_peds is not None else level < band[0]) and tried < max_cand:
        tried += 1
        t_in = float(r.uniform(t_lo, t_hi))
        s_in = float(nom.s_at(t_in))
        e_l, n_l = nom.tangent(s_in), nom.normal(s_in)
        cam = nom.cam(np.array([t_in]))[0]
        lat_y = float(r.uniform(-2.5, 2.5)) if not lanes else float(r.integers(-2, 3)) * 1.0 + float(r.uniform(-0.15, 0.15))
        Y = cam + e_l * float(r.uniform(1.0, 6.0)) + n_l * lat_y
        if axis_only:
            u = e_l if r.random() < 0.5 else -e_l
        else:
            u = _rot(e_l, float(r.uniform(0.0, 360.0)))
        if float(ctx.clear_fn(Y[None, :])[0]) < ctx.r_ped + 0.3:
            continue
        v = ctx.speed()
        ctx.extension_avoid = np.vstack([a.xy[::10] for a in agents]) if agents else None
        rr = anchored_walk(ctx, Y, u, t_in, v, ctx.r_ped, ("background",), max_tries=25)
        if rr is None:
            continue
        cand = _mk_agent(ctx, rr, group=ctx.scene_group if ctx.clock == "scene" else "%s%d" % (group_prefix, ctx.next_id))
        if not _pair_ok(ctx, agents, cand):
            continue
        if n_peds is not None:
            agents.append(cand)
            added += 1
            continue
        _, nc = _in_view_series(ctx, cand)
        n2 = n + nc
        lv = ss.sustained_peak(n2)
        if lv > band[1]:
            continue
        agents.append(cand)
        n, level, added = n2, lv, added + 1
    if n_peds is not None:
        level = ss.sustained_peak(current_n(ctx, agents))
    return {"level": level, "added": added, "tried": tried, "n_persons": n_persons(agents)}


def build_i6(ctx: StudyCtx, dens: str, accept_below: bool = False, max_cand: Optional[int] = None) -> Built:
    """I6 bidirectional flow: persons along the route axis, both directions alternating, added until the in-view band is reached. The count is whatever
    reaches the band (plan decision 4)."""
    band = BANDS_DENSITY[dens]
    agents: List[Agent] = []
    st = add_background(ctx, agents, band, axis_only=True, max_cand=max_cand or ctx.i6_max_cand, group_prefix="f", t_in_min=ctx.bg_t_in_min, lanes=ctx.bg_lanes, window_s=ctx.bg_window_s,
                        n_peds=ctx.n_peds)
    if ctx.n_peds is not None:          # N is the input; the in-view level is a reported label
        if st["n_persons"] < ctx.n_peds:
            raise BuildFailed("I6: %d of %d persons placed after %d candidates" % (st["n_persons"], ctx.n_peds, st["tried"]))
    elif st["level"] < band[0] and not (accept_below and st["level"] >= 1):      # accept_below: the label is kept, the achieved level is reported (I6 high)
        raise BuildFailed("I6: in-view level %d < %d after %d candidates" % (st["level"], band[0], st["tried"]))
    return Built(agents, [], [], {"flow_total": len(agents), "level_reached": st["level"], "candidates_tried": st["tried"], "design_core_ids": []})


# ------------------------------------------------------------------------------------------------ I4 occlusion -> re-emergence
def _straight(ctx, Q, u, v, T):
    t = ss.time_grid(ctx.nom, ctx.duration)
    return Trajectory(t, Q[None, :] + (t - T)[:, None] * v * u[None, :])


# ------------------------------------------------------------------------------------------------ I4 long: walk - dwell - walk behind a static occluder (scenes round, WP-C)
# Mechanism (plan.md "WP-C", wpC/probe_report.md family (a)): a pedestrian walks visibly to a spot in the shadow of a tall occluder (as seen from the nominal
# robot), stops there for the shadow interval (designed dwell: picking / waiting), and walks out visibly. A straight walk cannot stay in a moving shadow for
# 2.8 s (the moving camera sees round the occluder), a stop can. Search = exhaustive over dwell point, entry / exit heading, speed and dwell start / end on
# a field of V / B / OUT states of a standing point on the nominal path; every candidate is realised with the ordinary anchored walk and re-evaluated exactly.
I4L_PRE_MIN, I4L_POST_MIN = 1.0, 0.5       # visible run before / after the block [s] (user, Feishu sec. 10: pre >= 1.0 s)
I4L_SPEEDS = (1.0, 1.2, 1.4)               # cruise speeds of the walk [m/s] (SPEED_PERSON range)
I4L_NHEAD = 16                             # entry / exit headings
I4L_WIN = 60                               # entry / exit window [samples of 0.1 s] searched around the dwell
I4L_A_T = 1.5                              # peak acceleration of the person's stop / start ramps [m/s^2] (probe: 1.5; motion.A_TAN = 1.0 is the library default; limits.a_max = 2.0)
I4L_V_VIS_MIN = 0.7                        # minimum walking speed in the visible runs before / after the block [m/s] (None: on the cruise plateau only; own choice, above the usual 0.3-0.5 m/s dynamic gates)
I4L_MIN_STAND = 1.2                        # a dwell point must be blocked as a standing point for at least this long [s]
_I4L_CACHE = {}
_OUT, _VIS, _BLK = 0, 1, 2


def _smooth_dist(tau, v, a_t=None):
    """Distance covered in time ``tau`` from rest by a smoothstep ramp to ``v`` (``motion.speed_program``); by time symmetry also the distance to the stop
    point ``tau`` before a smoothstep stop. Then constant speed ``v``."""
    a_t = mo.A_TAN if a_t is None else a_t
    T = 1.5 * v / a_t
    u = np.clip(np.asarray(tau, float) / T, 0.0, 1.0)
    return np.where(np.asarray(tau, float) <= T, T * v * (u ** 3 - u ** 4 / 2.0), 0.5 * T * v + v * (np.asarray(tau, float) - T))


def _i4l_field(ctx, grid=0.1, dt=0.1, reach=7.6):
    """State of a standing point (centre ray, as ``labeler.ped_visibility``) at every free grid cell within ``reach`` of the nominal route and every time
    step: OUT (not in the FOV) / VIS / BLK, seen from the nominal robot ``ctx.nom`` behind ``ctx.occluders``. Free = static pedestrian clearance (r + 0.2 m).
    Cached per (map, nominal robot, static geometry, occluders) in the process."""
    import hashlib
    from scipy.spatial import cKDTree
    from .labeler import fov_mask
    nom = ctx.nom
    h = hashlib.md5()
    for q in list(ctx.structure.all_polys()) + list(ctx.clutter_polys):
        h.update(np.round(np.asarray(q, float), 3).tobytes())
    for oid, q in ctx.occluders:
        h.update(str(oid).encode() + np.round(np.asarray(q, float), 3).tobytes())
    key = (ctx.map_name, tuple(np.round(nom.pts.ravel(), 3)), round(nom.vref, 4), round(nom.t_lag, 4), grid, dt, ctx.r_ped, h.hexdigest())
    if key in _I4L_CACHE:
        return _I4L_CACHE[key]
    if ctx.occ is not None:
        x0, x1, y0, y1 = free_bounds(ctx.occ)
    else:
        allp = np.vstack(ctx.structure.all_polys() + ctx.clutter_polys)
        x0, y0 = allp.min(0)
        x1, y1 = allp.max(0)
    xs = np.arange(x0 + grid / 2, x1, grid)
    ys = np.arange(y0 + grid / 2, y1, grid)
    X, Y = np.meshgrid(xs, ys)
    pts = np.stack([X.ravel(), Y.ravel()], 1)
    d_route, _ = cKDTree(nom.route_points(0.25)).query(pts)
    roi = np.nonzero(d_route <= reach)[0]
    free = np.zeros(len(pts), bool)
    free[roi] = ctx.clear_fn(pts[roi]) >= ctx.r_ped + 0.2
    fi = np.nonzero(free)[0]
    P = pts[fi]
    t = np.arange(0.0, nom.t_goal + 1e-9, dt)
    cam = nom.cam(t)
    yaw = nom.yaw_at_s(nom.s_at(t))
    st = np.zeros((len(t),) + X.shape, np.uint8)
    flat = st.reshape(len(t), -1)
    for k in range(len(t)):
        inf = fov_mask(cam[k], yaw[k], P, ss.STUDY_FOV)
        ii = np.nonzero(inf)[0]
        blk = np.zeros(len(ii), bool)
        if len(ii):
            A = np.repeat(cam[k][None, :], len(ii), 0)
            for _, poly in ctx.occluders:
                blk |= geo.segments_hit_polygon(A, P[ii], poly)
        flat[k, fi[ii]] = np.where(blk, _BLK, _VIS)
    fld = {"st": st, "free": free.reshape(X.shape), "xs": xs, "ys": ys, "t": t, "grid": grid, "dt": dt}
    _I4L_CACHE.clear()          # one map at a time (a worker builds the cells of a map in a row); the field of a clutter layout is not reused
    _I4L_CACHE[key] = fld
    return fld


def _i4l_runs(mask):
    out, i, n = [], 0, len(mask)
    while i < n:
        if mask[i]:
            j = i
            while j < n and mask[j]:
                j += 1
            out.append((i, j))
            i = j
        else:
            i += 1
    return out


def _i4l_search(ctx, fld, lo_s, pre_min=I4L_PRE_MIN, post_min=I4L_POST_MIN, pstep=2, min_stand=I4L_MIN_STAND, M=I4L_WIN, t_on_min=0.0, a_t=None, v_vis_min=None, margin_s=0.2, n_var=4):
    """All dwell points P (every ``pstep`` cells) with a walk - dwell - walk pattern whose blocked time is >= ``lo_s`` on the field: per P the best of
    (stop sample ks, go sample ke, entry heading, exit heading, speed). Entry / exit are straight lines in free space, the entry V window (``pre_min``) and the
    exit V window (``post_min``) lie on the cruise plateau, the dwell covers the in-place turn between the two headings. Returns a list of dicts sorted by
    blocked time (descending). ``t_on_min``: earliest sample time the walk may be at the start of its entry window (onset constraint). ``a_t``: peak acceleration of
    the smoothstep stop / start ramps (default ``motion.A_TAN``). ``v_vis_min``: None = the V windows lie on the cruise plateau; else they may reach into the ramp
    as long as the walking speed there is >= ``v_vis_min``."""
    a_t = mo.A_TAN if a_t is None else a_t
    min_exit = float(getattr(ctx, "min_exit", 2.5))
    st, free, xs, ys, dt, grid = fld["st"], fld["free"], fld["xs"], fld["ys"], fld["dt"], fld["grid"]
    T, H, W_ = st.shape
    B = (st == _BLK)
    best = np.zeros((H, W_), int)
    cur = np.zeros((H, W_), int)
    for k in range(T):
        cur = np.where(B[k] & free, cur + 1, 0)
        best = np.maximum(best, cur)
    sel = free & (best >= int(round(min_stand / dt)))
    sel[1::pstep, :] = False
    sel[:, 1::pstep] = False
    Pi = np.argwhere(sel)
    nP = len(Pi)
    if nP == 0:
        return []
    PY, PX = Pi[:, 0], Pi[:, 1]
    NH, NV = I4L_NHEAD, len(I4L_SPEEDS)
    heads = np.arange(NH) * 2.0 * math.pi / NH
    npre, npost = int(round(pre_min / dt)), int(round(post_min / dt))
    ms = np.arange(M + 1)
    tau = ms * dt
    SP = st[:, PY, PX]                                    # standing state [T, nP]
    best_en = np.full((nP, T, NH, NV), -1, np.int8)
    best_ex = np.full((nP, T, NH, NV), -1, np.int8)
    kset = np.nonzero((SP == _BLK).any(1))[0]
    for side, best_arr, nwin in ((-1, best_en, npre), (+1, best_ex, npost)):
        for hi, th in enumerate(heads):
            u = np.array([math.cos(th), math.sin(th)])
            for vi, v in enumerate(I4L_SPEEDS):
                s = _smooth_dist(tau, v, a_t)
                sg = 1.0 if side > 0 else -1.0
                px = xs[PX][None, :] + sg * u[0] * s[:, None]
                py = ys[PY][None, :] + sg * u[1] * s[:, None]
                ix = np.clip(np.rint((px - xs[0]) / grid).astype(int), 0, W_ - 1)
                iy = np.clip(np.rint((py - ys[0]) / grid).astype(int), 0, H - 1)
                inb = (px >= xs[0]) & (px <= xs[-1]) & (py >= ys[0]) & (py <= ys[-1])
                fr = free[iy, ix] & inb                    # [M+1, nP]
                bad_ = ~fr
                first_bad = np.where(bad_.any(0), bad_.argmax(0), M + 1)
                s_free = np.where(first_bad > M, s[M], s[np.maximum(first_bad - 1, 0)])       # length of the free straight line from P
                T_r = 1.5 * v / a_t
                if v_vis_min is not None and v_vis_min < v:       # speed in the ramp (time u T after a start from rest): v (3 u^2 - 2 u^3)
                    uu = np.linspace(0.0, 1.0, 1001)
                    u_min = float(uu[np.argmax(v * (3 * uu ** 2 - 2 * uu ** 3) >= v_vis_min)])
                    T_r = u_min * T_r
                m_ramp = max(1, int(math.ceil(T_r / dt - 1e-9)))        # the V window lies on the cruise plateau (or above v_vis_min) after the start / before the stop
                for k in kset:
                    cols = np.nonzero(SP[k] == _BLK)[0]
                    kr = k + side * ms
                    inr = (kr >= 0) & (kr <= T - 1)
                    kk = np.clip(kr, 0, T - 1)
                    S = np.where(inr[:, None], st[kk[:, None], iy[:, cols], ix[:, cols]], _OUT)
                    f_ = fr[:, cols]
                    notB = (S[1:] != _BLK) | ~f_[1:]
                    first = np.where(notB.any(0), notB.argmax(0) + 1, M + 1)
                    valid = (first + nwin - 1 <= M) & (first >= m_ramp)
                    valid &= s_free[cols] >= np.maximum(s[np.minimum(first + nwin, M)] + (0.05 if side > 0 else 0.5), min_exit if side > 0 else 0.0)    # straight leg in free space beyond the V window (entry: room for the approach line; exit: ``min_exit``)
                    if side < 0:       # entry: the first V sample of the window (time k - first - nwin + 1) must not precede the onset
                        valid &= (k - first - nwin + 1) * dt >= t_on_min
                    if not valid.any():
                        continue
                    vc = np.nonzero(valid)[0]
                    okv = np.ones(len(vc), bool)
                    for j in range(nwin):
                        mm = first[vc] + j
                        okv &= (S[mm, vc] == _VIS) & f_[mm, vc]
                    vc = vc[okv]
                    best_arr[cols[vc], k, hi, vi] = first[vc] - 1
    # combine per P and standing run: entry at ks, exit at ke (same speed, in-place turn between the headings fits in the standing time)
    dh = np.abs(np.arange(NH)[:, None] - np.arange(NH)[None, :])
    dh = np.minimum(dh, NH - dh)
    turn_s = dh * (2.0 * math.pi / NH) / mo.OMEGA                   # [hi, ho]
    need = int(round((lo_s + margin_s) / dt))        # margin: the field is on a 0.1 m grid (centre ray), the realised walk is evaluated at 0.05 s on the exact path
    out = []
    for p in range(nP):
        bps = []
        for (a0, a1) in _i4l_runs(SP[:, p] == _BLK):
            K = a1 - a0
            if K < 3:
                continue
            en = best_en[p, a0:a1].astype(np.int16)           # [K, NH, NV]
            ex = best_ex[p, a0:a1].astype(np.int16)
            if (en < 0).all() or (ex < 0).all():
                continue
            ks_i = np.arange(K)[:, None]
            ke_i = np.arange(K)[None, :]
            dur = (ke_i - ks_i)                                   # standing samples ke - ks
            tot = en[:, None, :, None, :] + ex[None, :, None, :, :] + (dur + 1)[:, :, None, None, None]
            ok = (en[:, None, :, None, :] >= 0) & (ex[None, :, None, :, :] >= 0) & (dur >= 0)[:, :, None, None, None] & \
                 (dur[:, :, None, None, None] * dt >= turn_s[None, None, :, :, None] - 1e-9)
            tot = np.where(ok, tot, -1)
            flat = tot.ravel()
            top = np.argpartition(-flat, min(len(flat) - 1, 11))[:12]            # a few variants per P (different timing / headings / speed): the realisation may need another
            for j in top[np.argsort(-flat[top])]:
                if flat[j] < need:
                    break
                a, b, c, d_, e = np.unravel_index(j, tot.shape)
                cand = {"n": int(flat[j]), "ks": int(a0 + a), "ke": int(a0 + b), "hi": int(c), "ho": int(d_), "vi": int(e)}
                if any(q["hi"] == cand["hi"] and q["ho"] == cand["ho"] and q["vi"] == cand["vi"] and abs(q["ks"] - cand["ks"]) <= 2 for q in bps):
                    continue
                bps.append(cand)
        bps.sort(key=lambda q: -q["n"])
        for bp in bps[:n_var]:
            bp.update(p=p, iy=int(PY[p]), ix=int(PX[p]), P=(float(xs[PX[p]]), float(ys[PY[p]])), blocked_s=bp["n"] * dt, first_en=int(best_en[p, bp["ks"], bp["hi"], bp["vi"]]),
                      first_ex=int(best_ex[p, bp["ke"], bp["ho"], bp["vi"]]))
            out.append(bp)
    out.sort(key=lambda c: -c["blocked_s"])
    return out


def _build_i4_long(ctx: StudyCtx, level: str, bands: dict, max_cand: int = 400) -> Built:
    """I4 long with a designed walk - dwell - walk (see the block comment above). Raises BuildFailed when no candidate survives realisation and the exact
    re-evaluation (``scene_stats.i4_pattern`` on the realised 0.05 s trajectory with the nominal robot: visible >= 1.0 s, blocked in the band, visible >= 0.5 s)."""
    from .labeler import ped_visibility
    lo, hi = bands[level]
    nom, r = ctx.nom, ctx.rng
    if not ctx.occluders:
        raise BuildFailed("I4: the scene has no occluding object")
    fld = _i4l_field(ctx)
    dt = fld["dt"]
    t_on_min = ctx.t_lag + 0.5 / ctx.vref                # earliest start of the visible walk: the minimal trigger (s* = 0.5 m, arena_scene_node needs s* > 0), i.e. visible before / at the start of the robot is allowed
    ck = ("cands", lo, t_on_min, I4L_A_T, I4L_V_VIS_MIN)           # the candidate list is deterministic given the field: make_scene's retries reuse it
    if ck not in fld:
        fld[ck] = _i4l_search(ctx, fld, lo, pre_min=I4L_PRE_MIN + 0.1, t_on_min=t_on_min, a_t=I4L_A_T, v_vis_min=I4L_V_VIS_MIN)       # +0.1 s: grid quantisation of the field
    cands = fld[ck]
    ctx.count("i4l:field_candidates_%d" % min(len(cands), 999))
    if not cands:
        raise BuildFailed("I4 long: no dwell point with a walk-dwell-walk pattern >= %.1f s on this map / nominal robot / clutter layout" % lo)
    order = r.permutation(len(cands))
    dead = fld.setdefault("dead", set())
    heads = np.arange(I4L_NHEAD) * 2.0 * math.pi / I4L_NHEAD
    tgrid = ss.time_grid(nom)
    tried = 0
    for ci in order:
        if tried >= max_cand:
            break
        c = cands[int(ci)]
        if (ck, int(ci)) in dead:                      # no hidden source / free line for this candidate (deterministic): not tried again by make_scene's retries
            continue
        P = np.array(c["P"], float)
        v = float(I4L_SPEEDS[c["vi"]])
        u_in = np.array([math.cos(heads[c["hi"]]), math.sin(heads[c["hi"]])])
        u_out = np.array([math.cos(heads[c["ho"]]), math.sin(heads[c["ho"]])])
        npre, npost = int(round((I4L_PRE_MIN + 0.1) / dt)), int(round(I4L_POST_MIN / dt))
        d_in = float(_smooth_dist((c["first_en"] + 1 + npre) * dt, v, I4L_A_T)) + 0.5
        need_out = float(_smooth_dist((c["first_ex"] + 1 + npost) * dt, v, I4L_A_T)) + 0.05
        if ctx.free_along(P, u_out, ctx.r_ped, 14.0) < need_out:
            ctx.count("i4l:exit_too_short")
            continue
        ks, ke = c["ks"], c["ke"]
        turn = float(abs((c["ho"] - c["hi"] + I4L_NHEAD // 2) % I4L_NHEAD - I4L_NHEAD // 2)) * (2.0 * math.pi / I4L_NHEAD) / mo.OMEGA
        dwell = max(DT, round(((ke - ks) * dt - turn) / DT) * DT)
        tried += 1
        saved, sp_orig = ctx.route_extension, mo.speed_program
        ctx.route_extension = "sink"
        mo.speed_program = lambda path, v_cruise, a_t=I4L_A_T: sp_orig(path, v_cruise, a_t)       # stop / start ramps of this walk: peak acceleration I4L_A_T
        try:
            rr = anchored_walk(ctx, P, u_in, ks * dt, v, ctx.r_ped, ("I4", "walk_dwell_walk"), dwell=dwell, d_in=d_in, max_tries=30, exit_dir=u_out)
        finally:
            ctx.route_extension, mo.speed_program = saved, sp_orig
        if rr is None:
            ctx.count("i4l:no_walk")
            dead.add((ck, int(ci)))
            continue
        ag = _mk_agent(ctx, rr, group="g1")
        gt = {ag.id: (ag.traj().t, ag.traj().xy)}
        cam = nom.cam(tgrid)
        yaw = nom.yaw_at_s(nom.s_at(tgrid))
        vis = ped_visibility(gt, tgrid, cam, yaw, ctx.occluders, ss.STUDY_FOV, 0.25, occluding_ids=set())[ag.id]
        pat = ss.i4_pattern((vis[0], vis[1]), tgrid)                       # the pattern the study check recomputes (pre >= 0.5 s)
        if pat is None or not (lo - 1e-9 <= pat["dur"] < hi):
            ctx.count("i4l:realised_out_of_band_%s" % (None if pat is None else int(pat["dur"] * 2) / 2.0))
            ctx.next_id -= 1
            continue
        if pat["pre_s"] < I4L_PRE_MIN - 1e-9:
            ctx.count("i4l:realised_pre_short")
            ctx.next_id -= 1
            continue
        by = sorted(set().union(*[vis[2][k] for k in range(len(tgrid)) if pat["t0"] - 1e-9 <= tgrid[k] < pat["t1"] - 1e-9 and vis[1][k]]))
        by = [b for b in by if not str(b).startswith("ped:")]
        occ_id = by[0] if by else "?"
        dws = [d_ for d_ in rr["meta"].get("dwells", []) if d_[0] <= pat["t0"] + pat["dur"] and d_[1] >= pat["t0"]]
        ctx.count("i4l:ok")
        ev = [{"t": pat["t0"], "kind": "occlusion_start", "ids": [ag.id], "params": {"occluder": occ_id}},
              {"t": pat["t1"], "kind": "occlusion_end", "ids": [ag.id], "params": {"occluder": occ_id}}]
        return Built([ag], [], ev, {"occlusion_level": level, "occlusion_band_s": [lo, hi], "occlusion_designed_s": round(pat["dur"], 2), "occluder": occ_id,
                                     "mode": "walk_dwell_walk", "hidden_dwell_s": round(float(dwell), 2), "design_core_ids": [ag.id],
                                     "i4_pre_s": round(pat["pre_s"], 2), "i4_post_s": round(pat["post_s"], 2), "i4_field_blocked_s": round(c["blocked_s"], 2),
                                     "i4_dwell_xy": [round(float(P[0]), 3), round(float(P[1]), 3)], "i4_dwell_interval_s": [round(ks * dt, 2), round(ke * dt, 2)],
                                     "i4_walk_speed": v, "i4_a_t": I4L_A_T, "i4_headings_deg": [round(math.degrees(heads[c["hi"]]), 1), round(math.degrees(heads[c["ho"]]), 1)],
                                     "i4_candidates_tried": tried, "i4_field_candidates": len(cands), "i4_nominal": [round(ctx.vref, 3), round(ctx.t_lag, 3)],
                                     "i4_dwell_in_meta": [list(map(float, d_[:2])) for d_ in dws]})
    raise BuildFailed("I4 long: no candidate realised in band [%.1f, %.1f) (%d field candidates, %d tried)" % (lo, hi, len(cands), tried))


def build_i4(ctx: StudyCtx, level: str, bands: Optional[dict] = None, max_cand: int = 400) -> Built:
    """I4: one pedestrian is visible, disappears behind a static occluder (structure polygon or tall clutter) and re-emerges. The blocked interval of the
    nominal view lies in the level's band (``scene_stats.occlusion_bands``). Search: occluder, robot time, passing point behind the occluder, heading,
    speed; a straight-line proxy filters, the realised walk is re-evaluated. ``long`` falls back to a designed hidden dwell when walking cannot reach the band
    and ``ctx.allow_hidden_dwell``."""
    bands = bands or ss.occlusion_bands()
    if level == "long" and ctx.allow_hidden_dwell:       # scenes round WP-C: designed walk - dwell - walk in the shadow of a tall occluder (off by default: the old path below)
        return _build_i4_long(ctx, level, bands, max_cand)
    lo, hi = bands[level]
    nom, r = ctx.nom, ctx.rng
    occs = list(ctx.occluders)
    if not occs:
        raise BuildFailed("I4: the scene has no occluding object")
    pairs = []                    # (occluder, robot time) pairs in which the occluder is 1.2-5.5 m ahead within 40 deg of the heading
    for oid, P in occs:
        c = P.mean(0)
        for t_c in np.arange(ctx.t_lag + 0.5, nom.t_goal - 2.5, 0.25):
            C = nom.cam(np.array([t_c]))[0]
            dv = c - C
            d_o = float(np.linalg.norm(dv))
            sg = float(nom.s_at(t_c))
            if 1.2 <= d_o <= 5.5 and abs(math.degrees(math.atan2(dv @ nom.normal(sg), dv @ nom.tangent(sg)))) <= 40.0:
                pairs.append((oid, P, float(t_c)))
    if not pairs:
        raise BuildFailed("I4: no occluder 1.2-5.5 m ahead of the nominal camera at any time")
    for it in range(max_cand):
        oid, P, t_c = pairs[int(r.integers(len(pairs)))]
        c = P.mean(0)
        C = nom.cam(np.array([t_c]))[0]
        d_o = float(np.linalg.norm(c - C))
        dirv = (c - C) / max(d_o, 1e-9)
        dd = np.arange(d_o + 0.3, d_o + 4.0, 0.1)
        okd = dd[ctx.clear_fn(C[None, :] + dd[:, None] * dirv[None, :]) >= ctx.r_ped + 0.25]
        if len(okd) == 0:
            ctx.count("i4:no_free_point_behind")
            continue
        Q = C + dirv * float(r.choice(okd))
        w, V = np.linalg.eigh(np.cov((P - P.mean(0)).T))
        ax = V[:, 1] / np.linalg.norm(V[:, 1])                  # principal axis of the occluder
        u = _rot(ax * float(r.choice([-1.0, 1.0])) if r.random() < 0.6 else np.array([-ax[1], ax[0]]) * float(r.choice([-1.0, 1.0])), float(r.uniform(-2.0, 2.0)))
        v = ctx.speed()
        px = _straight(ctx, Q, u, v, t_c)
        win = (px.t >= t_c - 2.5) & (px.t <= t_c + 2.5)
        if float(np.min(ctx.clear_fn(px.xy[win]))) < ctx.r_ped + 0.2:
            ctx.count("i4:proxy_leaves_free_space")
            continue
        _, vis = ss.nominal_visibility({1: px}, nom, ctx.occluders, ids=[1])
        pat = ss.i4_pattern(vis[1], ss.time_grid(nom))
        dwell = 0.0
        if pat is None:
            ctx.count("i4:proxy_no_pattern")
            continue
        ctx.count("i4:proxy_dur_%ds" % int(pat["dur"]))
        if not (lo - 1e-9 <= pat["dur"] < hi):
            ctx.count("i4:proxy_out_of_band")
            if level == "long" and ctx.allow_hidden_dwell and pat["dur"] < lo:
                dwell = float(lo + 0.5 * (min(hi, lo + 3.0) - lo) - pat["dur"])
                dwell = round(dwell / DT) * DT
            else:
                continue
        # hide behind the occluder while dwelling: the dwell is at Q (behind the occluder by construction); the smoothstep stop / start lengthen the
        # hidden time, so the dwell is corrected from the realised interval (up to 3 passes)
        target = lo + 0.5 * (min(hi, lo + 3.0) - lo)
        ag = pat2 = None
        for _pass in range(3 if dwell else 1):
            rr = anchored_walk(ctx, Q, u, t_c, v, ctx.r_ped, ("I4", "hidden_dwell" if dwell else "walk"), dwell=dwell, max_tries=30)
            if rr is None:
                ctx.count("i4:no_walk")
                ag = None
                break
            ag = _mk_agent(ctx, rr, group="g1")
            t, vis2 = ss.nominal_visibility({ag.id: ag.traj()}, nom, ctx.occluders, ids=[ag.id])
            pat2 = ss.i4_pattern(vis2[ag.id], t)
            if not dwell or pat2 is None or lo <= pat2["dur"] < hi:
                break
            ctx.count("i4:dwell_pass_dur_%d" % int(pat2["dur"]))
            dwell = max(DT, round((dwell + target - pat2["dur"]) / DT) * DT)
            ctx.next_id -= 1
        if ag is None:
            continue
        if pat2 is None or not (lo - 1e-9 <= pat2["dur"] < hi):
            ctx.count("i4:realised_out_of_band_%s" % (None if pat2 is None else int(pat2["dur"])))
            continue
        ev = [{"t": pat2["t0"], "kind": "occlusion_start", "ids": [ag.id], "params": {"occluder": oid}},
              {"t": pat2["t1"], "kind": "occlusion_end", "ids": [ag.id], "params": {"occluder": oid}}]
        return Built([ag], [], ev, {"occlusion_level": level, "occlusion_band_s": [lo, hi], "occlusion_designed_s": round(pat2["dur"], 2), "occluder": oid,
                                     "mode": "hidden_dwell" if dwell else "walk", "hidden_dwell_s": dwell, "design_core_ids": [ag.id]})
    raise BuildFailed("I4 %s: no occluded pass in band [%.1f, %.1f) after %d candidates" % (level, lo, hi, max_cand))


# ------------------------------------------------------------------------------------------------ I5 stop / turn-back
def build_i5(ctx: StudyCtx, mode: str, approach: Optional[str] = None, anchor_s: Optional[float] = None, side: Optional[float] = None, exit_along: bool = False) -> Built:
    """I5: head-on or crossing pedestrian that, when the nominal robot is D U(3, 5) m away (D9), stops (dwell U(1.5, 3) s, then continues) or turns back
    (stops, turns in place, walks back). ``mode`` is 'stop' or 'turn_back'."""
    nom, r = ctx.nom, ctx.rng
    approach = approach or str(r.choice(["headon", "cross"]))
    D = float(r.uniform(3.0, 5.0))
    t_ev = float(r.uniform(ctx.t_lag + 1.5, nom.t_goal - 5.0))
    R = nom.pos(np.array([t_ev]))[0]
    s_ev = float(nom.s_at(t_ev))
    e_l, n_l = nom.tangent(s_ev), nom.normal(s_ev)
    if approach == "headon":
        E = nom.point(min(s_ev + D, nom.L - 0.5), float(r.uniform(-0.6, 0.6)))
        u = -nom.tangent(min(s_ev + D, nom.L - 0.5))
    else:
        side = float(r.choice([-1.0, 1.0])) if side is None else float(side)
        if anchor_s is None:
            E = R + D * _rot(e_l, side * float(r.uniform(30.0, 60.0)))
            u = -side * n_l
        else:   # event point on the route at a pocket / aisle / door mouth (generator-chosen); the nominal robot is D m before it at t_ev
            D = min(D, float(anchor_s) - 1.8)
            if D < 2.0:
                raise BuildFailed("I5: anchored event point s=%.1f leaves no robot time" % anchor_s)
            s_ev = float(anchor_s) - D
            t_ev = float(nom.t_of_s(s_ev))
            if t_ev > nom.t_goal - 3.0:
                raise BuildFailed("I5: anchored event point s=%.1f too late" % anchor_s)
            E = nom.point(float(anchor_s), float(r.uniform(-0.4, 0.4)))
            u = -side * nom.normal(float(anchor_s))
    d = float(r.uniform(1.5, 3.0))
    d = round(d / DT) * DT
    exd = None
    if exit_along and approach == "cross":
        exd = nom.tangent(float(nom.s_at(t_ev)) + D) * float(r.choice([-1.0, 1.0]))
    rr = anchored_walk(ctx, E, u, t_ev, ctx.speed(), ctx.r_ped, ("I5", mode, approach), dwell=d, reverse=(mode == "turn_back"), exit_dir=exd)
    if rr is None:
        raise BuildFailed("I5: no hidden source")
    ag = _mk_agent(ctx, rr, group="g1")
    dw = [x for x in ag.meta["dwells"] if abs(x[0] - t_ev) < 0.3]
    if not dw:
        raise BuildFailed("I5: designed dwell not found in the realised meta")
    t0, t1 = dw[0][0], dw[0][1]
    if mode == "stop":
        ev = [{"t": t0, "kind": "stop_start", "ids": [ag.id], "params": {"dist_to_nominal_robot_m": round(D, 2)}}, {"t": t1, "kind": "stop_end", "ids": [ag.id], "params": {}}]
    else:
        ev = [{"t": t0, "kind": "turn_back", "ids": [ag.id], "params": {"dist_to_nominal_robot_m": round(D, 2), "t_end": t1}}]
    return Built([ag], [], ev, {"i5_mode": mode, "approach": approach, "event_dist_m": round(D, 2), "t_event_s": round(t_ev, 2), "dwell_s": d, "design_core_ids": [ag.id]})


# ------------------------------------------------------------------------------------------------ I9 corner emergence
def build_i9(ctx: StudyCtx, level: str, bands: Optional[dict] = None, max_cand: int = 500) -> Built:
    """I9: one pedestrian walks up a hidden arm (the T-junction stem) and crosses the route ahead of the robot. Level = blocked-in-FOV time directly before
    its first visibility (``scene_stats.emergence``, plan decision 5 / coordinator: blocked time is the stratum); emergence distance and nominal
    TTC are logged. Search: crossing point on the route, passing time (robot lead U(-1, 6) m), side, speed; hold position = the hidden source."""
    bands = bands or ss.occlusion_bands()
    lo, hi = bands[level]
    nom, r = ctx.nom, ctx.rng
    # openings: route points from which a perpendicular line is free for >= 6 m (the stem of a T junction, an aisle mouth, a door)
    opens = []
    for s_y in np.arange(0.35 * nom.L, 0.92 * nom.L, 0.25):
        for sgn in (-1.0, 1.0):
            if ctx.free_along(nom.point(s_y), sgn * nom.normal(s_y), ctx.r_ped, 12.0) >= 6.0:
                opens.append((float(s_y), sgn))
    if not opens:
        raise BuildFailed("I9: no opening (a free perpendicular line of >= 6 m) on the route")
    for it in range(max_cand):
        s_y, sgn = opens[int(r.integers(len(opens)))]
        Y = nom.point(s_y)
        u = -sgn * nom.normal(s_y)                  # from the opening towards the route
        exit_dir = float(r.choice([-1.0, 1.0])) * nom.tangent(s_y)    # then along the route direction (a bar is 3 m wide: no straight exit)
        lead = float(r.uniform(-1.0, 6.0))
        T = float(nom.t_of_s(s_y - lead))
        if T < ctx.t_lag + 1.0:
            continue
        rr = anchored_walk(ctx, Y, u, T, ctx.speed(), ctx.r_ped, ("I9",), d_in=2.5, max_tries=25, exit_dir=exit_dir)
        if rr is None:
            continue
        ag = _mk_agent(ctx, rr, group="g1")
        t, vis = ss.nominal_visibility({ag.id: ag.traj()}, nom, ctx.occluders, ids=[ag.id])
        em = ss.emergence(vis[ag.id], t, nom, ag.xy)
        if em is None or not (lo - 1e-9 <= em["blocked_s"] < hi):
            continue
        cl = ss.closest_to_robot(ag.traj(), nom)
        ev = [{"t": em["t_emerge"], "kind": "emergence", "ids": [ag.id], "params": {"distance_m": round(em["distance_m"], 2), "blocked_s": round(em["blocked_s"], 2),
                                                                                  "ttc_nominal_s": round(cl["t"] - em["t_emerge"], 2)}}]
        return Built([ag], [], ev, {"occlusion_level": level, "occlusion_band_s": [lo, hi], "blocked_designed_s": round(em["blocked_s"], 2),
                                     "emergence_distance_m": round(em["distance_m"], 2), "ttc_nominal_s": round(cl["t"] - em["t_emerge"], 2),
                                     "design_core_ids": [ag.id]})
    raise BuildFailed("I9 %s: no emergence with blocked time in [%.1f, %.1f) after %d candidates" % (level, lo, hi, max_cand))


# ------------------------------------------------------------------------------------------------ I10 non-human agents
def _i10_agent(ctx, kind, mode, T, xp, u, v, exit_dir=None):
    size = I10_SIZES[kind](ctx.rng)
    rad = default_radius(kind, size)
    rr = anchored_walk(ctx, xp, u, T, v, rad, ("I10", kind, mode), exit_dir=exit_dir)
    if rr is None:
        return None
    return _mk_agent(ctx, rr, kind=kind, skin="", radius=rad, size=size, color=list(I10_COLOR[kind]), group="g_%s" % kind)


def build_i10(ctx: StudyCtx, kind: str, mode: str, density: str = "low", s_y: Optional[float] = None, side: Optional[float] = None, exit_along: bool = False) -> Built:
    """I10: one scripted non-human agent (robot | cart | box), speed U(0.3, 1.0), crossing ('cross') or head-on ('headon'), plus low person density.
    Crossing: ahead of the robot at lead U(1.5, 3.5) m; head-on: lateral U(0, 0.6) m at the meeting point."""
    nom, r = ctx.nom, ctx.rng
    v = float(r.uniform(*SPEED_I10))
    ex_dir = None
    if mode == "headon":
        xp, u, T, s_m, lam = _headon_anchor(ctx)
    else:
        s_y = float(r.uniform(0.35, 0.7)) * nom.L if s_y is None else float(s_y)      # s_y given: a pocket / aisle mouth of the map (generator)
        lead = float(r.uniform(1.5, 3.5))
        xp = nom.point(s_y, float(r.uniform(-0.5, 0.5)))
        u = (float(r.choice([-1.0, 1.0])) if side is None else float(side)) * nom.normal(s_y)
        T = float(nom.t_of_s(s_y - lead))
        if T < ctx.t_lag + 1.0:
            raise BuildFailed("I10: crossing point s=%.1f leaves no robot time" % s_y)
        if exit_along:
            ex_dir = nom.tangent(s_y) * float(r.choice([-1.0, 1.0]))
    ag = _i10_agent(ctx, kind, mode, T, xp, u, v, exit_dir=ex_dir)
    if ag is None:
        raise BuildFailed("I10 %s %s: no hidden source" % (kind, mode))
    cl = ss.closest_to_robot(ag.traj(), nom)
    ev = [{"t": cl["t"], "kind": "agent_cross" if mode == "cross" else "agent_headon_closest", "ids": [ag.id], "params": {"dist_m": round(cl["dist"], 3), "kind": kind, "speed": round(v, 3)}}]
    return Built([ag], [], ev, {"agent_kind": kind, "i10_mode": mode, "agent_speed": round(v, 3), "agent_size": ag.size, "design_core_ids": [ag.id]})


def build_i10_mixed(ctx: StudyCtx, kinds: Tuple[str, str]) -> Built:
    """M3 mixed cell: two agents of different kinds, one crossing, one head-on."""
    b1 = build_i10(ctx, kinds[0], "cross")
    b2 = build_i10(ctx, kinds[1], "headon")
    a1, a2 = b1.agents[0], b2.agents[0]
    if not _pair_ok(ctx, [a1], a2):
        raise BuildFailed("I10 mixed: agents too close")
    a2.group = "g_%s2" % kinds[1]
    return Built([a1, a2], [], b1.events + b2.events, {"agent_kinds": list(kinds), "design_core_ids": [a1.id, a2.id]})


# ------------------------------------------------------------------------------------------------ assembly
def assemble_scene(ctx: StudyCtx, sid: str, seed: int, interaction: str, built: Built, level_name: str, cell: str = "", start_mode: str = "progress",
                   extra_study: Optional[dict] = None) -> dict:
    ags = sorted(built.agents, key=lambda a: a.id)
    if not finalize_groups(ctx, ags):
        raise BuildFailed("sync-group trigger / held-pose check failed")
    groups = {}
    for a in ags:
        groups.setdefault(a.group, []).append(a.id)
    d = {"scenario_id": sid, "world": ctx.map_name, "seed": int(seed), "duration": float(ctx.duration), "dt": DT,
         "robot": {"start": [float(v) for v in ctx.start], "goal": [float(v) for v in ctx.goal], "radius": ctx.r_robot},
         "camera": {"h_fov_deg": 87.0, "min_depth": 0.3, "max_depth": 7.0, "min_range": 0.3, "max_range": 7.0},
         "limits": {"v_max": 2.0, "a_max": 2.0}, "map_bounds": None,
         "occluders": [{"id": i, "polygon": np.round(p, 4).tolist()} for i, p in ctx.occluders],
         "crossings": {}, "pedestrians": [a.ped_dict() for a in ags]}
    if built.pairs:
        d["pairs"] = built.pairs
    d["arena"] = {"offset": [0.0, 0.0], "map": ctx.map_name, "world": ctx.map_name, "occluders_by": "world",
                  "clutter": [dict(e) for e in ctx.clutter]}
    d["design"] = {"vref": ctx.vref, "t_lag": ctx.t_lag, "route": [[round(v, 4) for v in q] for q in ctx.route_pts], "nominal_robot": "straight start -> goal at vref after t_lag (= the reference path of arena_ref_path.py)"}
    scn = scenario_from_dict(d)
    trajs = ss.trajs_of(scn)
    dens = ss.density_level(trajs, scn, ctx.nom)
    lo, hi = BANDS_DENSITY[level_name]
    info = dict(built.info)
    if ctx.person_occ_stats or interaction == "I7":      # opt-in (always for I7) (scenes round, M-D): person-aware occlusion of every person on the nominal path; the longest run per designed core member
        pids = [a.id for a in ags if a.is_person]
        po = ss.person_occlusion(trajs, ctx.nom, ss.static_polys(scn), ids=pids)
        core_ids = [i for i in info.get("design_core_ids", []) if i in po]
        by_member = {str(i): round(max([x["dur"] for x in po[i]], default=0.0), 2) for i in core_ids}
        info["person_occlusion_designed_s"] = max(by_member.values(), default=0.0)
        info["person_occlusion_by_member_s"] = by_member
        info["n_person_occl_gt1s"] = int(sum(1 for i in pids for x in po[i] if x["dur"] > 1.0))
    study = {"cell": cell, "interaction": interaction, "seed": int(seed), "start_mode": start_mode, "held_onset": True,
             "density": {"level_name": level_name, "band": [lo, hi], "level_nominal": dens["level"], "max_in_view": dens["max"],
                         "n_persons": sum(1 for a in ags if a.is_person)},
             "events": sorted(built.events, key=lambda e: e["t"]), "sync_groups": groups, "params": info,
             "skin_pool": list(SKINS), "vref": ctx.vref, "t_lag": ctx.t_lag, "route_length_m": round(ctx.nom.L, 3), "t_goal_nominal_s": round(ctx.nom.t_goal, 3)}
    if ctx.n_peds is not None:          # N is an input, the band is a label: reported in-view levels (static-only = D11 definition, and with person occlusion)
        dp = ss.density_level(trajs, scn, ctx.nom, person_occlusion=True)
        study["n_peds"] = int(ctx.n_peds)
        study["clock"] = ctx.clock
        study["density"]["strict"] = False
        study["density"]["level_static_only"] = dens["level"]
        study["density"]["level_person_occl"] = dp["level"]
        study["density"]["max_in_view_person_occl"] = dp["max"]
    if extra_study:
        extra_study = dict(extra_study)
        if "density_strict" in extra_study:
            study["density"]["strict"] = bool(extra_study.pop("density_strict"))
        study.update(extra_study)
    d["study"] = study
    return d


def make_scene(ctx: StudyCtx, interaction: str, builder, sid: str, seed: int, level_name: str = "low", attempts: int = 20, cell: str = "", add_density: bool = True,
               structure_check=None, start_mode: str = "progress", extra_study: Optional[dict] = None, **kw) -> dict:
    """Retry ``builder(ctx, **kw)`` with fresh draws until the scene validates (validator with ``held_onset`` + study checks); background persons are added
    to reach the density band. Raises BuildFailed with the last reasons."""
    from . import study_checks as sc
    last = []
    for k in range(attempts):
        try:
            built = builder(ctx, **kw)
            band = BANDS_DENSITY[level_name]
            if ctx.clock == "scene":                  # one scene clock (M-B): every agent shares the sync group, so pair gaps are checked at the nominal timing only
                for a_ in built.agents:
                    a_.group = ctx.scene_group
            if ctx.n_peds is not None and n_persons(built.agents) > ctx.n_peds:
                raise BuildFailed("n_peds %d < %d persons of the designed interaction" % (ctx.n_peds, n_persons(built.agents)))
            if add_density and ctx.bg_mode == "crowd":     # scenes round WP-E: the whole background comes from one offline crowd simulation
                if ctx.clock != "scene" or ctx.n_peds is None:
                    raise ValueError("bg_mode crowd needs clock 'scene' and n_peds")
                from . import crowd_sim
                st = crowd_sim.add_crowd(ctx, built.agents, ctx.n_peds - n_persons(built.agents))
                if st["n_persons"] < ctx.n_peds:
                    raise BuildFailed("crowd: %d of %d persons placed (%s)" % (st["n_persons"], ctx.n_peds, st.get("why", "")))
            elif interaction not in ("I6",):
                st = add_background(ctx, built.agents, band, axis_only=ctx.bg_axis_only, max_cand=ctx.bg_max_cand, t_in_min=ctx.bg_t_in_min, lanes=ctx.bg_lanes, window_s=ctx.bg_window_s,
                                    n_peds=ctx.n_peds) if add_density else {"level": 0}
                if add_density and ctx.n_peds is not None:
                    if st["n_persons"] < ctx.n_peds:
                        raise BuildFailed("%d of %d persons placed after %d candidates" % (st["n_persons"], ctx.n_peds, st["tried"]))
                elif add_density and st["level"] < band[0]:
                    raise BuildFailed("density %d < %d" % (st["level"], band[0]))
            sc_ = assemble_scene(ctx, sid, seed, interaction, built, level_name, cell, start_mode, extra_study)
            res = sc.check_scene(sc_, clearance_fn=ctx.exact_clear_fn)
            bad = [c for c in res if not c.ok]
            if not bad:
                return sc_
            last = ["%s: %s" % (c.name, c.detail) for c in bad]
            for c in bad:
                ctx.count("check_fail:" + c.name)
        except BuildFailed as e:
            last = [str(e)]
            ctx.count("build_fail:" + str(e)[:70])
        ctx.next_id = 101
    raise BuildFailed("%s: %d attempts failed; last: %s; counters %s" % (interaction, attempts, "; ".join(last), ctx.stats))
