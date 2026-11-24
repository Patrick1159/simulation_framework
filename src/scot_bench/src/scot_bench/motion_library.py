"""Pedestrian motion primitives P1-P8 and their composition (spec_motion_library.md, survey lit/ped_motion_primitives_survey.md sec. 3.2).

Per pedestrian: ROUTE (polyline on the waypoint graph) x SPEED PROGRAM (motion.py) x ABSOLUTE SCHEDULE (script time 0 = GO, the same for every method;
no robot-relative triggers). Robot-related primitives (P6, P7) are placed relative to the robot's NOMINAL path (straight start -> goal at v_ref after
the start-up lag, i.e. the reference path the trigger publishes) but scheduled in absolute time.

Rules that hold for EVERY primitive (generalisation of the part-1 pre-roll, spec_scene_motion.md):
  * every pedestrian starts to move at or before GO (onset t_start <= 0, at most PRE_ROLL_MAX before): it is held at the first route point until t_start
    and that point is invisible from the robot start pose (FOV / depth / occluders, validator.visible_before_motion); so no pedestrian is ever seen
    standing, and none waits in view while the robot drives;
  * it moves until the end of the scene: the route is extended by wander legs (P5 without or with stops, as the primitive says) until the program
    outlasts the scene; the only standing intervals are the dwells the primitive designs (stop-and-go, conversation, turn-back, in-place turns), listed in
    ``meta.dwells``.

Primitives (provenance of the numbers: survey 3.2 table; [design] = no source, stated as such):
  P1 walk            straight leg between two nodes in line of sight (>= 6 m), v ~ U(1.0, 1.4) m/s (given by the caller)
  P2 turn            route with >= 1 heading change >= 45 deg (arc R >= 1 m, or in place), chain of 2-3 graph legs
  P3 turn-back       walk >= 5 m, optional hesitation dwell, reverse in place (= P2 with 180 deg) and walk back along the same route
  P4 stop-and-go     2-3 legs with 1-2 stops: dwell ~ hesitation U(0.5, 2) s [survey P4] or conversation 5 / 10 s [Arena TALKING_BASE_TIME 5 / 10]
  P5 wander          chain of random goals, shortest path, stop probability per goal U(0.10, 0.25) [Arena CHATTING_PROBABILITY], dwell as P4
  P6 corridor transit with (alpha = 0) / against (alpha = 180) the robot's main flow, lateral offset 0.8-1.4 m [design], side-by-side at the nominal
                     robot position at the design time
  P7 cross           crosses the nominal path at 45 / 90 / 135 deg, from the left or right (near / far side), passing the crossing point when the robot is
                     ``lead`` = 1.5-3.5 m [design; the pilot crossing used d_pre 2.5 m] before it
  P8 pairs           follow (same route, lag 1-3 s), group (lateral offset 0.6-1.0 m), ped-ped cross (60 / 90 / 120 deg, designed gap between the disc boundaries
                     0.3 / 0.6 / 1.0 m)
"""
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

from . import motion as mo
from .labeler import FovParams
from .waypoint_graph import WaypointGraph, segment_min_clearance

PRE_ROLL_MAX = 15.0       # [s] longest pre-roll [design]: the scene node delays the robot's GO by it
SPEED_RANGE = (1.0, 1.4)  # [m/s] decided (user 2026-11-08; Brown 2021 1.35, ETH 1.38)
HESITATION = (0.5, 2.0)   # [s] survey P4
CONVERSATION = (5.0, 10.0)  # [s] Arena TALKING_BASE_TIME 5 / 10 s
P_STOP = (0.10, 0.25)     # per goal, Arena default_actor_config CHATTING_PROBABILITY
LAG = (1.0, 3.0)          # [s] follow lag [design, survey P8]
GROUP_OFFSET = (0.6, 1.0)  # [m] centre-to-centre [design, survey P8]
GAP_TARGETS = (0.3, 0.6, 1.0)  # [m] ped-ped near-miss gap between disc boundaries
P6_LATERAL = (0.8, 1.4)   # [m]
P7_LEAD = (1.5, 3.5)      # [m]
D_IN, D_OUT = 3.0, 2.5    # [m] straight approach / exit of a designed pass


class NeedLeadIn(ValueError):
    def __init__(self, msg, deficit=0.0):
        ValueError.__init__(self, msg)
        self.deficit = deficit


@dataclass
class Ctx:
    rng: np.random.Generator
    graph: WaypointGraph
    start: Tuple[float, float, float]
    goal: Tuple[float, float]
    vref: float
    t_lag: float
    duration: float
    dt: float = 0.05
    r_ped: float = 0.25
    r_robot: float = 0.25
    fov: FovParams = field(default_factory=lambda: FovParams(87.0, 0.3, 7.0))
    polys: list = field(default_factory=list)      # [(id, polygon)] occluders (script frame = world frame)

    def __post_init__(self):
        s, g = np.array(self.start[:2], float), np.array(self.goal, float)
        self.p0 = s
        self.L = float(np.linalg.norm(g - s))
        self.e = (g - s) / self.L
        self.n = np.array([-self.e[1], self.e[0]])
        from .scenario import CAMERA_AHEAD
        self.cam = s + CAMERA_AHEAD * np.array([math.cos(self.start[2]), math.sin(self.start[2])])

    def nominal(self, t):
        """Nominal robot position at script time t: rest until t_lag, then v_ref along the straight start -> goal segment."""
        t = np.asarray(t, float)
        sd = np.clip(self.vref * (t - self.t_lag), 0.0, self.L)
        return self.p0[None, :] + sd[..., None] * self.e[None, :]

    def t_nominal(self, s):
        return self.t_lag + s / self.vref

    def invisible_at_go(self, xy) -> bool:
        from .validator import _disc_visible
        return not _disc_visible(self.cam, float(self.start[2]), np.asarray(xy, float), self.r_ped, self.polys, self.fov)["visible"]

    def speed(self):
        return float(self.rng.uniform(*SPEED_RANGE))

    def dwell_draw(self):
        r = self.rng
        if r.random() < 0.5:
            return float(r.uniform(*HESITATION))
        return float(r.choice(CONVERSATION))


@dataclass
class Plan:
    route: List[np.ndarray]
    v: float
    tags: List[str]
    dwell: Dict[int, float] = field(default_factory=dict)
    reverse: set = field(default_factory=set)
    anchor: Optional[int] = None          # route index of the designed pass point
    t_arrive: Optional[float] = None      # script time at the anchor
    t_start: Optional[float] = None       # explicit schedule (else: sampled)
    allow_inplace: bool = False
    p_stop: float = 0.0
    design: dict = field(default_factory=dict)
    need_turn: bool = False
    r_min: float = mo.R_MIN
    r_pref: float = mo.R_MAX              # preferred arc radius (the group primitive uses wide arcs: the outer partner walks R + d)
    lead: Optional[List[np.ndarray]] = None   # extendable lead-in (graph nodes, far end first); the effective route is pull(lead + [route[0]])[:-1] + route
    lead_len: int = 0


@dataclass
class Realized:
    t0: float
    xy: np.ndarray           # (K, 2) samples at t0 + k dt up to the duration
    v: float
    meta: dict


def chain(legs):
    """Concatenate polylines that share their end / start node; returns (points, indices of the leg end points)."""
    pts, ends = [], []
    for k, leg in enumerate(legs):
        leg = [np.asarray(p, float) for p in leg]
        pts += leg if k == 0 else leg[1:] if np.linalg.norm(leg[0] - pts[-1]) < 1e-6 else leg
        ends.append(len(pts) - 1)
    return pts, ends


# ------------------------------------------------------------------------------------------------ graph helpers
def random_leg(ctx: Ctx, i: int, min_len: float = 4.0, avoid: Optional[np.ndarray] = None, tries: int = 30, min_first: float = 0.0, cos_min: float = -0.5):
    g = ctx.graph
    for _ in range(tries):
        j = int(ctx.rng.integers(g.n))
        if j == i:
            continue
        r = g.route(i, j)
        L = float(np.sum(np.linalg.norm(np.diff(r, axis=0), axis=1)))
        if L < min_len:
            continue
        if min_first > 0 and len(r) > 1 and float(np.linalg.norm(r[1] - r[0])) < min_first:
            continue
        if avoid is not None and len(r) > 1:
            d1 = (r[1] - r[0]) / np.linalg.norm(r[1] - r[0])
            if float(np.dot(d1, avoid)) < cos_min:        # no immediate backtrack (cos 120 deg) except P3
                continue
        return j, r
    raise NeedLeadIn("no random leg from node %d" % i)


def wander_legs(ctx: Ctx, i0: int, n_legs: int, min_len: float = 4.0):
    legs, ends = [], []
    i, prev_dir = i0, None
    for _ in range(n_legs):
        j, r = random_leg(ctx, i, min_len, prev_dir)
        legs.append(r)
        prev_dir = (r[-1] - r[-2]) / np.linalg.norm(r[-1] - r[-2])
        i = j
    return chain(legs), i


def extend_plan(ctx: Ctx, plan: Plan):
    """Append one wander leg (the route did not outlast the scene)."""
    g = ctx.graph
    last = plan.route[-1]
    d_prev = plan.route[-1] - plan.route[-2]
    d_prev = d_prev / max(np.linalg.norm(d_prev), 1e-9)
    d = np.linalg.norm(g.nodes - last[None, :], axis=1)
    cands = []
    for i in np.argsort(d):
        if d[i] < max(2.5, 2.0 * plan.r_min):
            continue
        if d[i] > 8.0:
            break
        if segment_min_clearance(g.clearance_fn, last, g.nodes[i]) >= g.clear:
            turn = math.degrees(math.acos(float(np.clip(np.dot((g.nodes[i] - last) / d[i], d_prev), -1, 1))))
            cands.append((turn, int(i)))
    if not cands:
        raise NeedLeadIn("no join node")
    cands.sort()
    m = cands[int(ctx.rng.integers(min(3, len(cands))))][1]
    dj = (g.nodes[m] - last) / max(np.linalg.norm(g.nodes[m] - last), 1e-9)
    j, r = random_leg(ctx, m, 4.0, dj, min_first=max(2.0, 2.0 * plan.r_min), cos_min=-0.5 if plan.r_min <= mo.R_MIN else 0.2, tries=60)
    base = len(plan.route) - 1                      # index of the join point (the old end)
    add = [g.nodes[m]] if np.linalg.norm(g.nodes[m] - last) > 1e-6 else []
    plan.route = plan.route + add + [np.asarray(p, float) for p in r[1:]]
    if plan.p_stop > 0 and plan.anchor != base and ctx.rng.random() < plan.p_stop:
        plan.dwell[base] = plan.dwell.get(base, 0.0) + ctx.dwell_draw()
        plan.allow_inplace = True


# ------------------------------------------------------------------------------------------------ realisation
def realize(ctx: Ctx, plan: Plan) -> Realized:
    """Route + program + schedule -> samples on the scene grid. Raises RouteTooShort / NeedLeadIn / PathInfeasible."""
    route, off = plan.route, 0
    if plan.lead:
        pl = list(ctx.graph.pull_string(np.array(plan.lead + [plan.route[0]]))[:-1])
        route, off = pl + list(plan.route), len(pl)
    path = mo.build_path(route, {k + off: v for k, v in plan.dwell.items()}, plan.allow_inplace, ctx.graph.clearance_fn, r_pref=plan.r_pref, r_min=plan.r_min,
                         reverse_nodes=set(k + off for k in plan.reverse))
    prog = mo.speed_program(path, plan.v)
    dt = ctx.dt
    if plan.anchor is not None:
        tau = prog.time_at_s(path.node_s[plan.anchor + off])
        t_start = round((plan.t_arrive - tau) / dt) * dt
        if t_start > 1e-9:
            raise NeedLeadIn("anchor reached %.2f s too early" % t_start, deficit=t_start)
    else:
        t_start = plan.t_start if plan.t_start is not None else -dt * round(float(ctx.rng.uniform(0.0, 6.0)) / dt)
    if t_start < -PRE_ROLL_MAX - 1e-9:
        raise NeedLeadIn("pre-roll %.1f s > %.1f s" % (-t_start, PRE_ROLL_MAX), deficit=0.0)
    t, xy, sp = mo.sample_on_grid(path, prog, t_start, ctx.duration, dt)
    if not ctx.invisible_at_go(xy[0]):
        raise NeedLeadIn("pre-go point visible", deficit=0.0)
    ev = mo.program_events(path, prog, t_start)
    if any(b > ctx.duration - 0.6 and a < ctx.duration for a, b, _ in ev["dwells"]):
        raise mo.PathInfeasible("a dwell reaches the end of the scene (the pedestrian must move at the end)")
    meta = dict(tags=list(plan.tags), v=round(plan.v, 3), t_start=round(float(t_start), 3), length_m=round(path.length, 2), **ev)
    if plan.design:
        meta["design"] = plan.design
    if plan.need_turn and not any(tn["angle_deg"] >= 45.0 for tn in ev["turns"]):
        raise mo.PathInfeasible("P2 route without a 45 deg turn")
    return Realized(t0=float(t_start), xy=xy, v=plan.v, meta=meta)


def realize_loop(ctx: Ctx, plan: Plan, max_iter: int = 40) -> Realized:
    """Realise; on NeedLeadIn prepend graph nodes to the lead-in, on RouteTooShort append wander legs."""
    for _ in range(max_iter):
        try:
            return realize(ctx, plan)
        except mo.RouteTooShort:
            extend_plan(ctx, plan)
        except NeedLeadIn:
            if plan.lead is None:
                raise
            prepend_lead(ctx, plan)
    raise NeedLeadIn("realise loop did not converge")


def prepend_lead(ctx: Ctx, plan: Plan):
    """Lengthen the lead-in backwards by one random graph node (a walk away from its far end; the node must see that end)."""
    g = ctx.graph
    first = plan.lead[0]
    k = g.nearest(first)
    cand = [j for j in g.nbrs[k] if np.linalg.norm(g.nodes[j] - first) > 0.5
            and segment_min_clearance(g.clearance_fn, g.nodes[j], first) >= g.clear]
    if not cand:
        raise NeedLeadIn("lead-in dead end")
    ref = plan.route[0]
    away = np.array([np.linalg.norm(g.nodes[j] - ref) for j in cand])
    w = np.exp(away / 3.0)
    j = cand[int(ctx.rng.choice(len(cand), p=w / w.sum()))]
    plan.lead = [g.nodes[j]] + plan.lead
    plan.lead_len += 1


# ------------------------------------------------------------------------------------------------ primitives (plans)
def _rand_node(ctx: Ctx, kinds=None) -> int:
    g = ctx.graph
    idx = [i for i in range(g.n) if kinds is None or g.kind[i] in kinds]
    return int(ctx.rng.choice(idx))


def p1_walk(ctx: Ctx) -> Plan:
    g = ctx.graph
    for _ in range(60):
        i = _rand_node(ctx)
        j = int(ctx.rng.integers(g.n))
        d = float(np.linalg.norm(g.nodes[i] - g.nodes[j]))
        if d >= 6.0 and segment_min_clearance(g.clearance_fn, g.nodes[i], g.nodes[j]) >= g.clear:
            return Plan([g.nodes[i], g.nodes[j]], ctx.speed(), ["P1"])
    raise NeedLeadIn("P1: no straight 6 m leg")


def p2_turn(ctx: Ctx) -> Plan:
    i = _rand_node(ctx)
    (pts, ends), _ = wander_legs(ctx, i, int(ctx.rng.integers(2, 4)))
    return Plan(pts, ctx.speed(), ["P2"], need_turn=True, allow_inplace=True)


def p3_turn_back(ctx: Ctx) -> Plan:
    g = ctx.graph
    i = _rand_node(ctx)
    j, r = random_leg(ctx, i, 5.0)
    r = [np.asarray(p, float) for p in r]
    pts = r + r[::-1][1:]
    k = len(r) - 1
    dwell = {k: float(ctx.rng.uniform(*HESITATION))} if ctx.rng.random() < 0.5 else {}
    return Plan(pts, ctx.speed(), ["P3"], dwell=dwell, reverse={k}, allow_inplace=True)


def p4_stop_and_go(ctx: Ctx) -> Plan:
    i = _rand_node(ctx)
    n_legs = int(ctx.rng.integers(2, 4))
    (pts, ends), _ = wander_legs(ctx, i, n_legs)
    n_stops = int(ctx.rng.integers(1, 3))
    dwell = {}
    for e in ends[:-1][:n_stops] if n_legs > 1 else []:
        dwell[e] = ctx.dwell_draw()
    if not dwell:
        dwell[ends[0]] = ctx.dwell_draw()
        if ends[0] >= len(pts) - 1:
            raise NeedLeadIn("P4: no interior node")
    return Plan(pts, ctx.speed(), ["P4"], dwell=dwell, allow_inplace=True)


def p5_wander(ctx: Ctx) -> Plan:
    i = _rand_node(ctx)
    (pts, ends), _ = wander_legs(ctx, i, 2)
    ps = float(ctx.rng.uniform(*P_STOP))
    dwell = {e: ctx.dwell_draw() for e in ends[:-1] if ctx.rng.random() < ps}
    return Plan(pts, ctx.speed(), ["P5"], dwell=dwell, allow_inplace=True, p_stop=ps)


def anchored_plan(ctx: Ctx, xp, u, t_arrive: float, v: float, tags, design: dict, p_stop: float = 0.0) -> Plan:
    """Route that passes ``xp`` with heading ``u`` at script time ``t_arrive``: straight approach D_IN m, straight exit D_OUT m, a lead-in that the
    realisation loop lengthens until the pass can be reached on time and the first point is invisible, wander legs after the exit."""
    g = ctx.graph
    xp, u = np.asarray(xp, float), np.asarray(u, float)
    a, b = xp - D_IN * u, xp + D_OUT * u
    if segment_min_clearance(g.clearance_fn, a, b) < g.clear:
        raise NeedLeadIn("pass line not free")
    d = np.linalg.norm(g.nodes - a[None, :], axis=1)
    best, bi = None, None
    for i in np.argsort(d):
        if d[i] < 3.0:
            continue
        if d[i] > 8.0:
            break
        if segment_min_clearance(g.clearance_fn, g.nodes[i], a) < g.clear:
            continue
        turn = math.degrees(math.acos(float(np.clip(np.dot((a - g.nodes[i]) / d[i], u), -1, 1))))     # heading change at A
        if best is None or turn < best:
            best, bi = turn, int(i)
    if bi is None:
        raise NeedLeadIn("no lead-in node 3-8 m before the approach point")
    plan = Plan([a, xp, b], v, list(tags), anchor=1, t_arrive=t_arrive, p_stop=p_stop, design=dict(design), lead=[g.nodes[bi]])
    return plan


def _rot(v, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def p7_cross(ctx: Ctx, beta: Optional[float] = None, side: Optional[int] = None) -> Plan:
    r = ctx.rng
    beta = float(r.choice([45.0, 90.0, 135.0])) if beta is None else beta
    side = int(r.choice([-1, 1])) if side is None else side         # +1: the pedestrian comes from the robot's left
    psi = -side * beta
    u = _rot(ctx.e, psi)
    lead = float(r.uniform(*P7_LEAD))
    sx = float(r.uniform(0.35, 0.65)) * ctx.L
    x = ctx.p0 + ctx.e * sx
    t_arr = ctx.t_nominal(sx - lead)
    v = ctx.speed()
    d = dict(type="cross", beta_deg=beta, origin_side="left" if side > 0 else "right", s_x=round(sx, 2), lead_m=round(lead, 2),
             t_arrive=round(t_arr, 2))
    return anchored_plan(ctx, x, u, t_arr, v, ["P7"], d)


def p6_transit(ctx: Ctx, against: Optional[bool] = None) -> Plan:
    r = ctx.rng
    against = bool(r.random() < 0.5) if against is None else against
    lat = float(r.choice([-1.0, 1.0]) * r.uniform(*P6_LATERAL))
    sx = float(r.uniform(0.3, 0.7)) * ctx.L
    x = ctx.p0 + ctx.e * sx + ctx.n * lat
    u = -ctx.e if against else ctx.e
    t_arr = ctx.t_nominal(sx)
    v = ctx.speed()
    d = dict(type="transit", direction="against" if against else "with", lateral_m=round(lat, 2), s_x=round(sx, 2), t_arrive=round(t_arr, 2))
    return anchored_plan(ctx, x, u, t_arr, v, ["P6"], d)


SINGLE = {"P1": p1_walk, "P2": p2_turn, "P3": p3_turn_back, "P4": p4_stop_and_go, "P5": p5_wander}
ROBOT_REL = {"P6": p6_transit, "P7": p7_cross}


def make_single(ctx: Ctx, prim: str, tries: int = 30) -> Realized:
    """One pedestrian of primitive ``prim`` (P1-P7); retries the random choices; raises NeedLeadIn if none works."""
    f = SINGLE.get(prim) or ROBOT_REL[prim]
    last = None
    for _ in range(tries):
        try:
            plan = f(ctx)
            return realize_loop(ctx, plan)
        except (NeedLeadIn, mo.PathInfeasible, mo.RouteTooShort, ValueError) as e:
            last = e
    raise NeedLeadIn("%s: %s" % (prim, last))


# ------------------------------------------------------------------------------------------------ P8 pairs
def _heading_normal(xy, dt):
    v = np.gradient(xy, dt, axis=0)
    sp = np.linalg.norm(v, axis=1)
    h = np.zeros_like(v)
    mv = np.nonzero(sp > 0.05)[0]
    last = v[mv[0]] / sp[mv[0]] if len(mv) else np.array([1.0, 0.0])       # held before the onset at the first heading (no jump when it starts)
    for k in range(len(v)):
        if sp[k] > 0.05:
            last = v[k] / sp[k]
        h[k] = last
    return np.stack([-h[:, 1], h[:, 0]], 1)


def make_follow(ctx: Ctx, tries: int = 20):
    """Leader walks a route; the follower walks the SAME route (same speed) ``lag`` s later: it passes the leader's first route point ``lag`` s after the
    leader left it. The follower is held 1.5 m BEHIND that point (on the extension of the first segment, free and invisible), so that the two never
    stand on the same spot. Both start at or before GO."""
    last = None
    for _ in range(tries):
        try:
            lag = float(ctx.rng.uniform(*LAG))
            lag = round(lag / ctx.dt) * ctx.dt
            prim = str(ctx.rng.choice(["P1", "P5"]))
            plan = (p1_walk if prim == "P1" else p5_wander)(ctx)
            plan.dwell, plan.p_stop, plan.allow_inplace = {}, 0.0, False
            plan.t_start = -ctx.dt * round(float(ctx.rng.uniform(lag + 2.0, lag + 6.0)) / ctx.dt)
            a = realize_loop(ctx, plan)
            u = plan.route[1] - plan.route[0]
            u = u / np.linalg.norm(u)
            sb = plan.route[0] - 1.5 * u
            if segment_min_clearance(ctx.graph.clearance_fn, sb, plan.route[0]) < ctx.graph.clear or not ctx.invisible_at_go(sb):
                raise NeedLeadIn("no follower start behind the leader")
            route_b = [sb] + list(plan.route)
            path_b = mo.build_path(route_b, {}, False, ctx.graph.clearance_fn)
            tau = mo.speed_program(path_b, plan.v).time_at_s(path_b.node_s[1])
            t_b = round((plan.t_start + lag - tau) / ctx.dt) * ctx.dt
            if t_b > 1e-9:
                raise NeedLeadIn("follower would start after GO")
            b = realize(ctx, Plan(route_b, plan.v, ["P8"], t_start=t_b, allow_inplace=False))
            a.meta["tags"] = [prim, "P8-follow-leader"]
            b.meta["tags"] = [prim, "P8-follow"]
            return a, b, dict(type="follow", lag_s=round(lag, 2))
        except (NeedLeadIn, mo.PathInfeasible, mo.RouteTooShort, ValueError) as e:
            last = e
    raise NeedLeadIn("follow: %s" % last)


def make_group(ctx: Ctx, tries: int = 60):
    """Two pedestrians side by side: B(t) = A(t) + d n(t), n = left normal of A's heading (same schedule, lateral offset d, centre to centre)."""
    last = None
    for _ in range(tries):
        try:
            d = float(ctx.rng.uniform(*GROUP_OFFSET))
            prim = "P1"
            plan = p1_walk(ctx)
            plan.dwell, plan.p_stop, plan.allow_inplace = {}, 0.0, False
            plan.r_pref, plan.r_min = 4.0, 2.5     # wide arcs only (Brown 2021 tested radii 1-4 m): the inner partner walks R - d (d <= 1 m) at the same angular rate
            a = realize_loop(ctx, plan)
            n = _heading_normal(a.xy, ctx.dt)
            xy_b = a.xy + d * n
            if not ctx.invisible_at_go(xy_b[0]):
                raise NeedLeadIn("group partner visible")
            if np.min(ctx.graph.clearance_fn(xy_b)) < ctx.r_ped + 0.05:
                raise NeedLeadIn("group partner off free space")
            from .trajectory import Trajectory
            trb = Trajectory(a.t0 + ctx.dt * np.arange(len(xy_b)), xy_b)       # the validator's own finite differences, with margin
            if np.linalg.norm(trb.velocity_samples(), axis=1).max() > 1.9 or np.linalg.norm(trb.acceleration_samples(), axis=1).max() > 1.9:
                raise NeedLeadIn("group partner exceeds the speed / acceleration limits on the arcs (outer / inner path)")
            meta_b = dict(a.meta, tags=[prim, "P8-group"], dwells=[], turns=[])
            a.meta["tags"] = [prim, "P8-group"]
            return a, Realized(a.t0, xy_b, a.v, meta_b), dict(type="group", lateral_m=round(d, 4))
        except (NeedLeadIn, mo.PathInfeasible, mo.RouteTooShort, ValueError) as e:
            last = e
    raise NeedLeadIn("group: %s" % last)


def _min_dist_lines(ua, va, ta, ub, vb, tb):
    """min over t of |A(t) - B(t)| for A(t) = ua va (t - ta), B(t) = ub vb (t - tb) (both through the origin)."""
    w0 = -ua * va * ta + ub * vb * tb
    wd = ua * va - ub * vb
    den = float(np.dot(wd, wd))
    t = 0.0 if den < 1e-12 else -float(np.dot(w0, wd)) / den
    return float(np.linalg.norm(w0 + wd * t))


def make_ped_cross(ctx: Ctx, tries: int = 40):
    """Two pedestrians whose straight lines cross at Y with angle theta; the arrival times differ so that the closest approach is a designed gap between the
    disc boundaries (0.3 / 0.6 / 1.0 m, always > 0: a near miss never overlaps)."""
    g, r = ctx.graph, ctx.rng
    last = None
    for _ in range(tries):
        try:
            theta = float(r.choice([60.0, 90.0, 120.0]))
            gap = float(r.choice(GAP_TARGETS))
            target = 2 * ctx.r_ped + gap
            cand = [i for i in range(g.n) if g.clearance[i] >= 1.0]
            y = g.nodes[int(r.choice(cand))]
            ang = float(r.uniform(0, 360))
            ua = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
            ub = _rot(ua, theta * float(r.choice([-1.0, 1.0])))
            va, vb = ctx.speed(), ctx.speed()
            best = None
            for dlt in np.linspace(0.0, 5.0, 501):
                dd = _min_dist_lines(ua, va, 0.0, ub, vb, dlt)
                if best is None or abs(dd - target) < abs(best[1] - target):
                    best = (dlt, dd)
            if abs(best[1] - target) > 0.02:
                raise NeedLeadIn("no time gap gives the designed gap")
            dlt = best[0] * float(r.choice([-1.0, 1.0]))
            ta = float(r.uniform(5.0, max(6.0, ctx.duration - 8.0)))
            tb = ta + dlt
            des = dict(type="ped_cross", theta_deg=theta, gap_target_m=gap, y=[round(float(y[0]), 3), round(float(y[1]), 3)])
            pa = anchored_plan(ctx, y, ua, ta, va, ["P8"], dict(des, role="a"))
            pb = anchored_plan(ctx, y, ub, tb, vb, ["P8"], dict(des, role="b"))
            ra, rb = realize_loop(ctx, pa), realize_loop(ctx, pb)
            ra.meta["tags"], rb.meta["tags"] = ["P8-cross"], ["P8-cross"]
            return ra, rb, dict(type="cross", gap_target_m=gap, theta_deg=theta)
        except (NeedLeadIn, mo.PathInfeasible, mo.RouteTooShort, ValueError) as e:
            last = e
    raise NeedLeadIn("ped_cross: %s" % last)


PAIRS = {"follow": make_follow, "group": make_group, "cross": make_ped_cross}
