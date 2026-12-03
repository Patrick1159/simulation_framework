"""Crowd background by an offline social-force simulation, replayed open loop (scenes round, WP-E).

Why. Independent scripted background walks cannot reach N = 12 / 16: every pair must keep the 0.35 m gap over the whole scene, and placement saturates at
8-10 persons (wpA). User decision (Feishu 2026-11-26): the background crowd comes from an offline crowd simulation and is replayed open loop, as the
Arena simulator replays pedsim's social-force agents. The crowd does not react to the robot (paired comparison across front ends); the robot-start
keep-out and every other scene rule are still checked.

Entry point: :func:`add_crowd` (called by ``study_primitives.make_scene`` when ``ctx.bg_mode == "crowd"``); :func:`build_i6_crowd` is the empty core
builder of an I6 flow scene (the crowd supplies all N persons, ``ctx.crowd_routes == "axis"``).

Mechanism.
1. Social force model (Helbing & Molnar 1995, Phys. Rev. E 51:4282): m dv/dt = (v0 e - v) / tau + sum_j f_pers + f_wall, unit mass, semi-implicit Euler,
   sub-step h = 0.01 s, output on the scene grid DT = 0.05 s. e points at the route point 1 m ahead of the person's nearest route point (path following with look-ahead; the route is a string-pulled waypoint-graph path).
   * driving: tau = 0.5 s (HM95), v0 = the person's cruise speed drawn from SPEED_PERSON = 1.0-1.4 m/s (the validator / speed_band range).
   * person repulsion: f = A exp((D - d) / B) w(phi) n_ij with A = V0 / sigma = 2.1 / 0.3 = 7 m/s^2 and B = sigma = 0.3 m (HM95 interaction potential
     V0 = 2.1 m^2/s^2, sigma = 0.3 m; exponential form as in Helbing, Farkas & Vicsek 2000, Nature 407:487). D = r_i + r_j + 0.35 m, i.e. each person
     carries the effective radius r_ped + gap / 2 = 0.425 m, so D = 0.85 m = the centre-distance limit the scene rules require (validator gap 0.3 m
     + 0.05 m margin of ``_pair_ok``); the force at the limit is A and the equilibrium distance against a driving force v0 / tau = 2.4 m/s^2
     is D + B ln(A / 2.4) = 1.18 m.
   * anisotropy: w(phi) = lam + (1 - lam) (1 + cos phi) / 2, phi the angle between the person's heading and the direction to the other person,
     lam = 0.75 (Johansson, Helbing & Shukla 2007, Adv. Complex Syst. 10:271; the weighted form is the one used by Moussaid et al. 2009, PLoS ONE 4:e10047).
   * symmetry breaking: the repulsion direction is rotated by +15 deg (the same hand for everybody: "keep to one side"). Without it a perfectly
     head-on pair deadlocks (HM95 add random fluctuations; a deterministic handedness gives the same effect and keeps the build reproducible). The angle
     is an own choice, not taken from a paper [unverified].
   * static geometry: f = A_w exp((R_w - c) / B_w) grad(c) / |grad(c)| with c = ``ctx.clear_fn`` (clearance, finite-difference gradient on a 0.05 m
     raster built once from it), A_w = 2000 N / 80 kg = 25 m/s^2, B_w = 0.08 m (Helbing, Farkas & Vicsek 2000 wall interaction), R_w = r_ped + 0.25 m
     = 0.5 m, the clearance the scene rules require (``static_ped_clear``, r + 0.2 m) plus 0.05 m so that the equilibrium lies beyond the limit. A first version used the long-range border potential of HM95
     (U0 / R = 50 m/s^2, R = 0.2 m): its repulsion (3 m/s^2 at 1 m) exceeds the driving term (v0 / tau = 2.4 m/s^2), so a lone person could not pass
     within ~1 m of a door tip and stood still in front of 2 m doors (11 of 40 solo routes, M1) [M]; the short-range form does not.
   * limits: speed capped at 1.4 m/s; |a| capped at 1.8 m/s^2 (the validator limit a_max = 2.0 with 10 % margin for the grid differences).
   The values come from the papers above (recalled, not re-read, so [unverified] to the digit) and are fixed once; they are not tuned on results.
2. Scripted agents are one-way obstacles: the designed core interaction (and any I10 mover) keeps its exact script; crowd persons are repelled by it,
   it is not affected. Persons that have not started (held at their hidden source) are standing bodies for the others.
3. Routes. Source = a hidden waypoint-graph node, or a free point within 1.2 m of one (a corridor chain holds one node per 1-2.5 m), that passes ``ctx.hold_ok`` (held pose invisible until the person moves). The goal is a graph node
   whose shortest path crosses the camera wedge while the robot is there: the meeting time t_meet is drawn over the robot's route window, the onset is
   set so that the walk at v0 is in front of the nominal camera at t_meet, and the predicted in-view time on [t_lag, t_goal] must be >= 1.0 s. After the
   goal the person walks on to a further far node (sink chain) until the scene ends. ``routes = "axis"``: sources and goals at the two ends of the route
   axis, directions alternating (the crowd version of the I6 flow); ``"any"`` (default): any hidden source, any goal.
4. Standing. The model may stop a person (blocked in a bottleneck). Every interval with speed < STAND_SPEED for >= 0.2 s after the onset is written to
   ``meta.dwells`` with the tag "yield" (the validator's dwell mechanism), so the labels can see it. ``meta.v`` = v0, tags ``["background", "crowd"]``.
5. Joint simulation, then repair. All crowd persons are simulated together. The result is checked: centre distance >= r_i + r_j + 0.35 m to every
   other agent (all t), static clearance >= r + 0.2 m (``ctx.exact_clear_fn``), robot-start keep-out, speed / acceleration, moving at the scene end,
   total standing <= 8 s (a person stuck for longer is a simulation artefact). Every offender (the later onset of a violating pair) is removed, a
   replacement is drawn and everything is re-simulated; at most 20 iterations, then offenders are only removed (the returned set is always a verified one).

New problems and the answer inside the method:
* The social force gives no hard gap guarantee -> the effective radius (equilibrium beyond the limit) plus the post-check repair loop (5).
* The crowd does not react to the robot -> unchanged user decision (open loop); the robot-start keep-out is still checked, the in-view level is a label.
* The crowd may wander into the designed interaction -> scripted agents are hard obstacles for the crowd; the I7 level and person-occlusion statistics are
  recomputed on the final scene by ``study_checks`` as before.
* All crowd persons share the scene clock, so the earliest crowd onset sets the group trigger s*; the designed core keeps its script time.
"""
import math
from typing import Dict, List, Optional

import numpy as np

from . import scene_stats as ss
from . import study_primitives as sp
from .trajectory import Trajectory
from .validator import PED_GAP_MARGIN, ROBOT_START_KEEP_OUT, START_WINDOW, STAND_SPEED, standing_intervals
from .waypoint_graph import segment_min_clearance

PARAM_SET = "sfm_hm95_v1"
PARAMS = dict(
    tau=0.5,                 # relaxation time [s]                                  HM95
    A_ped=7.0, B_ped=0.3,    # person repulsion amplitude [m/s^2] / range [m]       HM95: V0 / sigma, sigma
    gap=PED_GAP_MARGIN + 0.05,   # required boundary gap [m] (validator 0.3 + 0.05 of _pair_ok); D_ij = r_i + r_j + gap
    lam=0.75,                # anisotropy                                           Johansson et al. 2007
    t_pred=1.0,              # [s] anticipation: the repulsion acts on the predicted closest approach within t_pred (Zanlungo et al. 2011, EPL 93:68005)
    bias_deg=15.0,           # deterministic handedness of the repulsion direction   own choice
    A_wall=25.0, B_wall=0.08,  # static repulsion amplitude [m/s^2] / range [m]       HFV2000: A = 2000 N / 80 kg, B = 0.08 m
    wall_extra=0.25,         # R_w = r_ped + wall_extra: the static_ped_clear clearance (r + 0.2) plus a 0.05 m margin (the wall analogue of the person's gap / 2)
    v_cap=1.4, a_cap=1.8,    # [m/s], [m/s^2]
    h=0.01,                  # integration sub-step [s]
    route_clear=0.7,         # string pulling keeps a shortcut only if it stays this far from static geometry [m] (the graph itself only guarantees 0.45 m, the limit of the scene rule)
    ds=0.1, look=1.0,        # route resolution [m] and look-ahead [m] of the path follower (the target is the route point ``look`` m ahead of the nearest route point)
    max_stand_s=8.0,         # total standing above which a person counts as stuck
    iters=20,                # repair iterations
    min_in_view_s=1.0,       # predicted in-view time on [t_lag, t_goal] of a drawn route
    src_jitter=1.2,          # a source is a hidden node or a free point within this distance of one [m]
    src_sep=1.2,             # sources keep this distance from each other, from scripted paths and from the robot start [m]
    grid_res=0.05,           # raster of the clearance / gradient field [m]
)


# ------------------------------------------------------------------------------------------------ static field
class _Field(object):
    """Clearance c and its unit gradient on a raster of ``res`` m (bilinear lookup), built once from ``ctx.clear_fn``."""

    def __init__(self, clear_fn, bounds, res):
        x0, x1, y0, y1 = bounds
        self.x0, self.y0, self.res = x0, y0, res
        xs = x0 + res * np.arange(int(math.ceil((x1 - x0) / res)) + 1)
        ys = y0 + res * np.arange(int(math.ceil((y1 - y0) / res)) + 1)
        X, Y = np.meshgrid(xs, ys)
        pts = np.stack([X.ravel(), Y.ravel()], 1)
        c = np.concatenate([np.asarray(clear_fn(pts[k:k + 20000]), float) for k in range(0, len(pts), 20000)]).reshape(X.shape)
        gy, gx = np.gradient(c, res)
        gn = np.maximum(np.hypot(gx, gy), 1e-9)
        self.F = np.stack([c, gx / gn, gy / gn], -1)            # (ny, nx, 3)
        self.ny, self.nx = c.shape

    def sample(self, P):
        fx = np.clip((P[:, 0] - self.x0) / self.res, 0.0, self.nx - 1.001)
        fy = np.clip((P[:, 1] - self.y0) / self.res, 0.0, self.ny - 1.001)
        ix, iy = fx.astype(int), fy.astype(int)
        ax, ay = (fx - ix)[:, None], (fy - iy)[:, None]
        F = self.F
        return (F[iy, ix] * (1 - ax) * (1 - ay) + F[iy, ix + 1] * ax * (1 - ay) + F[iy + 1, ix] * (1 - ax) * ay + F[iy + 1, ix + 1] * ax * ay)


def _field_bounds(ctx, pad=2.0):
    nodes = ctx.graph.nodes
    return (float(nodes[:, 0].min() - pad), float(nodes[:, 0].max() + pad), float(nodes[:, 1].min() - pad), float(nodes[:, 1].max() + pad))


# ------------------------------------------------------------------------------------------------ simulation
class _Plan(object):
    __slots__ = ("route", "v0", "t_on", "src")

    def __init__(self, route, v0, t_on, src):
        self.route, self.v0, self.t_on, self.src = route, float(v0), float(t_on), int(src)


def simulate(plans: List[_Plan], scripted: List[sp.Agent], radius: float, field: _Field, duration: float, dt: float, p: dict = PARAMS) -> np.ndarray:
    """Replay of the social-force model for ``plans`` among the fixed ``scripted`` agents; returns xy (n, K, 2) on the scene grid t = 0, dt, ..., duration.
    A person is held at its source until its onset (and is a standing body for the others), then walks its route."""
    n = len(plans)
    K = int(round(duration / dt)) + 1
    h = p["h"]
    nsub = int(round(dt / h))
    P = np.array([pl.route[0] for pl in plans], float)
    V = np.zeros((n, 2))
    v0 = np.array([pl.v0 for pl in plans])
    on_step = np.array([int(round(pl.t_on / dt)) * nsub for pl in plans])
    dense = [_dense(pl.route, p["ds"]) for pl in plans]
    M = max(len(d_) for d_ in dense)
    W = np.empty((n, M, 2))
    for i, d_ in enumerate(dense):
        W[i, :len(d_)] = d_
        W[i, len(d_):] = d_[-1]
    j = np.zeros(n, int)                       # progress pointer on the route (monotone): the target is the route point ``look`` m ahead of the nearest point
    win = np.arange(-3, int(2.0 / p["ds"]) + 1)
    la = int(round(p["look"] / p["ds"]))
    ar = np.arange(n)
    m = len(scripted)
    r_i = np.full(n, 0.25)
    Dreq = np.empty((n, n + m))
    Dreq[:, :n] = r_i[:, None] + r_i[None, :] + p["gap"]
    if m:
        r_s = np.array([a.radius for a in scripted])
        Dreq[:, n:] = r_i[:, None] + r_s[None, :] + p["gap"]
        ts = np.arange((K - 1) * nsub + 1) * h
        tg = dt * np.arange(len(scripted[0].xy))
        SC = np.stack([np.stack([np.interp(ts, tg, a.xy[:, 0]), np.interp(ts, tg, a.xy[:, 1])], -1) for a in scripted], 1)   # (S, m, 2)
        SV = np.concatenate([np.diff(SC, axis=0) / h, np.zeros((1, m, 2))], 0)
    cb, sb = math.cos(math.radians(p["bias_deg"])), math.sin(math.radians(p["bias_deg"]))
    lam, tau, A, B, t_pred = p["lam"], p["tau"], p["A_ped"], p["B_ped"], p["t_pred"]
    Aw, Bw, Rw = p["A_wall"], p["B_wall"], 0.25 + p["wall_extra"]
    eye = np.eye(n, n + m, dtype=bool)
    out = np.empty((n, K, 2))
    out[:, 0] = P
    step = 0
    for k in range(K - 1):
        for _ in range(nsub):
            act = step >= on_step
            cand = np.clip(j[:, None] + win[None, :], 0, M - 1)
            dd = np.linalg.norm(W[ar[:, None], cand] - P[:, None, :], axis=2)
            j = np.where(act, np.maximum(j, cand[ar, np.argmin(dd, axis=1)]), j)
            dwp = W[ar, np.minimum(j + la, M - 1)] - P
            dist = np.hypot(dwp[:, 0], dwp[:, 1])
            e = dwp / np.maximum(dist, 1e-9)[:, None]
            Q = np.concatenate([P, SC[step]], 0) if m else P
            Vq = np.concatenate([V, SV[step]], 0) if m else V
            D = P[:, None, :] - Q[None, :, :]
            d0 = np.maximum(np.hypot(D[..., 0], D[..., 1]), 1e-6)
            Vr = V[:, None, :] - Vq[None, :, :]
            vr2 = np.maximum((Vr * Vr).sum(-1), 1e-9)
            tc = np.clip(-(D * Vr).sum(-1) / vr2, 0.0, t_pred)                 # time of the closest approach within the anticipation window
            Dp = D + Vr * tc[..., None]                                          # predicted separation at that time (= D when the pair separates)
            dp = np.hypot(Dp[..., 0], Dp[..., 1])
            d = np.maximum(dp, 1e-6)
            nij = np.where((dp > 0.05)[..., None], Dp / d[..., None], D / d0[..., None])
            cosphi = -(D / d0[..., None] * e[:, None, :]).sum(-1)
            w = lam + (1.0 - lam) * 0.5 * (1.0 + cosphi)
            coef = A * np.exp(np.minimum((Dreq - d) / B, 6.0)) * w
            coef[eye] = 0.0
            coef[d0 > 5.0] = 0.0
            nrx, nry = cb * nij[..., 0] - sb * nij[..., 1], sb * nij[..., 0] + cb * nij[..., 1]
            F = np.stack([(coef * nrx).sum(1), (coef * nry).sum(1)], -1)
            f = field.sample(P)
            fw = Aw * np.exp(np.minimum((Rw - f[:, 0]) / Bw, 6.0))
            F += fw[:, None] * f[:, 1:3]
            a = (v0[:, None] * e - V) / tau + F
            an = np.hypot(a[:, 0], a[:, 1])
            a *= np.minimum(1.0, p["a_cap"] / np.maximum(an, 1e-9))[:, None]
            V = np.where(act[:, None], V + a * h, 0.0)
            vn = np.hypot(V[:, 0], V[:, 1])
            V *= np.minimum(1.0, p["v_cap"] / np.maximum(vn, 1e-9))[:, None]
            P = P + V * h
            step += 1
        out[:, k + 1] = P
    return out


# ------------------------------------------------------------------------------------------------ routes
class _Routes(object):
    """Graph-route helper: cached Dijkstra per source node, string-pulled legs, sink chains, route-axis zones."""

    def __init__(self, ctx, mode):
        self.ctx, self.g, self.mode = ctx, ctx.graph, mode
        self.clear = PARAMS["route_clear"]
        self._dj = {}
        nom = ctx.nom
        ss_ = np.arange(0.0, nom.L + 1e-9, 0.1)
        rp = nom.point(ss_)
        near = np.argmin(np.linalg.norm(self.g.nodes[:, None, :] - rp[None, :, :], axis=2), axis=1)
        self.s_node = ss_[near]
        self.zone = np.where(self.s_node <= 0.25 * nom.L, 0, np.where(self.s_node >= 0.75 * nom.L, 1, -1))     # 0 = start end, 1 = goal end of the route axis

    def dijkstra(self, i):
        if i not in self._dj:
            from scipy.sparse.csgraph import dijkstra
            self._dj[i] = dijkstra(self.g.cost, directed=False, indices=i, return_predecessors=True)
        return self._dj[i]

    def leg(self, i, j):
        dist, pred = self.dijkstra(i)
        if not np.isfinite(dist[j]):
            return None
        out = [j]
        while out[-1] != i:
            out.append(int(pred[out[-1]]))
        return self.g.pull_string(self.g.nodes[out[::-1]], clear=self.clear)

    def next_goal(self, rng, cur, last_zone):
        """The sink after a goal: a random far node (any: >= 6 m of graph distance; axis: a node in the opposite end zone). Uniform over the admissible nodes: the
        farthest nodes of a corridor map are its two ends, and a crowd that is sent to them all funnels through the same doors."""
        dist, _ = self.dijkstra(cur)
        ok = np.isfinite(dist) & (dist >= 6.0)
        if self.mode == "axis" and last_zone in (0, 1):
            z = ok & (self.zone == 1 - last_zone)
            if z.any():
                ok = z
        pool = np.nonzero(ok)[0]
        if not len(pool):
            return None
        return int(pool[int(rng.integers(len(pool)))])


def _in_wedge(cam, yaw, pts, dmin=1.5, dmax=6.5, half_deg=40.0):
    rel = pts - cam
    ax = rel @ np.array([math.cos(yaw), math.sin(yaw)])
    lat = rel @ np.array([-math.sin(yaw), math.cos(yaw)])
    return (ax >= dmin) & (ax <= dmax) & (np.abs(np.arctan2(lat, np.maximum(ax, 1e-9))) <= math.radians(half_deg))


def _dense(route, ds):
    s_ = _arc(route)
    t = np.arange(0.0, s_[-1] + 1e-9, ds)
    return np.stack([np.interp(t, s_, route[:, 0]), np.interp(t, s_, route[:, 1])], -1)


def _arc(route):
    seg = np.linalg.norm(np.diff(route, axis=0), axis=1)
    return np.concatenate([[0.0], np.cumsum(seg)])


def _walk(route, s_arc, v0, t_on, t):
    """Positions of a constant-speed walk along ``route`` (held before t_on, continued straight after the end)."""
    s = np.clip(v0 * (t - t_on), 0.0, s_arc[-1])
    return np.stack([np.interp(s, s_arc, route[:, 0]), np.interp(s, s_arc, route[:, 1])], -1)


def _draw_plan(ctx, R: _Routes, used_src, avoid_xy, k_dir, p, max_tries=250) -> Optional[_Plan]:
    """One crowd person: hidden source, goal, onset from a sampled meeting time, predicted in-view time >= ``min_in_view_s``, then a sink chain."""
    rng, nom, g = ctx.rng, ctx.nom, ctx.graph
    hid = np.array(ctx.hidden_nodes(), int)
    if not len(hid):
        ctx.count("crowd:no_hidden_nodes")
        return None
    t_lo = nom.t_lag + 0.5 / nom.vref + 1e-6
    t_grid = ss.time_grid(nom, ctx.duration)
    start_xy = np.asarray(ctx.start[:2], float)
    for _ in range(max_tries):
        v0 = ctx.speed()
        if R.mode == "axis":
            z_src = k_dir % 2
            cand = hid[R.zone[hid] == z_src]
        else:
            cand = hid
        if not len(cand):
            ctx.count("crowd:no_source_zone")
            return None
        i = int(cand[int(rng.integers(len(cand)))])
        # the source is a hidden node or a free point within ``src_jitter`` m of one (corridor chains hold one node per 1-2.5 m: 16 persons need more spots)
        off = rng.uniform(-1.0, 1.0, 2) * p["src_jitter"]
        S = g.nodes[i] + off
        if float(np.linalg.norm(off)) > p["src_jitter"] or float(ctx.clear_fn(S[None, :])[0]) < ctx.r_ped + 0.25 or segment_min_clearance(ctx.clear_fn, S, g.nodes[i]) < g.clear:
            ctx.count("crowd:source_jitter_rejected")
            continue
        if (len(avoid_xy) and float(np.min(np.linalg.norm(avoid_xy - S, axis=1))) < p["src_sep"]) or float(np.linalg.norm(S - start_xy)) < p["src_sep"]:
            ctx.count("crowd:source_near_other")
            continue
        dist, _ = R.dijkstra(i)
        if R.mode == "axis":
            gc = np.nonzero(np.isfinite(dist) & (R.zone == 1 - z_src) & (dist >= 4.0))[0]
        else:
            gc = np.nonzero(np.isfinite(dist) & (dist >= 4.0))[0]
        if not len(gc):
            ctx.count("crowd:no_goal")
            continue
        j = int(gc[int(rng.integers(len(gc)))])
        route = R.leg(i, j)
        if route is None:
            continue
        route = g.pull_string(np.vstack([S[None, :], route]), clear=p["route_clear"])          # start at the (jittered) source point; the string pull drops the first node when the point sees the next one
        s_arc = _arc(route)
        t_meet = float(rng.uniform(nom.t_lag + 1.0, nom.t_goal - 1.0))
        cam, yaw = nom.cam(np.array([t_meet]))[0], float(nom.yaw_at_s(nom.s_at(t_meet)))
        pts = np.stack([np.interp(np.arange(0.0, s_arc[-1], 0.1), s_arc, route[:, 0]), np.interp(np.arange(0.0, s_arc[-1], 0.1), s_arc, route[:, 1])], -1)
        inw = np.nonzero(_in_wedge(cam, yaw, pts))[0]
        if not len(inw):
            ctx.count("crowd:route_misses_wedge")
            continue
        t_on = round((t_meet - 0.1 * float(inw[0]) / v0) / ctx.dt) * ctx.dt
        if t_on < t_lo or t_on > nom.t_goal - 2.0:
            ctx.count("crowd:onset_out_of_window")
            continue
        # predicted in-view time (static occluders, nominal camera) of the constant-speed walk on [t_lag, t_goal]
        pr = _walk(route, s_arc, v0, t_on, t_grid)
        _, vis = ss.nominal_visibility({0: Trajectory(t_grid, pr)}, nom, ctx.occluders, ids=[0])
        vm = ss.visible_mask(vis[0])
        runs = [(b - a) * ctx.dt for a, b in ss.runs(vm)] if vm.any() else [0.0]
        if max(runs) < p["min_in_view_s"] - 1e-9:
            ctx.count("crowd:in_view_too_short")
            continue
        if not ctx.hold_ok(S, ctx.r_ped, t_on):
            ctx.count("crowd:source_visible")
            continue
        # sink chain until the walk outlasts the scene
        nodes = [i, j]
        chain = [route]
        need = v0 * (ctx.duration - t_on) * 1.1 + 4.0
        cur, zone = j, int(R.zone[j])
        while sum(_arc(c)[-1] for c in chain) < need:
            nx = R.next_goal(rng, cur, zone)
            if nx is None:
                break
            leg = R.leg(cur, nx)
            if leg is None:
                break
            chain.append(leg)
            cur, zone = nx, int(R.zone[nx])
        full = np.vstack([chain[0]] + [c[1:] for c in chain[1:]])
        ctx.count("crowd:plan_ok")
        return _Plan(full, v0, t_on, i)
    ctx.count("crowd:plan_failed")
    return None


# ------------------------------------------------------------------------------------------------ checks
def _check(ctx, plans, xy, scripted, p) -> Dict[int, str]:
    """{plan index: reason} of the persons that violate a scene rule in the joint simulation (later onset of a violating pair)."""
    n = len(plans)
    bad: Dict[int, str] = {}
    gap = p["gap"]
    r = 0.25
    t = ctx.dt * np.arange(xy.shape[1])
    for i in range(n):
        for j in range(i + 1, n):
            d = float(np.min(np.linalg.norm(xy[i] - xy[j], axis=1)))
            if d < 2 * r + gap - 1e-6:
                v = i if plans[i].t_on >= plans[j].t_on else j
                bad.setdefault(v, "pair gap %.2f m" % d)
        for a in scripted:
            d = float(np.min(np.linalg.norm(xy[i] - a.xy, axis=1)))
            if d < r + a.radius + gap - 1e-6:
                bad.setdefault(i, "scripted %d gap %.2f m" % (a.id, d))
    for i in range(n):
        if i in bad:
            continue
        c = np.asarray(ctx.exact_clear_fn(xy[i]), float)
        if float(c.min()) < r + 0.2 - 1e-6:
            bad[i] = "clearance %.2f m" % c.min()
            continue
        tr = Trajectory(t, xy[i])
        v = tr.velocity_samples()
        sp_ = np.linalg.norm(v, axis=1)
        if sp_.max() > p["v_cap"] + 0.05:
            bad[i] = "speed %.2f" % sp_.max()
            continue
        acc = np.linalg.norm(tr.acceleration_samples(), axis=1)
        k_on = tr.onset_index
        if k_on >= 1 and k_on - 1 < len(acc):
            acc[k_on - 1] = 0.0
        if acc.max() > 1.95:
            bad[i] = "accel %.2f" % acc.max()
            continue
        if sp_[-1] < 0.1:
            bad[i] = "standing at the scene end"
            continue
        stand = sum(b - a for a, b in standing_intervals(tr))
        if stand > p["max_stand_s"]:
            bad[i] = "stands %.1f s" % stand
            continue
        m = t <= START_WINDOW
        if float(np.min(np.linalg.norm(xy[i][m] - np.asarray(ctx.start[:2]), axis=1))) < r + ctx.r_robot + ROBOT_START_KEEP_OUT:
            bad[i] = "robot start keep-out"
    return bad


def add_crowd(ctx, agents: List[sp.Agent], n_bg: int) -> dict:
    """Add ``n_bg`` crowd persons (see the module docstring). Returns {n_persons, added, iters, why, level}; ``ctx.crowd_info`` carries the fields written to
    ``study.params`` by the driver."""
    p = PARAMS
    scripted = list(agents)
    n0 = sp.n_persons(agents)
    ctx.crowd_info = {"bg_mode": "crowd", "crowd_params": PARAM_SET, "crowd_routes": getattr(ctx, "crowd_routes", "any"), "crowd_iters": 0}
    if n_bg <= 0:
        return {"n_persons": n0, "added": 0, "iters": 0, "why": "", "level": ss.sustained_peak(sp.current_n(ctx, agents)) if n0 else 0}
    mode = getattr(ctx, "crowd_routes", "any")
    R = _Routes(ctx, mode)
    field = _Field(ctx.exact_clear_fn if not ctx.fast_clear else ctx.clear_fn, _field_bounds(ctx), p["grid_res"])
    avoid = np.vstack([a.xy[::4] for a in scripted]) if scripted else np.zeros((0, 2))
    plans: List[_Plan] = []
    k_dir = [0]
    why = ""
    iters = 0
    xy = None

    def fill():
        nonlocal why
        fails = 0
        while len(plans) < n_bg and fails < 6:
            pl = _draw_plan(ctx, R, {q.src for q in plans}, np.vstack([avoid] + [np.array([q.route[0]]) for q in plans]) if plans else avoid, k_dir[0], p)
            k_dir[0] += 1
            if pl is None:
                fails += 1
                continue
            plans.append(pl)
        if len(plans) < n_bg:
            why = "only %d of %d routes drawn (counters %s)" % (len(plans), n_bg, {k: v for k, v in ctx.stats.items() if k.startswith("crowd:")})

    for iters in range(1, p["iters"] + 1):
        fill()
        if not plans:
            break
        xy = simulate(plans, scripted, ctx.r_ped, field, ctx.duration, ctx.dt, p)
        bad = _check(ctx, plans, xy, scripted, p)
        ctx.count("crowd:iter")
        if not bad:
            break
        for q in sorted(bad, reverse=True):
            ctx.count("crowd:removed:" + bad[q].split(" ")[0])
            del plans[q]
        why = "offenders removed in iteration %d: %s" % (iters, sorted(set(bad.values()))[:3])
    else:
        iters = p["iters"]
    if plans and (xy is None or bad):                      # the last iteration removed offenders (or the loop ended on drawing failures): only verify
        while plans:
            xy = simulate(plans, scripted, ctx.r_ped, field, ctx.duration, ctx.dt, p)
            bad = _check(ctx, plans, xy, scripted, p)
            if not bad:
                break
            for q in sorted(bad, reverse=True):
                del plans[q]
    ctx.crowd_info["crowd_iters"] = iters
    if not plans:
        return {"n_persons": n0, "added": 0, "iters": iters, "why": why or "no route drawn", "level": 0}
    for pl, tr_xy in zip(plans, xy):
        t = ctx.dt * np.arange(len(tr_xy))
        tr = Trajectory(t, tr_xy)
        on = tr.onset
        dw = [[round(a, 3), round(b, 3), "yield"] for a, b in standing_intervals(tr) if a > on + 0.3]
        v = np.linalg.norm(tr.velocity_samples(), axis=1)
        meta = dict(v=round(float(pl.v0), 3), t_start=round(float(pl.t_on), 3), length_m=round(float(v.sum() * ctx.dt), 2), turns=[], dwells=dw, tags=["background", "crowd"])
        a = sp._mk_agent(ctx, {"xy": tr_xy, "t_on": float(pl.t_on), "meta": meta}, group=ctx.scene_group)
        agents.append(a)
    level = ss.sustained_peak(sp.current_n(ctx, agents))
    ctx.crowd_info.update(crowd_level=int(level), crowd_added=len(plans), crowd_yield_n=int(sum(1 for pl, x in zip(plans, xy) if standing_intervals(Trajectory(ctx.dt * np.arange(x.shape[0]), x)))))
    return {"n_persons": sp.n_persons(agents), "added": len(plans), "iters": iters, "why": why if len(plans) < n_bg else "", "level": int(level)}


def build_i6_crowd(ctx) -> "sp.Built":
    """Core builder of an I6 flow scene in crowd mode: no designed core agents, the crowd (routes 'axis') supplies all N persons."""
    return sp.Built([], [], [], {"flow_total": 0, "level_reached": 0, "candidates_tried": 0, "design_core_ids": []})
