"""Smooth pedestrian paths and speed programs (motion library, task 2 of spec_motion_library.md).

A pedestrian = ROUTE (polyline on free space) x SPEED PROGRAM x SCHEDULE (start time). This module turns a polyline into a C1 path (arcs at turns)
and a speed program (accelerate / cruise / turn-slow / decelerate / dwell) with cubic (smoothstep) speed transitions, and samples both on the scene
time grid. Everything is analytic up to the 1 cm arc-length resolution of the path.

CONVENTIONS (marginal parameters: nobody publishes them, see lit/ped_motion_primitives_survey.md sec. 3.2 and 4; no tuning):
  * cruise speed: given by the caller, U(1.0, 1.4) m/s (survey: Brown 2021 preferred speed 1.35 m/s, ETH mean 1.38 m/s).
  * turn arcs: radius R = min(R_MAX, largest radius that fits the adjacent segments), only if R >= R_MIN = 1 m (survey P2: Brown 2021, radii 1-4 m
    tested, "never using sharp turns"); R_MAX = 2 m is a design choice (inside the 1-4 m range). A corner that does not fit is turned IN PLACE:
    the pedestrian stops, rotates at 1.46 rad/s (Brown 2021 steady turning rate) and walks on (dwell = angle / 1.46 s).
  * turn slowdown (survey: "v(R) only qualitative; set a conservative cap"): on an arc the speed is capped at sqrt(A_LAT * R) with A_LAT = 1.0 m/s^2,
    i.e. half of the scene acceleration limit ``Limits.a_max`` = 2.0 m/s^2 (the other half stays for tangential acceleration). R = 1 m -> 1.0 m/s,
    R = 2 m -> 1.41 m/s: speed rises with the radius as in Brown's circle data (qualitative). Design choice, own limit.
  * speed transitions: smoothstep (cubic, zero gradient at both ends; survey P4: OpenSCENARIO DynamicsShape cubic) between speeds, duration
    T = 1.5 |dv| / A_TAN with A_TAN = 1.0 m/s^2 (= a_max / 2, so that the peak acceleration of a ramp is A_TAN and the total, tangential +
    centripetal, stays below a_max). A smoothstep ramp va -> vb covers the distance T (va + vb) / 2 = 0.75 |vb^2 - va^2| / A_TAN.
  * dwell durations are chosen by the primitives (motion_library), not here.
"""
import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

A_TAN = 1.0       # [m/s^2] peak tangential acceleration of a speed ramp
A_LAT = 1.0       # [m/s^2] centripetal acceleration cap on arcs
R_MIN = 1.0       # [m] smallest arc radius (else turn in place)
R_MAX = 2.0       # [m] preferred arc radius
OMEGA = 1.46      # [rad/s] in-place turning rate
DS = 0.01         # [m] arc-length resolution of the sampled path
CLEAR_MIN = 0.30  # [m] arc clearance floor (pedestrian radius 0.25 + 0.05)


class PathInfeasible(ValueError):
    """The route cannot be smoothed under the given rules (arc leaves free space / needs an in-place turn that is not allowed)."""


class RouteTooShort(ValueError):
    """The route is finished before the requested end time (the pedestrian would stop)."""


@dataclass
class SmoothPath:
    s: np.ndarray                 # arc length of the samples (M,)
    xy: np.ndarray                # (M, 2)
    pieces: List[Tuple[float, float, float]]   # (s0, s1, speed cap): lines (cap inf) and arcs
    stops: Dict[float, Tuple[float, str]]      # s of a stop -> (dwell [s], kind: 'dwell' | 'turn' | 'reverse')
    turns: List[dict]             # {s, angle_deg, R (0 = in place), inplace}
    node_s: List[float]           # arc length of every route point (arcs cut the corners: nearest sample)
    length: float = 0.0

    def point_at(self, s):
        s = np.asarray(s, float)
        return np.stack([np.interp(s, self.s, self.xy[:, 0]), np.interp(s, self.s, self.xy[:, 1])], axis=-1)


def _ang(u, v):
    return math.atan2(u[0] * v[1] - u[1] * v[0], float(np.dot(u, v)))


def _line(a, b):
    L = float(np.linalg.norm(b - a))
    n = max(1, int(round(L / DS)))
    t = np.linspace(0.0, 1.0, n + 1)[:, None]
    return a[None, :] + t * (b - a)[None, :], L


def _arc(p_start, u_in, R, phi):
    """Arc from p_start with the heading u_in, signed angle phi (left positive), radius R."""
    sg = 1.0 if phi >= 0 else -1.0
    nrm = np.array([-u_in[1], u_in[0]]) * sg
    c = p_start + R * nrm
    a0 = math.atan2(p_start[1] - c[1], p_start[0] - c[0])
    L = R * abs(phi)
    n = max(2, int(round(L / DS)))
    a = a0 + sg * np.linspace(0.0, abs(phi), n + 1)
    return np.stack([c[0] + R * np.cos(a), c[1] + R * np.sin(a)], 1), L


def build_path(points, dwell: Optional[Dict[int, float]] = None, allow_inplace: bool = True,
               clear_fn: Optional[Callable] = None, clear_min: float = CLEAR_MIN, r_pref: float = R_MAX,
               reverse_nodes: Optional[set] = None, r_min: float = R_MIN) -> SmoothPath:
    """Route polyline -> C1 path. ``dwell``: {route point index: seconds} the pedestrian stands at that point (stop-and-go, hesitation,
    conversation); a stop at a corner turns in place (dwell + angle / OMEGA). ``reverse_nodes``: indices of deliberate reversals (kind 'reverse').
    ``r_min``: smallest arc radius (default R_MIN = 1 m; a corner whose arc would be tighter is turned in place). ``allow_inplace=False``: a corner that needs an in-place turn raises :class:`PathInfeasible`. ``clear_fn(pts) -> clearance``: arcs
    that come closer than ``clear_min`` to static geometry are replaced by in-place turns (or raise)."""
    P = [np.asarray(p, float) for p in np.asarray(points, float).reshape(-1, 2)]
    # drop duplicates (keep the index map for dwell / reverse)
    keep = [0]
    for i in range(1, len(P)):
        if np.linalg.norm(P[i] - P[keep[-1]]) > 1e-6:
            keep.append(i)
    remap = {old: new for new, old in enumerate(keep)}
    for old in range(len(P)):
        remap.setdefault(old, max(k for k in range(len(keep)) if keep[k] <= old))
    P = [P[i] for i in keep]
    dw = {}
    for k, v in (dwell or {}).items():
        dw[remap[k]] = dw.get(remap[k], 0.0) + float(v)
    rev = set(remap[k] for k in (reverse_nodes or ()))
    n = len(P)
    if n < 2:
        raise PathInfeasible("route needs >= 2 distinct points")
    L = [float(np.linalg.norm(P[i + 1] - P[i])) for i in range(n - 1)]
    U = [(P[i + 1] - P[i]) / L[i] for i in range(n - 1)]
    corner = {}      # i -> dict(phi, R, trim) ; R == 0: in place
    for i in range(1, n - 1):
        phi = _ang(U[i - 1], U[i])
        if abs(phi) < math.radians(0.5):
            continue
        trim_max = 0.5 * min(L[i - 1], L[i])
        Rfit = trim_max / math.tan(abs(phi) / 2.0) if abs(phi) < math.pi - 1e-6 else 0.0
        R = min(r_pref, Rfit)
        if i in dw or i in rev or R < r_min - 1e-9:
            corner[i] = dict(phi=phi, R=0.0, trim=0.0)
        else:
            corner[i] = dict(phi=phi, R=R, trim=R * math.tan(abs(phi) / 2.0))

    def assemble(corner):
        segs_xy, pieces, stops, turns = [], [], {}, []
        s = 0.0
        cur = P[0].copy()
        node_pts = {}
        for i in range(n - 1):
            end = P[i + 1].copy()
            c_next = corner.get(i + 1)
            if c_next and c_next["R"] > 0:
                end = P[i + 1] - U[i] * c_next["trim"]
            xy, ll = _line(cur, end)
            segs_xy.append(xy)
            if ll > 1e-9:
                pieces.append((s, s + ll, math.inf))
            s += ll
            if c_next and c_next["R"] > 0:
                xy, la = _arc(end, U[i], c_next["R"], c_next["phi"])
                segs_xy.append(xy)
                pieces.append((s, s + la, math.sqrt(A_LAT * c_next["R"])))
                turns.append(dict(s=s + la / 2, angle_deg=math.degrees(abs(c_next["phi"])), R=c_next["R"], inplace=False))
                s += la
                cur = xy[-1].copy()
            else:
                cur = end
            j = i + 1
            inpl = j in corner and corner[j]["R"] == 0.0
            if inpl or j in dw:
                phi = abs(corner[j]["phi"]) if j in corner else 0.0
                d = dw.get(j, 0.0) + (phi / OMEGA if inpl else 0.0)
                kind = "reverse" if j in rev else ("dwell" if j in dw else "turn")
                if d > 1e-9 and j < n - 1:
                    stops[round(s, 6)] = (d, kind)
                if inpl:
                    turns.append(dict(s=s, angle_deg=math.degrees(phi), R=0.0, inplace=True))
            node_pts[i + 1] = s
        xy = np.concatenate([a[:-1] if k < len(segs_xy) - 1 else a for k, a in enumerate(segs_xy)])
        ds = np.linalg.norm(np.diff(xy, axis=0), axis=1)
        sa = np.concatenate([[0.0], np.cumsum(ds)])
        return xy, sa, pieces, stops, turns

    xy, sa, pieces, stops, turns = assemble(corner)
    if clear_fn is not None:
        bad = []
        for i, c in corner.items():
            if c["R"] > 0:
                seg = xy[np.linalg.norm(xy - P[i][None, :], axis=1) < c["trim"] + 0.2]
                if len(seg) and np.min(clear_fn(seg)) < clear_min:
                    bad.append(i)
        for i in bad:
            corner[i] = dict(phi=corner[i]["phi"], R=0.0, trim=0.0)
        if bad:
            xy, sa, pieces, stops, turns = assemble(corner)
        if np.min(clear_fn(xy[::10])) < clear_min:
            raise PathInfeasible("smoothed path comes closer than %.2f m to static geometry" % clear_min)
    if not allow_inplace and any(t["inplace"] for t in turns):
        raise PathInfeasible("a corner needs an in-place turn")
    node_s = []
    for p in P:
        node_s.append(float(sa[int(np.argmin(np.linalg.norm(xy - p[None, :], axis=1)))]))
    # split line pieces at stops so that every stop is a piece boundary
    out = []
    for (a, b, cap) in pieces:
        cuts = sorted(s for s in stops if a + 1e-6 < s < b - 1e-6)
        pts = [a] + cuts + [b]
        out += [(pts[k], pts[k + 1], cap) for k in range(len(pts) - 1)]
    # stop positions must equal piece boundaries
    stops2 = {}
    for s, v in stops.items():
        bs = [b for (_, b, _) in out] + [0.0]
        stops2[min(bs, key=lambda q: abs(q - s))] = v
    return SmoothPath(s=sa, xy=xy, pieces=out, stops=stops2, turns=turns, node_s=node_s, length=float(sa[-1]))


# ------------------------------------------------------------------------------------------------ speed program
def ramp_distance(va: float, vb: float, a_t: float = A_TAN) -> float:
    return 0.75 * abs(vb * vb - va * va) / a_t


@dataclass
class Program:
    ends: np.ndarray              # phase end times
    kind: List[str]               # 'ramp' | 'plateau' | 'dwell'
    par: List[tuple]              # ramp: (va, vb, T); plateau: (v,); dwell: ()
    s0: np.ndarray                # arc length at the phase start
    t0: np.ndarray
    dwells: List[Tuple[float, float, str]]     # (t_begin, t_end, kind) standing intervals
    total_time: float
    length: float

    def s_at(self, t):
        t = np.asarray(t, float)
        out = np.zeros_like(t)
        k = np.clip(np.searchsorted(self.ends, t, side="left"), 0, len(self.ends) - 1)
        for ph in np.unique(k):
            m = k == ph
            tau = np.clip(t[m] - self.t0[ph], 0.0, self.ends[ph] - self.t0[ph])
            if self.kind[ph] == "ramp":
                va, vb, T = self.par[ph]
                u = tau / T
                out[m] = self.s0[ph] + T * (va * u + (vb - va) * (u ** 3 - u ** 4 / 2.0))
            elif self.kind[ph] == "plateau":
                out[m] = self.s0[ph] + self.par[ph][0] * tau
            else:
                out[m] = self.s0[ph]
        out[t >= self.total_time] = self.length
        return out

    def time_at_s(self, s: float) -> float:
        tt = np.linspace(0.0, self.total_time, int(self.total_time / 0.005) + 2)
        ss = self.s_at(tt)
        k = int(np.searchsorted(ss, s - 1e-9, side="left"))
        if k >= len(tt):
            raise RouteTooShort("s=%.2f beyond the path" % s)
        return float(tt[k])


def speed_program(path: SmoothPath, v_cruise: float, a_t: float = A_TAN) -> Program:
    """Smoothstep speed program along ``path``: rest at the start, cruise ``v_cruise``, slow to the arc cap on arcs, stop (v = 0) for the dwell at
    every stop of the path; the end speed is the cruise speed of the last piece (the route is long enough that the pedestrian never reaches it)."""
    pcs = path.pieces
    m = len(pcs)
    caps = [min(v_cruise, c) for (_, _, c) in pcs]
    c_k = 4.0 * a_t / 3.0
    v = [0.0] * (m + 1)
    for j in range(1, m):
        v[j] = min(caps[j - 1], caps[j])
        if any(abs(pcs[j][0] - s) < 1e-6 for s in path.stops):
            v[j] = 0.0
    v[m] = caps[-1]
    Ls = [b - a for (a, b, _) in pcs]
    for j in range(1, m + 1):
        v[j] = min(v[j], math.sqrt(v[j - 1] ** 2 + c_k * Ls[j - 1]))
    for j in range(m, 0, -1):
        v[j - 1] = min(v[j - 1], math.sqrt(v[j] ** 2 + c_k * Ls[j - 1]))
    kind, par, s0, t0, ends, dwells = [], [], [], [], [], []
    t = 0.0

    def add(k, p, s_start, dur):
        nonlocal t
        kind.append(k)
        par.append(p)
        s0.append(s_start)
        t0.append(t)
        t += dur
        ends.append(t)

    for j, (a, b, _) in enumerate(pcs):
        va, vb = v[j], v[j + 1]
        L = b - a
        vp = min(caps[j], math.sqrt((c_k * L + va * va + vb * vb) / 2.0))
        vp = max(vp, va, vb)
        if vp < 1e-6:
            raise PathInfeasible("zero speed piece")
        D1, D2 = ramp_distance(va, vp, a_t), ramp_distance(vp, vb, a_t)
        Lp = max(L - D1 - D2, 0.0)
        s = a
        if vp > va + 1e-9:
            T1 = 1.5 * (vp - va) / a_t
            add("ramp", (va, vp, T1), s, T1)
            s += D1
        if Lp > 1e-9:
            add("plateau", (vp,), s, Lp / vp)
            s += Lp
        if vp > vb + 1e-9:
            T2 = 1.5 * (vp - vb) / a_t
            add("ramp", (vp, vb, T2), s, T2)
        for sb, (d, kd) in path.stops.items():
            if abs(sb - b) < 1e-6:
                dwells.append((t, t + d, kd))
                add("dwell", (), b, d)
    return Program(ends=np.array(ends), kind=kind, par=par, s0=np.array(s0), t0=np.array(t0), dwells=dwells, total_time=t, length=path.length)


# ------------------------------------------------------------------------------------------------ sampling
def sample_on_grid(path: SmoothPath, prog: Program, t_start: float, duration: float, dt: float, t_first: Optional[float] = None):
    """Positions on the grid t_k = t_first + k dt (k = 0..) up to ``duration``. The pedestrian is held at the path start until ``t_start`` (a multiple of
    dt), then follows the program. Returns (t, xy, speed). Raises :class:`RouteTooShort` if the path ends before ``duration``."""
    t_first = t_start if t_first is None else t_first
    n = int(round((duration - t_first) / dt))
    t = t_first + dt * np.arange(n + 1)
    tau = np.maximum(t - t_start, 0.0)
    if (t_start + prog.total_time) < duration - 1e-9:
        raise RouteTooShort("route done at %.1f s, scene lasts %.1f s" % (t_start + prog.total_time, duration))
    s = prog.s_at(tau)
    xy = path.point_at(s)
    sp = np.gradient(s, t)
    return t, xy, sp


def program_events(path: SmoothPath, prog: Program, t_start: float) -> dict:
    """Script-time descriptors of the path: turns (time at the turn, angle, radius or in place), dwells (standing intervals)."""
    turns = []
    for tn in path.turns:
        s_t = tn["s"]
        tt = prog.time_at_s(s_t) if s_t > 0 else 0.0
        turns.append(dict(t=round(t_start + tt, 3), angle_deg=round(tn["angle_deg"], 1), R=round(tn["R"], 2), inplace=bool(tn["inplace"])))
    dw = [[round(t_start + a, 3), round(t_start + b, 3), k] for (a, b, k) in prog.dwells]
    return {"turns": turns, "dwells": dw}
