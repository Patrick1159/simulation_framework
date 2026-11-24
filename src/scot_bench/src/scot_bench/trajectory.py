"""Time-parameterised pedestrian trajectories.

All trajectories are sampled on a uniform grid ``t_k = k*dt`` and interpolated linearly.
``timed`` trajectories (motion library) are stored samples. Crossing trajectories are analytic (constant velocity plus constant-deceleration turn-back);
waypoint trajectories come from an acceleration-limited velocity follower.
"""
import math
from typing import Dict, Tuple

import numpy as np

from .scenario import Scenario, ScenarioError


class Trajectory(object):
    def __init__(self, t: np.ndarray, xy: np.ndarray):
        self.t = np.asarray(t, dtype=float)
        self.xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        if len(self.t) != len(self.xy) or len(self.t) < 2:
            raise ValueError("trajectory needs >= 2 matching samples")

    def pos(self, t):
        """Position at time(s) t; held constant outside the sampled span."""
        t = np.asarray(t, dtype=float)
        x = np.interp(t, self.t, self.xy[:, 0])
        y = np.interp(t, self.t, self.xy[:, 1])
        return np.stack([x, y], axis=-1)

    def pos_ext(self, t):
        """Position at time(s) t: held at the first sample before it (a pedestrian that has not started), and
        continued along the LAST sampled velocity after the last sample (the scripted pedestrian keeps walking
        instead of freezing when the scenario horizon is over)."""
        t = np.asarray(t, dtype=float)
        p = self.pos(t)
        late = t > self.t[-1]
        if np.any(late):
            v = (self.xy[-1] - self.xy[-2]) / (self.t[-1] - self.t[-2])
            p = np.where(late[..., None], self.xy[-1] + (t - self.t[-1])[..., None] * v, p)
        return p

    def vel(self, t):
        """Exact derivative of the piecewise-linear trajectory (slope of the segment containing t): 0 while the
        pedestrian is held (before the first sample / before its onset), the last segment velocity after the end."""
        t = np.asarray(t, dtype=float)
        seg = self.velocity_samples()
        k = np.clip(np.searchsorted(self.t, t, side="right") - 1, 0, len(seg) - 1)
        v = seg[k]
        return np.where((t < self.t[0])[..., None], 0.0, v)

    @property
    def onset_index(self) -> int:
        """Index of the first sample from which the pedestrian moves (|step| > 1e-9 m); len-1 if it never moves."""
        step = np.linalg.norm(np.diff(self.xy, axis=0), axis=1)
        nz = np.nonzero(step > 1e-9)[0]
        return int(nz[0]) if len(nz) else len(self.t) - 1

    @property
    def onset(self) -> float:
        """Script time at which the pedestrian starts to move (GO-anchored clock; negative = during the pre-roll)."""
        return float(self.t[self.onset_index])

    def slice_from(self, t0: float = 0.0) -> "Trajectory":
        """The part of the trajectory at t >= t0 (first sample is the one at t0 when it lies on the grid)."""
        k = int(np.searchsorted(self.t, t0 - 1e-9))
        return Trajectory(self.t[k:], self.xy[k:])

    def velocity_samples(self) -> np.ndarray:
        """Forward-difference velocity between consecutive samples, shape (K-1, 2)."""
        return np.diff(self.xy, axis=0) / np.diff(self.t)[:, None]

    def acceleration_samples(self) -> np.ndarray:
        v = self.velocity_samples()
        return np.diff(v, axis=0) / ((self.t[2:] - self.t[:-2]) / 2.0)[:, None]


def time_grid(duration: float, dt: float, t_begin: float = 0.0) -> np.ndarray:
    """Uniform grid t_k = k*dt from the first multiple of dt >= t_begin (<= 0) to ``duration``."""
    n = int(round(duration / dt))
    n0 = int(math.ceil(-t_begin / dt - 1e-9)) if t_begin < 0 else 0
    return np.arange(-n0, n + 1) * dt


def quantise_pre_roll(pre: float, dt: float) -> float:
    """Pre-roll rounded up to a whole number of samples."""
    return float(math.ceil(pre / dt - 1e-9) * dt) if pre > 0 else 0.0


# ---------------------------------------------------------------- crossing primitive
def _unit(angle_deg: float) -> np.ndarray:
    a = math.radians(angle_deg)
    return np.array([math.cos(a), math.sin(a)])


def crossing_geometry(c: dict) -> dict:
    """Headings, anchor points and the designed event of a crossing primitive.

    Anchor points p_i are the pedestrian positions at the closest approach of the
    A_continue variant (and the turning points of B_turn_back); |p_1 - p_0| equals
    lateral_offset and p_1 - p_0 is perpendicular to the relative velocity.
    """
    s = c["speed"]
    u = [_unit(c["angle_deg"]), _unit(c["angle_deg"] + c["relative_angle_deg"])]
    w = s * (u[1] - u[0])  # relative velocity v1 - v0
    wn = float(np.linalg.norm(w))
    if wn < 1e-9:
        raise ScenarioError("crossing: pedestrians have identical velocity (relative_angle_deg = 0)")
    what = w / wn
    left = np.array([-what[1], what[0]])
    d = c["side"] * c["lateral_offset"] * left
    centre = np.asarray(c["centre"], dtype=float)
    anchors = [centre - d / 2.0, centre + d / 2.0]
    if c["variant"] == "A_continue" and not c.get("match_kinematics", False):
        t_event = c["t_cross"]
    else:
        t_event = c["t_cross"] + s / (2.0 * c["decel_limit"])
    return {"u": u, "anchors": anchors, "t_event": t_event, "lateral_offset": c["lateral_offset"]}


def _sigma_continue(t: np.ndarray, s: float, t_cross: float) -> np.ndarray:
    return s * (t - t_cross)


def _sigma_turn_back(t: np.ndarray, s: float, t_cross: float, a: float, forward: bool = False) -> np.ndarray:
    """Along-track coordinate relative to the anchor. Identical to the continue variant until
    t_a = t_cross - s/(2a); then constant deceleration a to a stop exactly at the anchor
    (at t_cross + s/(2a)), then constant acceleration a back to speed s (or onward, if
    ``forward``: the kinematically matched A variant), then constant speed."""
    sg = 1.0 if forward else -1.0
    t_a = t_cross - s / (2.0 * a)
    tau = t - t_a
    sig = np.empty_like(t)
    m0 = tau < 0
    m1 = (tau >= 0) & (tau < s / a)
    m2 = (tau >= s / a) & (tau < 2 * s / a)
    m3 = tau >= 2 * s / a
    sig[m0] = s * (t[m0] - t_cross)
    sig[m1] = -s * s / (2 * a) + s * tau[m1] - 0.5 * a * tau[m1] ** 2
    t2 = tau[m2] - s / a
    sig[m2] = sg * 0.5 * a * t2 ** 2
    t3 = tau[m3] - 2 * s / a
    sig[m3] = sg * (s * s / (2 * a) + s * t3)
    return sig


def crossing_trajectories(c: dict, duration: float, dt: float,
                          pre_roll=(0.0, 0.0)) -> Tuple[Trajectory, Trajectory]:
    """Both roles on ONE grid that starts at -max(pre_roll). Role i is held at its pre-go point
    P_i(-pre_roll_i) until -pre_roll_i, then walks its own (backwards extended) path: the path for t >= 0 is the
    same for any pre_roll."""
    g = crossing_geometry(c)
    s = c["speed"]
    pre = [quantise_pre_roll(p, dt) for p in pre_roll]
    t = time_grid(duration, dt, -max(pre))
    if c["variant"] == "B_turn_back" or c.get("match_kinematics", False):
        t_a = c["t_cross"] - s / (2.0 * c["decel_limit"])
        if t_a < 0:
            raise ScenarioError("crossing: t_cross too small for the turn-back deceleration "
                                "(need t_cross >= speed / (2 decel_limit))")
        sig = _sigma_turn_back(t, s, c["t_cross"], c["decel_limit"], forward=c["variant"] == "A_continue")
    else:
        sig = _sigma_continue(t, s, c["t_cross"])
    out = []
    for i in (0, 1):
        j = int(np.searchsorted(t, -pre[i] - 1e-9, side="right"))      # index of the onset sample t = -pre_i
        sg = sig.copy()
        sg[:j] = sig[j]                                                # held at the pre-go point before the onset
        xy = g["anchors"][i][None, :] + sg[:, None] * g["u"][i][None, :]
        out.append(Trajectory(t, xy))
    return out[0], out[1]


# ---------------------------------------------------------------- waypoints
def waypoint_trajectory(points, speed: float, duration: float, dt: float, a_max: float,
                        t_start: float = 0.0, reach_tol: float = 0.15, dwell: bool = True) -> Trajectory:
    """Acceleration-limited follower: the velocity command points to the current waypoint at
    ``speed`` (braking to rest at the last one); the velocity change per step is limited by
    ``a_max*dt``. Corners are therefore rounded and the acceleration limit holds by construction."""
    pts = np.asarray(points, dtype=float)
    if not dwell:   # keep walking along the last heading instead of braking at the final waypoint
        u = pts[-1] - pts[-2]
        u = u / max(float(np.linalg.norm(u)), 1e-9)
        pts = np.vstack([pts, pts[-1] + u * (speed * duration + 10.0)])
    t = time_grid(duration, dt)
    xy = np.empty((len(t), 2))
    p = pts[0].copy()
    v = np.zeros(2)
    i = 1
    a_brake = 0.8 * a_max
    done = False
    for k, tk in enumerate(t):
        xy[k] = p
        if done:
            continue
        if tk < t_start - 1e-9:
            continue
        target = pts[i]
        delta = target - p
        dist = float(np.linalg.norm(delta))
        last = i == len(pts) - 1
        if not last and dist < max(reach_tol, float(np.linalg.norm(v)) * dt):
            i += 1
            target = pts[i]
            delta = target - p
            dist = float(np.linalg.norm(delta))
            last = i == len(pts) - 1
        if last:
            vdes_mag = min(speed, math.sqrt(2.0 * a_brake * dist))
        else:
            vdes_mag = speed
        vdes = vdes_mag * delta / dist if dist > 1e-9 else np.zeros(2)
        dv = vdes - v
        n = float(np.linalg.norm(dv))
        lim = a_max * dt
        if n > lim:
            dv = dv * (lim / n)
        if last and dist < 0.05 and float(np.linalg.norm(v)) <= lim:
            v = np.zeros(2)  # come to rest (velocity drop within the acceleration limit)
            done = True
        else:
            v = v + dv
        p = p + v * dt
    return Trajectory(t, xy)


# ---------------------------------------------------------------- scenario level
def build_trajectories(scn: Scenario, with_pre_roll: bool = False) -> Dict[int, Trajectory]:
    """GO-anchored trajectories. Default: t = 0 is GO and the trajectories start there (the pre-go part of a
    pedestrian with ``pre_roll`` is cut off; the path for t >= 0 is the same either way). ``with_pre_roll=True``: all
    pedestrians on one grid starting at -max(pre_roll); a pedestrian is held at its first sample (the pre-go
    pose, invisible by the validator's rule) until its onset ``-pre_roll``."""
    cache = {}
    out = {}
    for ped in scn.pedestrians:
        tr = ped.trajectory
        if tr["type"] == "waypoints":
            out[ped.id] = waypoint_trajectory(tr["points"], tr["speed"], scn.duration, scn.dt,
                                              0.8 * scn.limits.a_max, tr.get("t_start", 0.0), dwell=tr.get("dwell", False))
        elif tr["type"] == "timed":
            xy = np.asarray(tr["xy"], dtype=float)
            out[ped.id] = Trajectory(tr["t0"] + tr["dt"] * np.arange(len(xy)), xy)
        else:
            name = tr["crossing"]
            if name not in cache:
                pre = [0.0, 0.0]
                for q in scn.pedestrians:
                    if q.trajectory.get("type") == "crossing" and q.trajectory["crossing"] == name:
                        pre[q.trajectory["role"]] = q.trajectory.get("pre_roll", 0.0)
                cache[name] = crossing_trajectories(scn.crossings[name], scn.duration, scn.dt, pre)
            out[ped.id] = cache[name][tr["role"]]
    if with_pre_roll:
        t0 = min(float(tr.t[0]) for tr in out.values()) if out else 0.0
        for pid, tr in list(out.items()):      # waypoint peds start at 0: extend their grid by holding the first sample
            if tr.t[0] > t0 + 1e-9:
                tt = time_grid(scn.duration, scn.dt, t0)
                out[pid] = Trajectory(tt, np.vstack([np.repeat(tr.xy[:1], len(tt) - len(tr.t), axis=0), tr.xy]))
        return out
    return {pid: tr.slice_from(0.0) for pid, tr in out.items()}


def trajectories_to_gt(trajs: Dict[int, Trajectory]):
    """Trajectories -> GT dict (id -> (t, xy)) as consumed by labeler/difficulty/evaluation."""
    return {pid: (tr.t.copy(), tr.xy.copy()) for pid, tr in trajs.items()}
