"""Offline labeler: events and intervals computed exactly from ground truth.

Inputs: GT (t,id,x,y), camera poses (t,x,y,yaw), static occluder polygons, FOV parameters.
No VLM/learned component: labels are deterministic functions of the trajectories.
"""
import math
from dataclasses import dataclass, field, asdict
from itertools import combinations
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from . import geometry as geo
from .io_csv import GT, gt_at


class FovParams(object):
    """Camera field of view: horizontal opening angle and the sensing range as AXIAL DEPTH z, the
    distance along the optical axis (what the depth camera clips and what the detector's max_dist
    limits). A point at z = 6.9 m, bearing 40 deg (Euclidean 9.0 m) is inside a camera with max_depth 7.
    ``min_range`` / ``max_range`` are the legacy names of ``min_depth`` / ``max_depth`` (same values)."""

    def __init__(self, h_fov_deg: float = 87.0, min_depth: float = 0.3, max_depth: float = 8.0, *,
                 min_range: Optional[float] = None, max_range: Optional[float] = None):
        self.h_fov_deg = float(h_fov_deg)
        self.min_depth = float(min_depth if min_range is None else min_range)
        self.max_depth = float(max_depth if max_range is None else max_range)

    min_range = property(lambda self: self.min_depth)
    max_range = property(lambda self: self.max_depth)

    def __repr__(self):
        return "FovParams(h_fov_deg=%g, min_depth=%g, max_depth=%g)" % (self.h_fov_deg, self.min_depth, self.max_depth)

    def __eq__(self, other):
        return (isinstance(other, FovParams) and (self.h_fov_deg, self.min_depth, self.max_depth)
                == (other.h_fov_deg, other.min_depth, other.max_depth))

    def __hash__(self):
        return hash((self.h_fov_deg, self.min_depth, self.max_depth))


@dataclass
class Interval:
    ped_id: int
    t0: float
    t1: float                 # exclusive end: first frame time after the last flagged frame
    by: List[str] = field(default_factory=list)  # occluders: 'poly:<id>' / 'ped:<id>'

    @property
    def duration(self) -> float:
        return self.t1 - self.t0


@dataclass
class CrossingEvent:
    ped_a: int
    ped_b: int
    t: float                  # time of closest approach
    lateral_offset: float     # [m] minimal distance
    angle_deg: float          # angle between the approach velocities (NaN if a pedestrian is ~still)
    t_separate: Optional[float]  # first time after t at which distance >= separation_dist
    point: Tuple[float, float]   # midpoint of the pair at t
    robot_dist: float = float("nan")   # robot distance to `point` at t
    robot_speed: float = float("nan")  # robot speed at t
    min_ttr: float = float("nan")      # min over the ambiguity window of dist/speed [s]
    decision_relevant: bool = False
    both_in_fov: bool = False          # both pedestrians inside the FOV at t
    occluded_in_window: bool = False   # one of the pair occluded (in FOV) during the window

    def window(self, pre: float, post_default: float) -> Tuple[float, float]:
        return (self.t - pre, self.t_separate if self.t_separate is not None else self.t + post_default)


@dataclass
class Labels:
    events: List[CrossingEvent]
    occlusions: List[Interval]
    in_fov: List[Interval]
    duration: float           # covered time span of the camera poses [s]


# ------------------------------------------------------------------ helpers
def _mask_to_intervals(t: np.ndarray, mask: np.ndarray, ped_id: int, by_sets=None) -> List[Interval]:
    out = []
    n = len(t)
    if n == 0:
        return out
    med = float(np.median(np.diff(t))) if n > 1 else 0.0
    i = 0
    while i < n:
        if not mask[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and mask[j + 1]:
            j += 1
        t1 = t[j + 1] if j + 1 < n else t[j] + med
        by = sorted(set().union(*[by_sets[k] for k in range(i, j + 1)])) if by_sets is not None else []
        out.append(Interval(ped_id, float(t[i]), float(t1), by))
        i = j + 1
    return out


def axial_depth(cam_xy, cam_yaw, pts_xy) -> np.ndarray:
    """Distance of the points along the camera's viewing direction (horizontal optical axis),
    = z in the camera optical frame for a level camera. cam_xy (2,) or (N,2), cam_yaw scalar or (N,)."""
    rel = np.asarray(pts_xy, float) - np.asarray(cam_xy, float)
    yaw = np.asarray(cam_yaw, float)
    return rel[..., 0] * np.cos(yaw) + rel[..., 1] * np.sin(yaw)


def fov_mask(cam_xy, cam_yaw, ped_xy, fov: FovParams) -> np.ndarray:
    """In the field of view: axial depth in [min_depth, max_depth] and |bearing| <= half the opening
    angle (bearing measured from the optical axis). NOT a Euclidean-range test."""
    rel = np.asarray(ped_xy, float) - np.asarray(cam_xy, float)
    yaw = np.asarray(cam_yaw, float)
    depth = rel[..., 0] * np.cos(yaw) + rel[..., 1] * np.sin(yaw)
    lateral = -rel[..., 0] * np.sin(yaw) + rel[..., 1] * np.cos(yaw)
    bearing = np.arctan2(lateral, depth)
    with np.errstate(invalid="ignore"):
        return (depth >= fov.min_depth) & (depth <= fov.max_depth) & (np.abs(bearing) <= math.radians(fov.h_fov_deg) / 2.0)


def _robot_speed(cam_t, cam_xy):
    if len(cam_t) < 2:
        return np.zeros(len(cam_t))
    v = np.gradient(cam_xy, cam_t, axis=0)
    return np.linalg.norm(v, axis=1)


def _mean_velocity(gt: GT, pid: int, t0: float, t1: float, n: int = 6):
    ts = np.linspace(t0, t1, n)
    p = gt_at(gt, pid, ts, max_gap=1e9)
    if np.isnan(p).any():
        return None
    return (p[-1] - p[0]) / (ts[-1] - ts[0])


def _angle_between(u: np.ndarray, v: np.ndarray, min_speed: float = 0.05) -> float:
    nu, nv = np.linalg.norm(u), np.linalg.norm(v)
    if nu < min_speed or nv < min_speed:
        return float("nan")
    c = float(np.clip(u @ v / (nu * nv), -1.0, 1.0))
    return math.degrees(math.acos(c))


def ped_visibility(gt: GT, cam_t: np.ndarray, cam_xy: np.ndarray, cam_yaw: np.ndarray,
                   occluders: Sequence[Tuple[str, np.ndarray]], fov: FovParams, ped_radius=0.25, occluding_ids=None):
    """Per pedestrian id: (in_fov, blocked, by) over the camera samples.

    in_fov: axial-depth + bearing test of the GT centre (False where GT is absent). blocked: the centre ray
    from the camera is cut by a static polygon or by the disc of another pedestrian (only meaningful
    where in_fov). by: per-sample set of 'poly:<id>' / 'ped:<id>' (only filled where blocked & in_fov).
    ``occluding_ids`` (optional, default None = every agent): ids of the agents that may block the ray of another one; an agent that is not in it
    (a scripted non-human agent lower than the level camera, ``PedSpec.occludes``) is still labelled itself but hides nobody.
    """
    cam_t = np.asarray(cam_t, float)
    cam_xy = np.asarray(cam_xy, float)
    cam_yaw = np.asarray(cam_yaw, float)
    rad = (lambda i: float(ped_radius[i])) if isinstance(ped_radius, dict) else (lambda i: float(ped_radius))
    ids = sorted(gt)
    pos = {i: gt_at(gt, i, cam_t, 1e9) for i in ids}
    polys = [(oid, geo.as_polygon(p)) for oid, p in occluders]
    out = {}
    for i in ids:
        valid = ~np.isnan(pos[i]).any(axis=1)
        p = np.where(valid[:, None], pos[i], 0.0)
        infov = valid & fov_mask(cam_xy, cam_yaw, p, fov)
        by = [set() for _ in cam_t]
        blocked = np.zeros(len(cam_t), dtype=bool)
        for oid, poly in polys:
            h = geo.segments_hit_polygon(cam_xy, p, poly) & infov
            blocked |= h
            for k in np.nonzero(h)[0]:
                by[k].add("poly:%s" % oid)
        for j in ids:
            if j == i or (occluding_ids is not None and j not in occluding_ids):
                continue
            pj = pos[j]
            vj = ~np.isnan(pj).any(axis=1)
            dj = geo.point_segment_distance_batch(np.where(vj[:, None], pj, 1e9), cam_xy, p)
            h = vj & infov & (dj < rad(j))
            blocked |= h
            for k in np.nonzero(h)[0]:
                by[k].add("ped:%d" % j)
        out[i] = (infov, blocked, by)
    return out


# ------------------------------------------------------------------ main entry
def find_crossing_events(gt: GT, thresh: float = 1.5, separation_dist: float = 1.5,
                         grid_dt: float = 0.05, min_event_gap: float = 1.0,
                         vel_window: Tuple[float, float] = (1.0, 0.25)) -> List[CrossingEvent]:
    """Pairs whose distance has a local minimum below ``thresh``. The angle is measured between
    the mean velocities over [t - vel_window[0], t - vel_window[1]] (approach velocities)."""
    events = []
    for a, b in combinations(sorted(gt), 2):
        ta, tb = gt[a][0], gt[b][0]
        lo, hi = max(ta[0], tb[0]), min(ta[-1], tb[-1])
        if hi - lo < 2 * grid_dt:
            continue
        t = np.arange(lo, hi + 1e-9, grid_dt)
        pa, pb = gt_at(gt, a, t, 1e9), gt_at(gt, b, t, 1e9)
        d = np.linalg.norm(pa - pb, axis=1)
        cand = [i for i in range(1, len(t) - 1) if d[i] <= d[i - 1] and d[i] < d[i + 1] and d[i] < thresh]
        keep = []
        for i in sorted(cand, key=lambda k: d[k]):  # greedy: smaller minima first
            if all(abs(t[i] - t[j]) >= min_event_gap for j in keep):
                keep.append(i)
        for i in sorted(keep):
            te = float(t[i])
            va = _mean_velocity(gt, a, max(lo, te - vel_window[0]), te - vel_window[1])
            vb = _mean_velocity(gt, b, max(lo, te - vel_window[0]), te - vel_window[1])
            ang = float("nan") if (va is None or vb is None) else _angle_between(va, vb)
            after = np.nonzero((t > te) & (d >= separation_dist))[0]
            tsep = float(t[after[0]]) if len(after) else None
            mid = (pa[i] + pb[i]) / 2.0
            events.append(CrossingEvent(a, b, te, float(d[i]), ang, tsep, (float(mid[0]), float(mid[1]))))
    events.sort(key=lambda e: e.t)
    return events


def label_run(gt: GT, cam_t: np.ndarray, cam_xy: np.ndarray, cam_yaw: np.ndarray,
              occluders: Sequence[Tuple[str, np.ndarray]], fov: FovParams, ped_radius=0.25,
              cross_thresh: float = 1.5, separation_dist: float = 1.5, plan_horizon: float = 4.0,
              ambiguity_pre: float = 1.0, ambiguity_post_default: float = 2.0, min_speed: float = 0.05,
              robot_pose: Optional[Tuple[np.ndarray, np.ndarray]] = None, occluding_ids=None) -> Labels:
    """Label one run.

    occlusion: a pedestrian that is inside the FOV (axial depth + bearing) but whose centre ray from the
    camera is blocked by a static polygon or by the disc of another pedestrian.
    decision relevance: for each event, within the ambiguity window [t - ambiguity_pre,
    t_separate] the minimum over frames of (robot distance to the crossing point) / max(robot
    speed, min_speed); the event is decision relevant when that time-to-reach is <= plan_horizon.
    ``ped_radius`` is a float or dict id->radius. The robot pose defaults to the camera pose.
    """
    cam_t = np.asarray(cam_t, float)
    cam_xy = np.asarray(cam_xy, float)
    cam_yaw = np.asarray(cam_yaw, float)
    rad = (lambda i: float(ped_radius[i])) if isinstance(ped_radius, dict) else (lambda i: float(ped_radius))
    ids = sorted(gt)
    vis = ped_visibility(gt, cam_t, cam_xy, cam_yaw, occluders, fov, ped_radius, occluding_ids)
    in_fov_iv, occl_iv = [], []
    fov_flag = {}
    occ_flag = {}
    for i in ids:
        infov, blocked, by = vis[i]
        fov_flag[i] = infov
        occ_flag[i] = infov & blocked
        in_fov_iv += _mask_to_intervals(cam_t, infov, i)
        occl_iv += _mask_to_intervals(cam_t, occ_flag[i], i, by)

    events = find_crossing_events(gt, cross_thresh, separation_dist)
    rxy = cam_xy if robot_pose is None else np.asarray(robot_pose[1], float)
    rt = cam_t if robot_pose is None else np.asarray(robot_pose[0], float)
    rspeed = _robot_speed(rt, rxy)
    for e in events:
        k = int(np.argmin(np.abs(cam_t - e.t)))
        e.both_in_fov = bool(fov_flag[e.ped_a][k] and fov_flag[e.ped_b][k])
        w0, w1 = e.window(ambiguity_pre, ambiguity_post_default)
        wm = (cam_t >= w0) & (cam_t <= w1)
        e.occluded_in_window = bool((occ_flag[e.ped_a] | occ_flag[e.ped_b])[wm].any())
        px = np.array(e.point)
        rx = rxy
        k_r = int(np.argmin(np.abs(rt - e.t)))
        e.robot_dist = float(np.linalg.norm(rx[k_r] - px))
        e.robot_speed = float(rspeed[k_r])
        wr = (rt >= w0) & (rt <= w1)
        if wr.any():
            ttr = np.linalg.norm(rx[wr] - px, axis=1) / np.maximum(rspeed[wr], min_speed)
            e.min_ttr = float(ttr.min())
            e.decision_relevant = bool(e.min_ttr <= plan_horizon)
    span = float(cam_t[-1] - cam_t[0]) if len(cam_t) > 1 else 0.0
    return Labels(events=events, occlusions=occl_iv, in_fov=in_fov_iv, duration=span)


def labels_to_dict(lab: Labels) -> dict:
    return {"duration": lab.duration,
            "events": [asdict(e) for e in lab.events],
            "occlusions": [dict(asdict(i), duration=i.duration) for i in lab.occlusions],
            "in_fov": [dict(asdict(i), duration=i.duration) for i in lab.in_fov]}
