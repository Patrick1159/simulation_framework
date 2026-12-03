"""Nominal-robot scene statistics for the study scenes (scene matrix, plan scene_build_plan.md sec. 4.2-4.5, 6).

Everything here is a deterministic function of a scene (a :class:`~scot_bench.scenario.Scenario` plus the raw yaml dict for the ``design`` / ``study``
blocks): no ROS, no map needed (map walls and tall objects are the scene's ``occluders``, the generator copies them there).

NOMINAL ROBOT: straight start -> goal, at rest until ``t_lag`` (0.75 s), then ``vref`` (1.2 m/s). Its depth camera is ``CAMERA_AHEAD`` ahead of base_link.
All pedestrian scripts are designed against this robot (design time = script time, GO = 0).

* visibility: ``labeler.ped_visibility`` with the nominal camera, FOV 87 deg and axial depth 0.3-7 m (``STUDY_FOV``), static occluders only
  (``occluding_ids=set()``: pedestrians do not hide each other here, plan D11).
* density level (D11): n(t) = number of persons (``kind: person``) visible at t; level = 1-s sustained peak = max_t min_{[t, t+1 s]} n(t).
* occlusion pattern: per agent, the in-FOV samples are ``V`` (visible) or ``B`` (blocked). ``I4``: V run >= 0.5 s -> B run -> V run >= 0.5 s.
  ``I9``: the B run immediately before the first V sample (0 s when the agent is first seen already visible).
* held pose (progress-trigger compatibility): an agent that has not started to move must be invisible from every nominal camera pose with route
  progress in [0, s_limit] and lateral offset in +-lat_tol (D17), not only from the start pose.
* shift robustness (plan 4.4 constraint 3): each sync group is delayed or advanced by up to +-3 s independently; undesignated pairs must keep the
  validator's gap (``PED_GAP_MARGIN``).
"""
import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

from .labeler import FovParams, ped_visibility
from .scenario import CAMERA_AHEAD, Scenario
from .trajectory import Trajectory

STUDY_FOV = FovParams(87.0, 0.3, 7.0)
VREF = 1.2
T_LAG = 0.75
DT = 0.05
LAT_TOL = 0.5          # [m] D17
S_EXTRA = 2.0          # [m] D17: held pose checked up to progress s* + S_EXTRA
SHIFT_SET = (-3.0, -1.5, 0.0, 1.5, 3.0)


class Nominal(object):
    """The nominal robot of a study scene: a polyline route (arc length = progress s), rest until ``t_lag``, then ``vref`` along the route. The route is the
    reference path (a straight start -> goal segment, or the bent global-planner path of structure.json); the camera yaw is the route heading."""

    def __init__(self, start, goal, vref: float = VREF, t_lag: float = T_LAG, waypoints=None):
        pts = [np.asarray(start, float)[:2]] + [np.asarray(q, float)[:2] for q in (waypoints[1:-1] if waypoints is not None and len(waypoints) > 2 else [])] + [np.asarray(goal, float)[:2]]
        pts = [pts[0]] + [q for k, q in enumerate(pts[1:], 1) if np.linalg.norm(q - pts[k - 1]) > 1e-6]
        self.pts = np.array(pts)
        seg = np.diff(self.pts, axis=0)
        self.seg_len = np.linalg.norm(seg, axis=1)
        self.dirs = seg / self.seg_len[:, None]
        self.cum = np.concatenate([[0.0], np.cumsum(self.seg_len)])
        self.L = float(self.cum[-1])
        self.p0 = self.pts[0].copy()
        self.e = self.dirs[0].copy()                      # initial heading (legacy attribute)
        self.n = np.array([-self.e[1], self.e[0]])
        self.yaw = float(math.atan2(self.e[1], self.e[0]))
        self.vref, self.t_lag = float(vref), float(t_lag)
        self.t_goal = self.t_lag + self.L / self.vref

    @classmethod
    def from_scene(cls, raw: dict) -> "Nominal":
        d = raw.get("design", {}) or {}
        r = raw["robot"]
        return cls(r["start"], r["goal"], d.get("vref", VREF), d.get("t_lag", T_LAG), d.get("route"))

    def _seg(self, s):
        s = np.clip(np.asarray(s, float), 0.0, self.L)
        return s, np.clip(np.searchsorted(self.cum, s, side="right") - 1, 0, len(self.dirs) - 1)

    def point(self, s, lat: float = 0.0):
        s, k = self._seg(s)
        d = self.dirs[k]
        nrm = np.stack([-d[..., 1], d[..., 0]], -1)
        return self.pts[k] + (s - self.cum[k])[..., None] * d + lat * nrm

    def tangent(self, s):
        return self.dirs[self._seg(s)[1]]

    def normal(self, s):
        d = self.tangent(s)
        return np.stack([-d[..., 1], d[..., 0]], -1)

    def yaw_at_s(self, s):
        d = self.tangent(s)
        return np.arctan2(d[..., 1], d[..., 0])

    def s_at(self, t):
        return np.clip(self.vref * (np.asarray(t, float) - self.t_lag), 0.0, self.L)

    def t_of_s(self, s):
        return self.t_lag + np.asarray(s, float) / self.vref

    def pos(self, t):
        return self.point(self.s_at(t))

    def cam_at_s(self, s, lat: float = 0.0):
        return self.point(s, lat) + CAMERA_AHEAD * self.tangent(s)

    def cam(self, t):
        return self.cam_at_s(self.s_at(t))

    def route_points(self, ds: float = 0.1):
        return self.point(np.arange(0.0, self.L + 1e-9, ds))


def static_polys(scn: Scenario) -> List[Tuple[str, np.ndarray]]:
    return [(o.id, np.asarray(o.polygon, float)) for o in scn.occluders]


def trajs_of(scn: Scenario) -> Dict[int, Trajectory]:
    from .trajectory import build_trajectories
    return build_trajectories(scn, with_pre_roll=True)


# ------------------------------------------------------------------------------------------------ visibility
def time_grid(nom: Nominal, t_end: Optional[float] = None, dt: float = DT) -> np.ndarray:
    t_end = nom.t_goal if t_end is None else t_end
    return np.arange(0.0, t_end + 1e-9, dt)


def nominal_visibility(trajs: Dict[int, Trajectory], nom: Nominal, polys, fov: FovParams = STUDY_FOV, t: Optional[np.ndarray] = None,
                       ids: Optional[Iterable[int]] = None, occluding_ids="static"):
    """(t, {id: (in_fov, blocked)}) over the nominal run [0, t_goal]. ``blocked`` is only meaningful where in_fov. Default: static occluders only
    (``occluding_ids="static"`` = no agent hides another); ``None`` = every agent in ``trajs`` also hides the others (person-aware), or a set of ids."""
    t = time_grid(nom) if t is None else t
    ids = sorted(trajs) if ids is None else list(ids)
    gt = {i: (trajs[i].t, trajs[i].xy) for i in ids}
    cam = nom.cam(t)
    yaw = nom.yaw_at_s(nom.s_at(t))
    vis = ped_visibility(gt, t, cam, yaw, polys, fov, 0.25, occluding_ids=set() if isinstance(occluding_ids, str) else occluding_ids)
    return t, {i: (v[0], v[1]) for i, v in vis.items()}


def person_occlusion(trajs: Dict[int, Trajectory], nom: Nominal, polys, ids: Optional[Iterable[int]] = None, radius=0.25, fov: FovParams = STUDY_FOV,
                     t: Optional[np.ndarray] = None, min_run: float = 0.2, dt: float = DT, occluding_ids: Optional[Iterable[int]] = None) -> Dict[int, List[dict]]:
    """Person-aware occlusion on the nominal path (plan M-D): per agent in ``ids`` the runs of consecutive samples in which it is in the nominal FOV, blocked, and
    at least one blocker is another agent (``ped:<id>`` in the labeler's ``by`` set). ``occluding_ids=None``: every agent in ``trajs`` hides the others (as the
    run-time labeler does); static polygons also count as blockers of the same samples, but a run needs a person among them.
    Returns {id: [{t0, t1, dur, by}]} with runs >= ``min_run`` s, ``by`` = ids of the persons that block during the run (sorted)."""
    t = time_grid(nom) if t is None else t
    ids = sorted(trajs) if ids is None else list(ids)
    gt = {i: (trajs[i].t, trajs[i].xy) for i in trajs}
    cam = nom.cam(t)
    yaw = nom.yaw_at_s(nom.s_at(t))
    vis = ped_visibility(gt, t, cam, yaw, polys, fov, radius, occluding_ids=None if occluding_ids is None else set(occluding_ids))
    out: Dict[int, List[dict]] = {}
    for i in ids:
        infov, blocked, by = vis[i]
        pp = infov & blocked & np.array([any(b.startswith("ped:") for b in x) for x in by], bool)
        rs = []
        for (a, b) in runs(pp):
            dur = (b - a) * dt
            if dur >= min_run - 1e-9:
                blk = sorted({int(q.split(":")[1]) for k in range(a, b) for q in by[k] if q.startswith("ped:")})
                rs.append({"t0": float(t[a]), "t1": float(t[b - 1] + dt), "dur": float(dur), "by": blk})
        out[i] = rs
    return out


def visible_mask(vis_i) -> np.ndarray:
    return vis_i[0] & ~vis_i[1]


def view_count(vis: dict, person_ids: Iterable[int]) -> np.ndarray:
    ids = [i for i in person_ids if i in vis]
    if not ids:
        return np.zeros(0, int)
    return np.sum([visible_mask(vis[i]) for i in ids], axis=0).astype(int)


def sustained_peak(n: np.ndarray, dt: float = DT, window: float = 1.0) -> int:
    """max_t min over [t, t + window] of n (D11); windows that do not fit are not used (0 if the series is shorter than a window)."""
    w = int(round(window / dt)) + 1
    if len(n) < w:
        return 0
    from numpy.lib.stride_tricks import sliding_window_view
    return int(np.max(np.min(sliding_window_view(n, w), axis=1)))


def density_level(trajs, scn: Scenario, nom: Nominal, polys=None, fov: FovParams = STUDY_FOV, person_occlusion: bool = False) -> dict:
    """Nominal in-view person count series and its 1-s sustained peak. ``person_occlusion=True``: a person hidden behind another agent is not in view
    (every agent of the scene hides the others); default False = static occluders only (the D11 definition)."""
    polys = static_polys(scn) if polys is None else polys
    pids = [p.id for p in scn.pedestrians if p.is_person]
    if person_occlusion:
        t, vis = nominal_visibility({i: trajs[i] for i in trajs}, nom, polys, fov, ids=pids, occluding_ids=None)
    else:
        t, vis = nominal_visibility(trajs, nom, polys, fov, ids=pids)
    n = view_count(vis, pids)
    return {"level": sustained_peak(n) if len(n) else 0, "max": int(n.max()) if len(n) else 0, "n": n, "t": t}


def runs(mask: np.ndarray) -> List[Tuple[int, int]]:
    """[(i0, i1)) of the True runs."""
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


def occlusion_runs(vis_i, t: np.ndarray, vis_min: float = 0.5, dt: float = DT, pre_min: Optional[float] = None) -> List[dict]:
    """Blocked-in-FOV runs of one agent with the visible run directly before / after: [{t0, t1, dur, pre_s, post_s}]. A run is a candidate I4 pattern
    when pre_s >= vis_min and post_s >= vis_min (``pre_min``: a longer visible run before the block, e.g. 1.0 s for I4 long; default = vis_min)."""
    pre_min = vis_min if pre_min is None else pre_min
    infov, blocked = vis_i
    B = infov & blocked
    V = infov & ~blocked
    out = []
    for (a, b) in runs(B):
        pre = 0
        k = a - 1
        while k >= 0 and V[k]:
            pre += 1
            k -= 1
        post = 0
        k = b
        while k < len(V) and V[k]:
            post += 1
            k += 1
        out.append({"t0": float(t[a]), "t1": float(t[b - 1] + dt), "dur": float((b - a) * dt), "pre_s": pre * dt, "post_s": post * dt,
                    "pattern": bool(pre * dt >= pre_min - 1e-9 and post * dt >= vis_min - 1e-9)})
    return out


def i4_pattern(vis_i, t, vis_min: float = 0.5, pre_min: Optional[float] = None):
    """The first occlusion run of the visible -> blocked -> visible pattern, or None. ``pre_min`` (default ``vis_min``): minimum visible run before the block."""
    for r in occlusion_runs(vis_i, t, vis_min, pre_min=pre_min):
        if r["pattern"]:
            return r
    return None


def emergence(vis_i, t, nom: Nominal, xy_i: np.ndarray, dt: float = DT) -> Optional[dict]:
    """I9: first visible sample of the agent and the blocked-in-FOV time directly before it (0 if none). None if it is never visible."""
    V = vis_i[0] & ~vis_i[1]
    B = vis_i[0] & vis_i[1]
    k = np.nonzero(V)[0]
    if len(k) == 0:
        return None
    k0 = int(k[0])
    j = k0 - 1
    nb = 0
    while j >= 0 and B[j]:
        nb += 1
        j -= 1
    cam = nom.cam(t[k0:k0 + 1])[0]
    return {"t_emerge": float(t[k0]), "blocked_s": nb * dt, "t_blocked_start": float(t[k0] - nb * dt), "distance_m": float(np.linalg.norm(xy_i[k0] - cam)),
            "robot_progress_m": float(nom.s_at(t[k0]))}


def closest_to_robot(tr: Trajectory, nom: Nominal) -> dict:
    """Closest approach of an agent to the nominal robot base over [0, t_goal]: {t, dist}."""
    t = time_grid(nom)
    d = np.linalg.norm(tr.pos(t) - nom.pos(t), axis=1)
    k = int(np.argmin(d))
    return {"t": float(t[k]), "dist": float(d[k])}


def pair_closest(a: Trajectory, b: Trajectory) -> dict:
    d = np.linalg.norm(a.xy - b.xy, axis=1)
    k = int(np.argmin(d))
    return {"t": float(a.t[k]), "dist": float(d[k])}


# ------------------------------------------------------------------------------------------------ held pose
def held_poses(nom: Nominal, s_limit: float, lat_tol: float = LAT_TOL, ds: float = 0.25):
    s = np.arange(0.0, min(s_limit, nom.L) + 1e-9, ds)
    cams, yaws = [], []
    for lat in (-lat_tol, 0.0, lat_tol):
        cams.append(nom.cam_at_s(s, lat))
    cam = np.concatenate(cams)
    return cam, np.tile(nom.yaw_at_s(s), 3)


def held_visible(xy, radius: float, nom: Nominal, polys, s_limit: float, fov: FovParams = STUDY_FOV, lat_tol: float = LAT_TOL) -> bool:
    """True if the disc at ``xy`` is visible from ANY nominal camera pose with progress in [0, s_limit] (lateral +-lat_tol). The disc is probed at its
    centre and 8 points of its circumference (visible if any probe is)."""
    cam, yaw = held_poses(nom, s_limit, lat_tol)
    xy = np.asarray(xy, float)
    ang = np.linspace(0.0, 2 * math.pi, 8, endpoint=False)
    probes = [xy] + [xy + radius * np.array([math.cos(a), math.sin(a)]) for a in ang]
    gt = {i: (np.array([0.0, 1.0]), np.stack([q, q])) for i, q in enumerate(probes)}
    t = np.arange(len(cam), dtype=float)
    vis = ped_visibility(gt, t, cam, yaw, polys, fov, 0.25, occluding_ids=set())
    return any(bool(np.any(v[0] & ~v[1])) for v in vis.values())


def group_trigger(s_on_min: float, vref: float = VREF, t_lag: float = T_LAG) -> Tuple[float, float]:
    """(s*, tau*) of a sync group whose earliest member starts to move when the NOMINAL robot has progressed ``s_on_min`` m: the trigger fires 1 m before
    that (>= 0.5 m: the robot's progress must be positive to be a trigger), tau* = t_lag + s*/vref (vref, t_lag of the NOMINAL robot of the scene)."""
    s = max(0.5, math.floor((s_on_min - 1.0) / 0.25) * 0.25)
    return s, t_lag + s / vref


def s_on_of(t_on: float, vref: float = VREF, t_lag: float = T_LAG) -> float:
    return max(0.0, vref * (t_on - t_lag))


def onset_hold_ok(xy_hold, radius, t_on, nom: Nominal, polys, s_star: Optional[float] = None, fov: FovParams = STUDY_FOV) -> Tuple[bool, float]:
    """Is an agent held at ``xy_hold`` until script time ``t_on`` invisible for every nominal pose up to progress max(s* + S_EXTRA, s_on + 1)?
    Also requires t_on >= tau*(0.5 m) so that a trigger can precede the onset. Returns (ok, s_star)."""
    if t_on < nom.t_lag + 0.5 / nom.vref - 1e-9:
        return False, 0.0
    s_on = s_on_of(t_on, nom.vref, nom.t_lag)
    if s_star is None:
        s_star = group_trigger(s_on, nom.vref, nom.t_lag)[0]
    lim = max(s_star + S_EXTRA, s_on + 1.0)
    return (not held_visible(xy_hold, radius, nom, polys, lim, fov)), s_star


# ------------------------------------------------------------------------------------------------ shifts
def shifted(tr: Trajectory, delta: float) -> Trajectory:
    """The trajectory started ``delta`` s later (delta < 0: earlier): pos'(t) = pos(t - delta); held at the first sample before it starts, continued along
    the last velocity after the end."""
    return Trajectory(tr.t, tr.pos_ext(tr.t - delta))


def shift_robust(trajs: Dict[int, Trajectory], groups: Dict[int, str], radius: Dict[int, float], tau_star: Dict[str, float],
                 designated: Iterable[frozenset], gap_margin: float, n_draws: int = 20, rng: Optional[np.random.Generator] = None,
                 shift_set: Iterable[float] = SHIFT_SET) -> dict:
    """Independent per-group shifts from SHIFT_SET (a group cannot be shifted earlier than its tau*: the trigger cannot fire before GO). Returns
    {ok, worst_gap, n_draws, bad: [...]}: ``worst_gap`` is the smallest disc-boundary gap between undesignated pairs of DIFFERENT groups over all draws."""
    rng = np.random.default_rng(12345) if rng is None else rng
    des = set(designated)
    gs = sorted(set(groups.values()))
    ids = sorted(trajs)
    pairs = [(a, b) for k, a in enumerate(ids) for b in ids[k + 1:] if groups[a] != groups[b] and frozenset((a, b)) not in des]
    worst, bad = np.inf, []
    draws = [{g: 0.0 for g in gs}]
    for _ in range(n_draws):
        draws.append({g: float(rng.choice([s for s in shift_set if s >= -tau_star.get(g, 3.0) - 1e-9])) for g in gs})
    cache = {}
    for dr in draws:
        sh = {}
        for i in ids:
            key = (i, dr[groups[i]])
            if key not in cache:
                cache[key] = shifted(trajs[i], dr[groups[i]]).xy
            sh[i] = cache[key]
        for a, b in pairs:
            d = float(np.min(np.linalg.norm(sh[a] - sh[b], axis=1)) - radius[a] - radius[b])
            if d < worst:
                worst = d
            if d < gap_margin - 1e-9:
                bad.append({"ids": [a, b], "gap": d, "shifts": {g: dr[g] for g in (groups[a], groups[b])}})
    return {"ok": not bad, "worst_gap": float(worst) if np.isfinite(worst) else None, "n_draws": len(draws) - 1, "bad": bad[:5]}


# ------------------------------------------------------------------------------------------------ coast times of the front ends and the occlusion bands
# Source of every number (plan decision 5, coordinator 2026-11-21: bands derived from the front ends' coast / deletion times):
#  DODT  0 s:  unmatched histories are dropped in the same frame (.planning/2026-11-06-n1-impl/baseline_failrate/ports/port_dodt.py:44-46, the port of
#              trackingCB l.635-640 / boxAssociation; the C++ source itself is not on the laptop).
#  FAPP  deletion when age - update_num > 20 (port_fapp.py:147, :277; PORT NOTES N6 :84-90). ``age`` grows by one per DETECTION of the frame for every
#              tracker, so an unmatched tracker dies after 21 / n_det frames: n_det = 1 gives 21 frames = 1.4 s at the 15 Hz detector rate (port_dodt.py:57),
#              n_det = 3 gives 7 frames = 0.47 s; in frames without detection nothing ages (never deleted).
#  SCOT-v2 a track is deleted when its existence r < r_min = 0.05 or its larger position std > sigma_pos_max = 3.0 m (DOA/src/umap/config/scot_tracker.yaml:25-26,
#              track_store.h:375). Under occlusion the miss update uses p_d_occluded = 0.05 (scot_tracker.yaml:103) and r decays by p_survive^dt (0.98 /s,
#              :21; track_store.h:578, :1057-1060); the position std grows with sigma_a = 0.15 (:7). Own numerical integration (not a measurement; assumed frame
#              rates 15 / 30 Hz, initial r 0.8-0.99, initial velocity std 0.1-0.3 m/s): r < r_min after 2.8-7.9 s, std > 3 m after 7.8-10.2 s, so the
#              coast time is 2.8-7.9 s. Ambiguity episodes (t_episode_max 5 s, scot_tracker.yaml:52) can protect a track for longer: unmodelled.
COAST_S = {"dodt": 0.0, "fapp_n1": 1.4, "fapp_n3": 0.47, "scot_min": 2.8, "scot_max": 7.9}
T_MIN_OCC = 0.4        # [s] shortest occlusion that the 0.5 s visible-run pattern and the 15 Hz detectors can resolve (6 frames)


def occlusion_bands(coast: Optional[dict] = None, t_min: float = T_MIN_OCC) -> Dict[str, Tuple[float, float]]:
    """Level bands [s) derived from the coast times: short = shorter than every non-zero coast (only DODT forgets the track), medium = longer than FAPP's
    longest coast and shorter than SCOT's shortest (FAPP forgets, SCOT keeps), long = longer than every coast (all forget). The 2.8-7.9 s zone, where
    SCOT's outcome depends on frame rate and prior, belongs to no level. ``long`` has no upper bound inside the scene (capped at 12 s)."""
    c = dict(COAST_S if coast is None else coast)
    return {"short": (t_min, c["fapp_n1"]), "medium": (c["fapp_n1"], c["scot_min"]), "long": (c["scot_max"], 12.0)}
