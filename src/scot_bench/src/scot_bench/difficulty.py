"""Difficulty metrics.

survivability  Shi, Chen et al., "Evaluating Dynamic Environment Difficulty for Obstacle
               Avoidance Benchmarking", IROS 2024 (arXiv 2404.14848), Eq. (6):
                   S = (1/N) sum_i min(t_i, T_max)
               t_i = time from the initial time until an obstacle disc first overlaps a static robot
               of radius r placed at grid cell i (grid spacing d_sample). Our extension (not in the
               paper): only cells in static FREE space (distance to every static polygon >= r) are
               sampled, so N = |G_free|.
association    crossings per minute, lateral-offset distribution, occlusion durations, appearance
               similarity (our own definition of the association-difficulty axis).
"""
from dataclasses import dataclass
from typing import Dict, Optional, Sequence, Tuple, Union

import numpy as np

from . import geometry as geo
from .io_csv import GT
from .labeler import Labels

Radius = Union[float, Dict[int, float]]


@dataclass
class SurvivabilityResult:
    S: float                  # mean of min(t_i, T_max) [s]
    t_max: float
    n_cells: int              # sampled cells (free space)
    n_grid: int               # all grid cells before the free-space filter
    times: np.ndarray         # min(t_i, T_max) per sampled cell
    points: np.ndarray        # sampled cell centres

    @property
    def S_norm(self) -> float:
        return self.S / self.t_max

    @property
    def difficulty_0_10(self) -> float:
        """Paper's normalisation for 'larger = easier' metrics: D' = 10 - 10*S/T_max."""
        return 10.0 * (1.0 - self.S / self.t_max)


def _radius_of(radii: Radius, i: int) -> float:
    return float(radii[i]) if isinstance(radii, dict) else float(radii)


def first_hit_times(points: np.ndarray, gt: GT, radii: Radius, robot_radius: float,
                    t_start: Optional[float] = None, max_gap: float = 1.0, chunk: Optional[int] = None) -> np.ndarray:
    """First time (absolute) at which any obstacle disc (centre moving piecewise-linearly between
    GT samples) comes within ``r_obs + robot_radius`` of each point; inf if never."""
    pts = np.asarray(points, float).reshape(-1, 2)
    best = np.full(len(pts), np.inf)
    for oid, (t, xy) in gt.items():
        if len(t) < 2:
            continue
        R = _radius_of(radii, oid) + robot_radius
        P0, P1 = xy[:-1], xy[1:]
        T0, T1 = t[:-1], t[1:]
        ok = (T1 - T0) <= max_gap
        if t_start is not None:
            ok &= T1 > t_start
        P0, P1, T0, T1 = P0[ok], P1[ok], T0[ok], T1[ok]
        if len(T0) == 0:
            continue
        D = P1 - P0
        step = chunk or max(1, int(1.5e6 // len(T0)))
        a = np.einsum("kj,kj->k", D, D)
        for lo in range(0, len(pts), step):
            g = pts[lo:lo + step]
            Q = P0[None, :, :] - g[:, None, :]                  # (n, K, 2)
            b = 2.0 * np.einsum("nkj,kj->nk", Q, D)
            c = np.einsum("nkj,nkj->nk", Q, Q) - R * R
            disc = b * b - 4.0 * a[None, :] * c
            with np.errstate(invalid="ignore", divide="ignore"):
                s = (-b - np.sqrt(np.maximum(disc, 0.0))) / (2.0 * a[None, :])
            s = np.where(c <= 0, 0.0, s)
            hit = (c <= 0) | ((disc >= 0) & (a[None, :] > 1e-18) & (s >= 0) & (s <= 1))
            th = np.where(hit, T0[None, :] + np.clip(s, 0, 1) * (T1 - T0)[None, :], np.inf)
            if t_start is not None:
                th = np.where(hit, np.maximum(th, t_start), th)
                # a hit that happened before t_start inside the segment still overlaps at t_start
            best[lo:lo + step] = np.minimum(best[lo:lo + step], th.min(axis=1))
    return best


def survivability_at(points: np.ndarray, gt: GT, radii: Radius, robot_radius: float, t_max: float,
                     t_start: Optional[float] = None, max_gap: float = 1.0) -> SurvivabilityResult:
    """Eq. (6) on explicit sample positions."""
    pts = np.asarray(points, float).reshape(-1, 2)
    if t_start is None:
        t_start = min(float(t[0]) for t, _ in gt.values()) if gt else 0.0
    th = first_hit_times(pts, gt, radii, robot_radius, t_start, max_gap)
    ti = np.minimum(th - t_start, t_max)
    return SurvivabilityResult(S=float(ti.mean()) if len(ti) else float("nan"), t_max=float(t_max),
                               n_cells=len(pts), n_grid=len(pts), times=ti, points=pts)


def free_grid(bounds: Sequence[float], d_sample: float, polygons: Sequence[np.ndarray],
              robot_radius: float) -> Tuple[np.ndarray, int]:
    """Grid cell centres over bounds [xmin, xmax, ymin, ymax] (spacing d_sample, first cell centre
    half a spacing inside the bounds) keeping only cells farther than robot_radius from every
    polygon (and outside it). Returns (points, n_grid)."""
    xmin, xmax, ymin, ymax = [float(v) for v in bounds]
    xs = np.arange(xmin + d_sample / 2.0, xmax, d_sample)
    ys = np.arange(ymin + d_sample / 2.0, ymax, d_sample)
    X, Y = np.meshgrid(xs, ys)
    pts = np.stack([X.ravel(), Y.ravel()], axis=1)
    free = np.ones(len(pts), dtype=bool)
    for poly in polygons:
        free &= geo.points_polygon_distance(pts, geo.as_polygon(poly)) >= robot_radius
    return pts[free], len(pts)


def survivability(gt: GT, radii: Radius, robot_radius: float, bounds: Sequence[float],
                  d_sample: float = 0.5, t_max: float = 12.0, polygons: Sequence[np.ndarray] = (),
                  t_start: Optional[float] = None, max_gap: float = 1.0) -> SurvivabilityResult:
    """Survivability over free-space grid cells (see module docstring). The default T_max=12 s
    is the value in the authors' code; the paper text gives none. Report d_sample and T_max."""
    pts, n_grid = free_grid(bounds, d_sample, polygons, robot_radius)
    res = survivability_at(pts, gt, radii, robot_radius, t_max, t_start, max_gap)
    res.n_grid = n_grid
    return res


# ----------------------------------------------------------------- association difficulty
def _stats(x: Sequence[float]) -> dict:
    a = np.asarray([v for v in x if not np.isnan(v)], float)
    if len(a) == 0:
        return {"n": 0}
    return {"n": int(len(a)), "min": float(a.min()), "p10": float(np.percentile(a, 10)),
            "median": float(np.median(a)), "mean": float(a.mean()), "p90": float(np.percentile(a, 90)),
            "max": float(a.max())}


def association_difficulty(labels: Labels, ped_skin: Optional[Dict[int, str]] = None,
                           appearance_table: Optional[Dict[Tuple[str, str], float]] = None,
                           appearance_kind: str = "delta_e", similar_delta_e: float = 10.0,
                           similar_cosine: float = 0.9, duration: Optional[float] = None) -> dict:
    """Association-difficulty summary of one labelled run.

    crossings_per_min counts all events, ``..._in_fov`` those with both pedestrians in the FOV at
    the event. Appearance: ``appearance_table[(skin_a, skin_b)]`` (symmetric lookup) is a CIELAB
    delta E (kind 'delta_e', small = similar) or an embedding cosine (kind 'cosine', large =
    similar); per event the value of the pair is reported and ``n_similar_events`` counts events
    below ``similar_delta_e`` (resp. above ``similar_cosine``). Both thresholds are parameters,
    not claims about perception."""
    dur = labels.duration if duration is None else duration
    per_min = lambda n: (60.0 * n / dur) if dur > 0 else float("nan")
    ev = labels.events
    occ = [o.duration for o in labels.occlusions]
    out = {
        "duration_s": dur,
        "n_crossings": len(ev),
        "crossings_per_min": per_min(len(ev)),
        "n_crossings_in_fov": sum(1 for e in ev if e.both_in_fov),
        "crossings_per_min_in_fov": per_min(sum(1 for e in ev if e.both_in_fov)),
        "n_decision_relevant": sum(1 for e in ev if e.decision_relevant),
        "lateral_offset_m": _stats([e.lateral_offset for e in ev]),
        "crossing_angle_deg": _stats([e.angle_deg for e in ev]),
        "n_occlusions": len(occ),
        "occlusion_duration_s": _stats(occ),
        "occlusion_total_s": float(sum(occ)),
        "n_events_with_occlusion": sum(1 for e in ev if e.occluded_in_window),
    }
    if appearance_table is not None and ped_skin is not None:
        vals = []
        for e in ev:
            sa, sb = ped_skin.get(e.ped_a), ped_skin.get(e.ped_b)
            v = appearance_table.get((sa, sb), appearance_table.get((sb, sa), float("nan")))
            if sa == sb and np.isnan(v):
                v = 0.0 if appearance_kind == "delta_e" else 1.0
            vals.append(v)
        if appearance_kind == "delta_e":
            n_sim = sum(1 for v in vals if not np.isnan(v) and v < similar_delta_e)
        else:
            n_sim = sum(1 for v in vals if not np.isnan(v) and v > similar_cosine)
        out["appearance"] = {"kind": appearance_kind, "per_event": vals, "stats": _stats(vals),
                             "n_similar_events": n_sim}
    return out
