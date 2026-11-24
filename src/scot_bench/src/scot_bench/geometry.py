"""2D geometry helpers (numpy only). Polygons are (M, 2) arrays, implicitly closed."""
from typing import Sequence

import numpy as np


def as_polygon(poly: Sequence) -> np.ndarray:
    p = np.asarray(poly, dtype=float)
    if p.ndim != 2 or p.shape[1] != 2 or p.shape[0] < 3:
        raise ValueError("polygon must be an (M>=3, 2) array")
    return p


def points_in_polygon(pts: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """Even-odd rule, vectorised over points (N, 2) -> bool (N,) and over the edges."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    poly = np.asarray(poly, dtype=float)
    x, y = pts[:, 0:1], pts[:, 1:2]
    x1, y1 = poly[None, :, 0], poly[None, :, 1]
    nxt = np.roll(poly, -1, axis=0)
    x2, y2 = nxt[None, :, 0], nxt[None, :, 1]
    cond = (y1 > y) != (y2 > y)
    with np.errstate(divide="ignore", invalid="ignore"):
        xint = (x2 - x1) * (y - y1) / (y2 - y1) + x1
    return np.logical_xor.reduce(cond & (x < xint), axis=1)


def _point_segment_dist(pts: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Distance from points (N,2) to one segment a-b."""
    ab = b - a
    den = float(ab @ ab)
    if den < 1e-18:
        return np.linalg.norm(pts - a, axis=1)
    s = np.clip(((pts - a) @ ab) / den, 0.0, 1.0)
    return np.linalg.norm(pts - (a + s[:, None] * ab), axis=1)


def points_polygon_distance(pts: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """Distance from points to the polygon region (0 inside). Edges are handled in one broadcast (same arithmetic as the per-edge loop)."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    poly = np.asarray(poly, dtype=float)
    if not len(pts):
        return np.zeros(0)
    a = poly
    ab = np.roll(poly, -1, axis=0) - a                                   # (E, 2)
    den = np.einsum("ij,ij->i", ab, ab)                                   # (E,)
    px = pts[:, 0:1] - a[None, :, 0]                                      # (N, E)
    py = pts[:, 1:2] - a[None, :, 1]
    with np.errstate(divide="ignore", invalid="ignore"):
        s = (px * ab[None, :, 0] + py * ab[None, :, 1]) / den[None, :]
    s = np.minimum(np.maximum(s, 0.0), 1.0)
    s = np.where(den[None, :] < 1e-18, 0.0, s)
    dx = px - s * ab[None, :, 0]
    dy = py - s * ab[None, :, 1]
    d = np.sqrt(np.min(dx * dx + dy * dy, axis=1))
    d[points_in_polygon(pts, poly)] = 0.0
    return d


def _cross2(u: np.ndarray, v: np.ndarray) -> np.ndarray:
    return u[..., 0] * v[..., 1] - u[..., 1] * v[..., 0]


def segments_cross_segment(A: np.ndarray, B: np.ndarray, c: np.ndarray, d: np.ndarray) -> np.ndarray:
    """Proper-or-touching intersection of segments A[i]-B[i] (N,2) with one segment c-d."""
    r = B - A
    s = d - c
    rxs = _cross2(r, s[None, :])
    qp = c[None, :] - A
    with np.errstate(divide="ignore", invalid="ignore"):
        t = _cross2(qp, s[None, :]) / rxs
        u = _cross2(qp, r) / rxs
    hit = (np.abs(rxs) > 1e-14) & (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1)
    # parallel overlapping segments: treat as hit if collinear and overlapping
    par = np.abs(rxs) <= 1e-14
    if par.any():
        col = par & (np.abs(_cross2(qp, r)) <= 1e-12)
        rr = np.einsum("ij,ij->i", r, r)
        with np.errstate(divide="ignore", invalid="ignore"):
            t0 = np.einsum("ij,ij->i", qp, r) / rr
            t1 = t0 + (s @ r.T) / rr
        lo = np.minimum(t0, t1)
        hi = np.maximum(t0, t1)
        hit |= col & (hi >= 0) & (lo <= 1)
    return hit


def segments_polygon_distance(A: np.ndarray, B: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """Min distance between segments A[i]-B[i] (N,2) and the polygon region (0 if they touch)."""
    A = np.asarray(A, dtype=float).reshape(-1, 2)
    B = np.asarray(B, dtype=float).reshape(-1, 2)
    n = len(poly)
    d = np.minimum(points_polygon_distance(A, poly), points_polygon_distance(B, poly))
    hit = np.zeros(len(A), dtype=bool)
    for i in range(n):
        c, e = poly[i], poly[(i + 1) % n]
        hit |= segments_cross_segment(A, B, c, e)
        # polygon vertex c to each segment (edge-edge distance is attained at an endpoint
        # of one of the two segments when they do not cross)
        ab = B - A
        den = np.einsum("ij,ij->i", ab, ab)
        with np.errstate(divide="ignore", invalid="ignore"):
            s = np.clip(np.einsum("ij,ij->i", c[None, :] - A, ab) / den, 0.0, 1.0)
        s = np.where(den < 1e-18, 0.0, s)
        d = np.minimum(d, np.linalg.norm(c[None, :] - (A + s[:, None] * ab), axis=1))
    d[hit] = 0.0
    return d


def segments_hit_polygon(A: np.ndarray, B: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """True where segment A[i]-B[i] touches the polygon region (an endpoint inside, or a crossing of an edge). Segments whose bounding box misses the
    polygon's are skipped, so a long list of far polygons costs little."""
    A = np.asarray(A, dtype=float).reshape(-1, 2)
    B = np.asarray(B, dtype=float).reshape(-1, 2)
    poly = np.asarray(poly, dtype=float)
    hit = np.zeros(len(A), dtype=bool)
    lo, hi = poly.min(axis=0), poly.max(axis=0)
    cand = ((np.minimum(A[:, 0], B[:, 0]) <= hi[0]) & (np.maximum(A[:, 0], B[:, 0]) >= lo[0]) &
            (np.minimum(A[:, 1], B[:, 1]) <= hi[1]) & (np.maximum(A[:, 1], B[:, 1]) >= lo[1]))
    idx = np.nonzero(cand)[0]
    if not len(idx):
        return hit
    a, b = A[idx], B[idx]
    h = points_in_polygon(a, poly) | points_in_polygon(b, poly)
    n = len(poly)
    for i in range(n):
        if h.all():
            break
        h |= segments_cross_segment(a, b, poly[i], poly[(i + 1) % n])
    hit[idx] = h
    return hit


def point_segment_distance_batch(P: np.ndarray, A: np.ndarray, B: np.ndarray) -> np.ndarray:
    """Distance from points P[i] to segments A[i]-B[i]; all (N,2)."""
    ab = B - A
    den = np.einsum("ij,ij->i", ab, ab)
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.clip(np.einsum("ij,ij->i", P - A, ab) / den, 0.0, 1.0)
    s = np.where(den < 1e-18, 0.0, s)
    return np.linalg.norm(P - (A + s[:, None] * ab), axis=1)
