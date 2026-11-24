"""ROS-free geometry / time / layout helpers for the closed-loop run debugger (scripts/render_run.py).

Everything here is pure numpy so it can be tested on synthetic data (tests/test_debug_geom.py).
Python 3.8 compatible.
"""
import bisect
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


# ------------------------------------------------------------------ rotations / covariance ellipses
def quat_xyzw_to_R(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_of_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def chi2_radius_2d(p: float) -> float:
    """Mahalanobis radius of the central p-probability region of a 2-D Gaussian: sqrt(chi2_2.ppf(p)).
    p = 1 - eps  ->  sqrt(-2 ln eps) (2.448 for eps = 0.05). The 1-sigma ellipse has radius 1."""
    if not 0.0 <= p < 1.0:
        raise ValueError("p must be in [0, 1)")
    return math.sqrt(-2.0 * math.log(1.0 - p))


def cov_ellipse(P2: np.ndarray, k: float = 1.0) -> Tuple[float, float, float]:
    """2x2 covariance -> (width, height, angle_deg) of the k-sigma ellipse: FULL axes (matplotlib
    Ellipse convention), width along the major axis, angle = direction of the major axis."""
    P2 = np.asarray(P2, float).reshape(2, 2)
    S = 0.5 * (P2 + P2.T)
    ev, evec = np.linalg.eigh(S)
    ev = np.clip(ev, 0.0, None)
    major = evec[:, 1]
    ang = math.degrees(math.atan2(major[1], major[0]))
    return 2.0 * k * math.sqrt(ev[1]), 2.0 * k * math.sqrt(ev[0]), ang


def ellipse_polygon(cx: float, cy: float, a: float, b: float, theta: float, n: int = 48) -> np.ndarray:
    """Closed polygon (n+1, 2) of an ellipse with SEMI-axes a (along theta, rad) and b."""
    s = np.linspace(0.0, 2.0 * math.pi, n + 1)
    c, si = math.cos(theta), math.sin(theta)
    x = a * np.cos(s)
    y = b * np.sin(s)
    return np.stack([cx + c * x - si * y, cy + si * x + c * y], axis=1)


def mixture_moments(weights: Sequence[float], xs: np.ndarray, Ps: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Moment-matched (mean, cov) of a Gaussian mixture; weights are renormalised."""
    w = np.asarray(weights, float)
    w = w / (w.sum() or 1.0)
    xs = np.asarray(xs, float)
    Ps = np.asarray(Ps, float)
    m = (w[:, None] * xs).sum(axis=0)
    d = xs - m
    P = (w[:, None, None] * (Ps + d[:, :, None] * d[:, None, :])).sum(axis=0)
    return m, P


# ------------------------------------------------------------------ pinhole projection
class Intrinsics:
    def __init__(self, fx: float, fy: float, cx: float, cy: float, width: int, height: int):
        self.fx, self.fy, self.cx, self.cy = float(fx), float(fy), float(cx), float(cy)
        self.width, self.height = int(width), int(height)

    @classmethod
    def from_camera_info(cls, msg) -> "Intrinsics":
        K = list(msg.K)
        return cls(K[0], K[4], K[2], K[5], msg.width, msg.height)

    def scaled(self, width: int, height: int) -> "Intrinsics":
        sx, sy = width / float(self.width), height / float(self.height)
        return Intrinsics(self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy, width, height)

    def fov_half_angle(self) -> float:
        return math.atan2(0.5 * self.width, self.fx)


def project_points(pts_cam: np.ndarray, K: Intrinsics, z_min: float = 0.05) -> Tuple[np.ndarray, np.ndarray]:
    """Optical-frame points (N,3) -> pixels (N,2) and a validity mask (z > z_min)."""
    P = np.asarray(pts_cam, float).reshape(-1, 3)
    z = P[:, 2]
    valid = z > z_min
    zz = np.where(valid, z, 1.0)
    uv = np.stack([K.fx * P[:, 0] / zz + K.cx, K.fy * P[:, 1] / zz + K.cy], axis=1)
    return uv, valid


def transform_points(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    P = np.asarray(pts, float).reshape(-1, 3)
    return P @ T[:3, :3].T + T[:3, 3]


def invert_T(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def column_corners(x: float, y: float, z: float, radius: float, height: float) -> np.ndarray:
    """8 corners of the upright box (side 2*radius, total height `height`, centre z) in the world frame."""
    h = 0.5 * height
    return np.array([[x + sx * radius, y + sy * radius, z + sz * h]
                     for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float)


def project_column(x: float, y: float, z: float, radius: float, height: float, T_cam_world: np.ndarray,
                   K: Intrinsics, z_min: float = 0.1) -> Optional[Tuple[float, float, float, float]]:
    """Image rectangle (x0, y0, x1, y1) of an upright box given in the world frame, clipped to the
    image; None if it is entirely behind the camera or entirely outside the image."""
    uv, ok = project_points(transform_points(T_cam_world, column_corners(x, y, z, radius, height)), K, z_min)
    if not ok.any():
        return None
    uv = uv[ok]
    x0, y0 = uv.min(axis=0)
    x1, y1 = uv.max(axis=0)
    if x1 < 0 or y1 < 0 or x0 > K.width or y0 > K.height:
        return None
    return (max(0.0, float(x0)), max(0.0, float(y0)), min(float(K.width), float(x1)), min(float(K.height), float(y1)))


# ------------------------------------------------------------------ TF tree (no ROS)
class TfTree:
    """Minimal /tf + /tf_static store. lookup(target, source, t) returns the 4x4 T with
    p_target = T @ p_source, using linear interpolation (nlerp for rotations) between samples and
    holding the first / last sample outside the recorded range."""

    def __init__(self):
        self._static: Dict[str, Tuple[str, np.ndarray]] = {}
        self._dyn: Dict[str, dict] = {}
        self._dirty = False

    def add(self, parent: str, child: str, stamp: float, trans: Sequence[float], quat_xyzw: Sequence[float],
            static: bool = False):
        parent, child = parent.lstrip("/"), child.lstrip("/")
        T = np.eye(4)
        T[:3, :3] = quat_xyzw_to_R(*quat_xyzw)
        T[:3, 3] = trans
        if static:
            self._static[child] = (parent, T)
            return
        d = self._dyn.setdefault(child, {"parent": parent, "t": [], "tr": [], "q": []})
        d["t"].append(float(stamp))
        d["tr"].append(np.asarray(trans, float))
        d["q"].append(np.asarray(quat_xyzw, float))
        self._dirty = True

    def finalize(self):
        for d in self._dyn.values():
            order = np.argsort(d["t"], kind="stable")
            d["t"] = [d["t"][i] for i in order]
            d["tr"] = [d["tr"][i] for i in order]
            d["q"] = [d["q"][i] for i in order]
        self._dirty = False

    def frames(self) -> List[str]:
        return sorted(set(self._static) | set(self._dyn) | {p for p, _ in self._static.values()}
                      | {d["parent"] for d in self._dyn.values()})

    def _parent_T(self, child: str, t: float) -> Optional[Tuple[str, np.ndarray]]:
        """(parent, T_parent_child) of a frame at time t."""
        if child in self._dyn:
            d = self._dyn[child]
            ts = d["t"]
            i = bisect.bisect_right(ts, t)
            if i == 0:
                tr, q = d["tr"][0], d["q"][0]
            elif i >= len(ts):
                tr, q = d["tr"][-1], d["q"][-1]
            else:
                a = (t - ts[i - 1]) / max(ts[i] - ts[i - 1], 1e-12)
                tr = (1 - a) * d["tr"][i - 1] + a * d["tr"][i]
                q0, q1 = d["q"][i - 1], d["q"][i]
                if float(q0 @ q1) < 0:
                    q1 = -q1
                q = (1 - a) * q0 + a * q1
            T = np.eye(4)
            T[:3, :3] = quat_xyzw_to_R(*q)
            T[:3, 3] = tr
            return d["parent"], T
        if child in self._static:
            return self._static[child]
        return None

    def lookup(self, target: str, source: str, t: float) -> Optional[np.ndarray]:
        if self._dirty:
            self.finalize()
        target, source = target.lstrip("/"), source.lstrip("/")
        up: Dict[str, np.ndarray] = {source: np.eye(4)}      # ancestor -> T_ancestor_source
        f, T = source, np.eye(4)
        for _ in range(64):
            pt = self._parent_T(f, t)
            if pt is None:
                break
            f, Tp = pt[0], pt[1]
            T = Tp @ T
            up[f] = T
        f, T = target, np.eye(4)                              # T_ancestor_target
        for _ in range(64):
            if f in up:
                return invert_T(T) @ up[f]
            pt = self._parent_T(f, t)
            if pt is None:
                return None
            f, Tp = pt[0], pt[1]
            T = Tp @ T
        return None


# ------------------------------------------------------------------ time alignment
def latest_index(times: Sequence[float], t: float, max_age: Optional[float] = None) -> Optional[int]:
    """Index of the last sample with time <= t (1 ms slack); None if none, or older than max_age."""
    if len(times) == 0:
        return None
    i = bisect.bisect_right(times, t + 1e-3) - 1
    if i < 0:
        return None
    if max_age is not None and t - times[i] > max_age:
        return None
    return i


def nearest_index(times: Sequence[float], t: float, max_dt: Optional[float] = None) -> Optional[int]:
    if len(times) == 0:
        return None
    i = bisect.bisect_left(times, t)
    cands = [j for j in (i - 1, i) if 0 <= j < len(times)]
    j = min(cands, key=lambda k: abs(times[k] - t))
    if max_dt is not None and abs(times[j] - t) > max_dt:
        return None
    return j


def select_frame_times(cam_stamps: Sequence[float], t0: float, t1: float, fps: float) -> np.ndarray:
    """Output frame times. With camera stamps: the stamps in [t0, t1] thinned greedily to at most
    `fps` (a stamp is taken when it is >= 1/fps after the previous taken one), so every video frame
    sits exactly on an image. Without a camera: a regular grid t0, t0+1/fps, ..."""
    dt = 1.0 / float(fps)
    cs = np.asarray(sorted(cam_stamps), float)
    cs = cs[(cs >= t0 - 1e-9) & (cs <= t1 + 1e-9)]
    if len(cs) == 0:
        return np.arange(t0, t1 + 1e-9, dt)
    out = [cs[0]]
    for s in cs[1:]:
        if s - out[-1] >= dt * (1.0 - 0.02) - 1e-9:
            out.append(s)
    return np.asarray(out)


def interp_series(t: np.ndarray, y: np.ndarray, tq: float) -> float:
    if len(t) == 0:
        return float("nan")
    return float(np.interp(tq, t, y))


# ------------------------------------------------------------------ association of tracks to GT
def greedy_assign(D: np.ndarray, gate: float) -> List[Tuple[int, int]]:
    """Global greedy matching on a distance matrix D (rows x cols): repeatedly take the smallest
    entry below `gate`. Returns [(row, col)]. (No scipy needed.)"""
    D = np.array(D, float)
    out = []
    if D.size == 0:
        return out
    D[~np.isfinite(D)] = np.inf
    while True:
        i, j = np.unravel_index(np.argmin(D), D.shape)
        if not np.isfinite(D[i, j]) or D[i, j] > gate:
            break
        out.append((int(i), int(j)))
        D[i, :] = np.inf
        D[:, j] = np.inf
    return out


def nees_2d(err: np.ndarray, P2: np.ndarray) -> float:
    e = np.asarray(err, float).reshape(2)
    S = np.asarray(P2, float).reshape(2, 2) + 1e-9 * np.eye(2)
    return float(e @ np.linalg.solve(S, e))


# ------------------------------------------------------------------ figure layout
PANEL_NAMES = ("rgb", "depth", "bev", "ts")


class Layout:
    def __init__(self, rects: Dict[str, Tuple[float, float, float, float]],
                 ts_rects: List[Tuple[float, float, float, float]],
                 title_rect: Tuple[float, float, float, float], footer_rect: Tuple[float, float, float, float]):
        self.rects, self.ts_rects, self.title_rect, self.footer_rect = rects, ts_rects, title_rect, footer_rect


def compute_layout(panels: Sequence[str], n_ts: int = 8, col_weights: Optional[Dict[str, float]] = None,
                   top: float = 0.045, bottom: float = 0.035, gutter: float = 0.012) -> Layout:
    """Figure-fraction rectangles (left, bottom, width, height). Columns: [rgb+depth stacked] [bev]
    [ts sub-axes stacked]; absent panels give their width to the others. Rectangles never overlap and
    stay inside [0, 1]."""
    panels = [p for p in PANEL_NAMES if p in panels]
    if not panels:
        raise ValueError("no panels selected")
    cw = {"img": 0.28, "bev": 0.44, "ts": 0.28}
    if col_weights:
        cw.update(col_weights)
    cols = []
    if "rgb" in panels or "depth" in panels:
        cols.append("img")
    if "bev" in panels:
        cols.append("bev")
    if "ts" in panels:
        cols.append("ts")
    tot = sum(cw[c] for c in cols)
    left0, right0 = gutter, 1.0 - gutter
    avail = (right0 - left0) - gutter * (len(cols) - 1)
    y0, y1 = bottom, 1.0 - top
    H = y1 - y0
    xs, x = {}, left0
    for c in cols:
        w = avail * cw[c] / tot
        xs[c] = (x, w)
        x += w + gutter
    rects: Dict[str, Tuple[float, float, float, float]] = {}
    ts_rects: List[Tuple[float, float, float, float]] = []
    if "img" in xs:
        lx, w = xs["img"]
        imgs = [p for p in ("rgb", "depth") if p in panels]
        h = (H - gutter * (len(imgs) - 1)) / len(imgs)
        for k, p in enumerate(imgs):
            rects[p] = (lx, y1 - (k + 1) * h - k * gutter, w, h)
    if "bev" in xs:
        lx, w = xs["bev"]
        rects["bev"] = (lx, y0, w, H)
    if "ts" in xs:
        lx, w = xs["ts"]
        gap = 0.006
        h = (H - gap * (n_ts - 1)) / n_ts
        for k in range(n_ts):
            ts_rects.append((lx, y1 - (k + 1) * h - k * gap, w, h))
        rects["ts"] = (lx, y0, w, H)
    return Layout(rects, ts_rects, (0.0, y1, 1.0, top), (0.0, 0.0, 1.0, bottom))


def rects_overlap(a, b, tol: float = 1e-9) -> bool:
    return not (a[0] + a[2] <= b[0] + tol or b[0] + b[2] <= a[0] + tol or
                a[1] + a[3] <= b[1] + tol or b[1] + b[3] <= a[1] + tol)


# ------------------------------------------------------------------ bird's-eye view limits
def bev_limits(bounds: Tuple[float, float, float, float], aspect: float, pad: float = 1.5,
               min_extent: float = 6.0) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    """(xmin, xmax, ymin, ymax) of the content -> axis limits with equal scale for an axes of
    pixel aspect `aspect` = width / height. Pads by `pad` metres and never goes below min_extent."""
    x0, x1, y0, y1 = bounds
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    w = max(x1 - x0 + 2 * pad, min_extent)
    h = max(y1 - y0 + 2 * pad, min_extent)
    if w / h < aspect:
        w = h * aspect
    else:
        h = w / aspect
    return (cx - 0.5 * w, cx + 0.5 * w), (cy - 0.5 * h, cy + 0.5 * h)
