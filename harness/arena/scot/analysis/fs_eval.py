#!/usr/bin/env python3
"""Evaluation of the free-space evidence module (plan 2026-11-21-freespace-evidence, section 6 and 4).

    fs_eval.py --pairs pairs.tsv --gt-run <run dir of the gt corridor s11 run>
               [--ref R1:<glob> --ref R2:<glob>] --out <dir> [--diagnose]

pairs.tsv: episode_id <tab> base_run_dir (mode shadow) <tab> new_run_dir (mode on).
Outputs: <out>/fs_eval.json (all numbers) and <out>/fs_eval.md (verdict table, diagnosis, per-episode table).

Pure python3 (3.8 compatible) + numpy + csv; no pandas (not in the scot-arena image).
A run dir is the directory given on the command line (contains cmd.txt, STALE_OVERLAY, maybe fs_mode.txt); its
data live in <run>/data/*/*/run_*/ (csv/, planning_metrics.json, scot_tracker.yaml). Passing the inner run_*
directory itself also works.
"""
import argparse
import csv
import glob
import json
import math
import os
import re
import sys

import numpy as np

# ----------------------------------------------------------------------------------------------------------------
# constants fixed by plan section 6 / section 4
FOV_HALF_DEG = 43.5
DEPTH_MIN, DEPTH_MAX = 0.3, 7.0
FRAME_CAP = 0.2        # [s] cap of a frame duration
GT_TOL = 0.1           # [s] max time gap between a query and the gt sample used
NEAR_D = 0.5           # [m] "covered" / "taken by" radius
FAR_D = 1.0            # [m] "far from every GT pedestrian"
AGE_MAX = 0.2          # [s] max age of the latest /scot/tracks frame used for coverage
CAM_TOL = 0.2          # [s] max gap to the camera pose used for the FOV test
LAT_MARGIN = 0.2       # [s] criterion (c)
EPS_LIST = (0.01, 0.05, 0.1)
EPS_LOGGED = 0.05
TRACKER_DEFAULTS = {"motion_chi2": 13.82, "v_floor": 0.10, "n_on": 3, "t_on": 0.3, "t_glrt": 1.5}
REQUIRED = ("tracker.csv", "gt.csv", "camera_optical.csv")
CATS = ["C0", "C1w", "C1", "C2a", "C2b", "C2c", "C2d", "C2e", "C4", "Cn", "Cx"]
TD_COLS = ("t, track_id, status, confirmed, mover, x, y, vx, vy, existence, updated, det_id, censored, glrt_valid, "
           "glrt_n, glrt_T, glrt_speed, fs_lambda, T_comb, on_count, off_count, sig_used, sig_alt, fs_label, "
           "fs_n_vox, fs_n_free, fs_n_prior, fs_n_self, fs_n_unknown, radius, age, fs_mode, episode_id")
INF = float("inf")


# ----------------------------------------------------------------------------------------------------------------
# io helpers
def _f(c):
    try:
        return float(c)
    except (ValueError, TypeError):
        return float("nan")


def read_csv(path):
    """dict name -> float ndarray, read by header names; None if the file is missing or has no header."""
    if not os.path.isfile(path):
        return None
    with open(path, newline="") as fh:
        rd = csv.reader(fh)
        try:
            hdr = [h.strip() for h in next(rd)]
        except StopIteration:
            return None
        rows = [r for r in rd if r]
    n = len(hdr)
    if not rows:
        a = np.zeros((0, n))
    else:
        try:
            a = np.array([r[:n] for r in rows], dtype=float)
        except ValueError:
            a = np.array([[_f(c) for c in (list(r) + [""] * n)[:n]] for r in rows], dtype=float)
    return {h: a[:, i] for i, h in enumerate(hdr)}


def nrows(tab):
    return 0 if tab is None else len(next(iter(tab.values()))) if tab else 0


def col(tab, name, default=float("nan")):
    if name in tab:
        return tab[name]
    return np.full(nrows(tab), default)


def sanitize(o):
    if isinstance(o, dict):
        return {str(k): sanitize(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [sanitize(v) for v in o]
    if isinstance(o, (np.floating, float)):
        o = float(o)
        if math.isnan(o):
            return None
        if math.isinf(o):
            return "inf" if o > 0 else "-inf"
        return o
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.bool_,)):
        return bool(o)
    if isinstance(o, np.ndarray):
        return sanitize(o.tolist())
    return o


def fmt(x, nd=3):
    if x is None:
        return "-"
    if isinstance(x, str):
        return x
    if isinstance(x, (bool, np.bool_)):
        return str(bool(x))
    if isinstance(x, (int, np.integer)):
        return str(int(x))
    x = float(x)
    if math.isnan(x):
        return "-"
    if math.isinf(x):
        return "+inf" if x > 0 else "-inf"
    return ("%." + str(nd) + "f") % x


def median(v):
    v = [x for x in v if not (isinstance(x, float) and math.isnan(x))]
    return float(np.median(v)) if len(v) else float("nan")


# ----------------------------------------------------------------------------------------------------------------
class Frames(object):
    """Rows of a table grouped by identical stamp."""

    def __init__(self, t):
        t = np.asarray(t, dtype=float)
        self.order = np.argsort(t, kind="stable")
        ts = t[self.order]
        self.uniq, self.start = np.unique(ts, return_index=True)
        self.end = np.append(self.start[1:], len(ts)).astype(int)

    def __len__(self):
        return len(self.uniq)

    def latest(self, t, max_age):
        """Index of the latest frame at or before t and not older than max_age; None otherwise."""
        i = int(np.searchsorted(self.uniq, t + 1e-6, side="right")) - 1
        if i < 0 or t - self.uniq[i] > max_age + 1e-6:
            return None
        return i

    def near(self, s, tol=2e-3):
        if not len(self.uniq):
            return None
        i = int(np.searchsorted(self.uniq, s))
        best, bd = None, None
        for j in (i - 1, i):
            if 0 <= j < len(self.uniq):
                d = abs(self.uniq[j] - s)
                if d <= tol and (bd is None or d < bd):
                    best, bd = j, d
        return best

    def rows(self, i):
        return self.order[self.start[i]:self.end[i]]


class GT(object):
    def __init__(self, tab):
        ids = np.unique(tab["id"])
        self.ids, self.t, self.x, self.y = [], [], [], []
        for i in ids:
            m = tab["id"] == i
            o = np.argsort(tab["t"][m], kind="stable")
            self.ids.append(int(i))
            self.t.append(tab["t"][m][o])
            self.x.append(tab["x"][m][o])
            self.y.append(tab["y"][m][o])

    def xy_at(self, tq):
        """(X, Y) arrays (n_ids, nq); nan where the id has no sample within GT_TOL of the query time."""
        tq = np.atleast_1d(np.asarray(tq, dtype=float))
        X = np.full((len(self.ids), len(tq)), np.nan)
        Y = np.full_like(X, np.nan)
        for k in range(len(self.ids)):
            t = self.t[k]
            if not len(t):
                continue
            i = np.searchsorted(t, tq)
            lo = np.clip(i - 1, 0, len(t) - 1)
            hi = np.clip(i, 0, len(t) - 1)
            use_hi = np.abs(t[hi] - tq) < np.abs(t[lo] - tq)
            j = np.where(use_hi, hi, lo)
            ok = np.abs(t[j] - tq) <= GT_TOL + 1e-9
            X[k, ok] = self.x[k][j][ok]
            Y[k, ok] = self.y[k][j][ok]
        return X, Y

    def present(self, t):
        """list of (x, y) of the GT pedestrians present at time t."""
        X, Y = self.xy_at([t])
        return [(X[k, 0], Y[k, 0]) for k in range(len(self.ids)) if not math.isnan(X[k, 0])]


def min_dist(px, py, pts):
    if not len(pts):
        return INF
    return float(min(math.hypot(px - a, py - b) for a, b in pts))


# ----------------------------------------------------------------------------------------------------------------
class Run(object):
    """One run directory: where its data live, its metadata, lazily read csv tables."""

    def __init__(self, root, label=None):
        self.root = os.path.abspath(os.path.expanduser(root))
        self.label = label or os.path.basename(self.root.rstrip("/"))
        self.d = self._locate()
        self.metrics = {}
        self.tables = {}
        self.error = None
        if self.d is None:
            self.error = "no run data dir (data/*/*/run_*/ with csv/ or planning_metrics.json) under " + self.root
            return
        mp = os.path.join(self.d, "planning_metrics.json")
        if os.path.isfile(mp):
            try:
                with open(mp) as fh:
                    self.metrics = json.load(fh)
            except ValueError:
                self.error = "planning_metrics.json unreadable"
        self.params = self._tracker_params()

    def _locate(self):
        def ok(p):
            return os.path.isdir(os.path.join(p, "csv")) or os.path.isfile(os.path.join(p, "planning_metrics.json"))
        if ok(self.root):
            return self.root
        cands = [p for p in glob.glob(os.path.join(self.root, "data", "*", "*", "run_*")) if ok(p)]
        cands += [p for p in glob.glob(os.path.join(self.root, "run_*")) if ok(p)]
        if not cands:
            return None
        cands.sort(key=lambda p: (os.path.getmtime(p), p))
        return cands[-1]

    def _tracker_params(self):
        p = dict(TRACKER_DEFAULTS)
        fn = os.path.join(self.d, "scot_tracker.yaml")
        if os.path.isfile(fn):
            with open(fn) as fh:
                for line in fh:
                    m = re.match(r"^([A-Za-z_0-9]+):\s*([-+0-9.eE]+)\s*(#.*)?$", line.rstrip())
                    if m and m.group(1) in p:
                        p[m.group(1)] = float(m.group(2))
        return p

    def _marker(self, name):
        for base in (self.root, self.d):
            if base and os.path.isfile(os.path.join(base, name)):
                return os.path.join(base, name)
        return None

    @property
    def stale(self):
        return self._marker("STALE_OVERLAY") is not None

    def read_mode(self):
        p = self._marker("fs_mode.txt")
        if p is None:
            return None
        with open(p) as fh:
            s = fh.read().strip()
        return s.split()[0] if s else None

    @property
    def valid(self):
        return self.metrics.get("valid", None)

    def table(self, name):
        if name not in self.tables:
            self.tables[name] = read_csv(os.path.join(self.d, "csv", name)) if self.d else None
        return self.tables[name]

    def missing(self, names=REQUIRED):
        return [n for n in names if self.table(n) is None]


# ----------------------------------------------------------------------------------------------------------------
class RunData(object):
    """Frames, GT, camera and in-FOV samples of one run, plus criteria (a)-(c) statistics."""

    def __init__(self, run):
        self.run = run
        m = run.metrics
        if "t_go" not in m:
            raise ValueError("planning_metrics.json has no t_go")
        self.t_go = float(m["t_go"])
        trk = run.table("tracker.csv")
        self.tf = Frames(trk["t"])
        self.stamps = self.tf.uniq
        self.t_end = float(self.stamps[-1]) if len(self.stamps) else self.t_go
        self.dur = np.minimum(np.diff(self.stamps, append=self.stamps[-1] if len(self.stamps) else 0.0), FRAME_CAP)
        self.gt = GT(run.table("gt.csv"))
        cam = run.table("camera_optical.csv")
        o = np.argsort(cam["t"], kind="stable")
        self.cam = {k: cam[k][o] for k in ("t", "x", "y", "yaw")}
        self._build_movers(trk)
        self._build_samples()

    # published mover track-frames -------------------------------------------------------------------------------
    def _build_movers(self, trk):
        tid = col(trk, "track_id", -1)
        w = col(trk, "weight", 1.0)
        x0, x1 = col(trk, "x0"), col(trk, "x1")
        agg = {}
        for i in range(len(tid)):
            if tid[i] < 0 or math.isnan(x0[i]) or math.isnan(x1[i]):
                continue
            fi = int(np.searchsorted(self.stamps, trk["t"][i]))
            wi = 1.0 if math.isnan(w[i]) else w[i]
            a = agg.setdefault((fi, int(tid[i])), [0.0, 0.0, 0.0, 0])
            a[0] += wi * x0[i]
            a[1] += wi * x1[i]
            a[2] += wi
            a[3] += 1
        fx, fy, ft, fid = [], [], [], []
        for (fi, i), a in sorted(agg.items()):
            ft.append(fi)
            fid.append(i)
            if a[2] > 0:
                fx.append(a[0] / a[2])
                fy.append(a[1] / a[2])
            else:
                fx.append(float("nan"))
                fy.append(float("nan"))
        self.tf_idx = np.array(ft, dtype=int)
        self.tf_id = np.array(fid, dtype=int)
        self.tf_x = np.array(fx)
        self.tf_y = np.array(fy)
        self.frame_pos = [np.zeros((0, 2)) for _ in range(len(self.stamps))]
        tmp = {}
        for k in range(len(self.tf_idx)):
            tmp.setdefault(int(self.tf_idx[k]), []).append((self.tf_x[k], self.tf_y[k]))
        for fi, v in tmp.items():
            self.frame_pos[fi] = np.array(v, dtype=float)

    def in_window(self, t):
        return (t >= self.t_go - 1e-9) & (t <= self.t_end + 1e-9)

    # (a) --------------------------------------------------------------------------------------------------------
    def false_seconds(self):
        """F = sum of frame durations of published mover track-frames > FAR_D from every GT pedestrian present."""
        if not len(self.tf_idx):
            return 0.0
        st = self.stamps[self.tf_idx]
        win = self.in_window(st)
        X, Y = self.gt.xy_at(st)
        if X.shape[0]:
            d = np.hypot(X - self.tf_x[None, :], Y - self.tf_y[None, :])
            d[np.isnan(d)] = INF
            mind = d.min(axis=0)
        else:
            mind = np.full(len(st), INF)
        far = (mind > FAR_D) & win
        return float(np.sum(self.dur[self.tf_idx][far]))

    # samples ----------------------------------------------------------------------------------------------------
    def _in_fov(self, t, x, y):
        ct = self.cam["t"]
        if not len(ct):
            return np.zeros(len(t), bool)
        i = np.searchsorted(ct, t)
        lo, hi = np.clip(i - 1, 0, len(ct) - 1), np.clip(i, 0, len(ct) - 1)
        j = np.where(np.abs(ct[hi] - t) < np.abs(ct[lo] - t), hi, lo)
        ok = np.abs(ct[j] - t) <= CAM_TOL + 1e-9
        dx, dy = x - self.cam["x"][j], y - self.cam["y"][j]
        c, s = np.cos(self.cam["yaw"][j]), np.sin(self.cam["yaw"][j])
        axial = dx * c + dy * s
        lat = -dx * s + dy * c
        ang = np.degrees(np.arctan2(np.abs(lat), axial))
        return ok & (axial >= DEPTH_MIN) & (axial <= DEPTH_MAX) & (ang <= FOV_HALF_DEG)

    def _covered(self, t, x, y):
        fi = self.tf.latest(t, AGE_MAX)
        if fi is None:
            return False
        pos = self.frame_pos[fi]
        if not len(pos):
            return False
        return bool(np.min(np.hypot(pos[:, 0] - x, pos[:, 1] - y)) <= NEAR_D + 1e-9)

    def _build_samples(self):
        T, I, X, Y, W = [], [], [], [], []
        for k, pid in enumerate(self.gt.ids):
            t = self.gt.t[k]
            m = self.in_window(t)
            tt = t[m]
            if not len(tt):
                continue
            w = np.minimum(np.diff(tt, append=np.nan), 0.1)
            if len(tt) > 1:
                w[-1] = w[-2]
            else:
                w[-1] = 0.02
            T.append(tt)
            I.append(np.full(len(tt), pid))
            X.append(self.gt.x[k][m])
            Y.append(self.gt.y[k][m])
            W.append(w)
        if T:
            self.s_t, self.s_id = np.concatenate(T), np.concatenate(I)
            self.s_x, self.s_y, self.s_w = np.concatenate(X), np.concatenate(Y), np.concatenate(W)
        else:
            self.s_t = self.s_x = self.s_y = self.s_w = np.zeros(0)
            self.s_id = np.zeros(0, int)
        self.s_fov = self._in_fov(self.s_t, self.s_x, self.s_y)
        self.s_cov = np.array([self._covered(self.s_t[i], self.s_x[i], self.s_y[i]) for i in range(len(self.s_t))],
                              dtype=bool)

    # (b), (c) ---------------------------------------------------------------------------------------------------
    def coverage(self):
        n_in = int(np.sum(self.s_fov))
        n_cov = int(np.sum(self.s_fov & self.s_cov))
        return n_in, n_cov

    def latencies(self):
        """pid -> dict(t0, lat, run1s): latency of the first covered sample at or after the first in-FOV sample."""
        out = {}
        for pid in self.gt.ids:
            m = np.where(self.s_id == pid)[0]
            if not len(m):
                continue
            fov = self.s_fov[m]
            if not fov.any():
                continue
            i0 = int(np.argmax(fov))
            t = self.s_t[m]
            t0 = float(t[i0])
            cov = np.where(self.s_cov[m][i0:])[0]
            lat = float(t[i0 + cov[0]] - t0) if len(cov) else INF
            j = i0
            while j + 1 < len(m) and fov[j + 1] and t[j + 1] - t[j] <= 0.1 + 1e-9:
                j += 1
            out[pid] = {"t0": t0, "lat": lat, "run1s": bool(t[j] - t0 >= 1.0 - 1e-9)}
        return out

    def summary(self):
        n_in, n_cov = self.coverage()
        return {"F": self.false_seconds(), "n_in_fov": n_in, "n_covered": n_cov, "lat": self.latencies(),
                "t_go": self.t_go, "t_end": self.t_end}


# ----------------------------------------------------------------------------------------------------------------
def pool(summaries):
    """summaries: episode -> RunData.summary(). Pooled statistics of criteria (a)-(c)."""
    F = sum(s["F"] for s in summaries.values())
    n_in = sum(s["n_in_fov"] for s in summaries.values())
    n_cov = sum(s["n_covered"] for s in summaries.values())
    lat = {}
    for ep, s in summaries.items():
        for pid, v in s["lat"].items():
            lat[(ep, pid)] = v
    lats = [v["lat"] for v in lat.values()]
    lats1 = [v["lat"] for v in lat.values() if v["run1s"]]
    return {"F": F, "n_in_fov": n_in, "n_covered": n_cov, "C": (n_cov / n_in) if n_in else float("nan"),
            "lat": lat, "lat_median": median(lats) if lats else float("nan"), "n_peds": len(lats),
            "lat_median_run1s": median(lats1) if lats1 else float("nan"), "n_peds_run1s": len(lats1)}


def verdict_a(Fb, Fn):
    if Fb <= 0:
        return "inconclusive", float("nan")
    red = (Fb - Fn) / Fb
    return ("met" if red >= 0.80 - 1e-12 else "not met"), red


def verdict_b(Cb, Cn, walls_cause):
    if math.isnan(Cb) or math.isnan(Cn):
        return "inconclusive"
    if walls_cause is True:
        return "met" if Cn > Cb + 1e-12 else "not met"
    return "met" if Cn >= Cb - 1e-12 else "not met"


def verdict_c(mb, mn):
    if math.isnan(mb) or math.isnan(mn) or (math.isinf(mb) and math.isinf(mn)):
        return "inconclusive"
    return "met" if mn <= mb + LAT_MARGIN + 1e-12 else "not met"


def paired_latency_median(pb, pn):
    both = [(pb["lat"][k]["lat"], pn["lat"][k]["lat"]) for k in pb["lat"]
            if k in pn["lat"] and math.isfinite(pb["lat"][k]["lat"]) and math.isfinite(pn["lat"][k]["lat"])]
    if not both:
        return float("nan"), float("nan"), 0
    return float(np.median([b for b, _ in both])), float(np.median([n for _, n in both])), len(both)


# ----------------------------------------------------------------------------------------------------------------
# diagnosis (plan section 4), shadow runs
class Diag(object):
    def __init__(self, rd, params):
        self.rd, self.p = rd, params
        run = rd.run
        self.det = run.table("detections.csv")
        self.td = run.table("tracks_debug.csv")
        self.slots = run.table("slots.csv")
        self.lethal = run.table("static_lethal.csv")
        self.notes = []
        for name, tab in (("detections.csv", self.det), ("tracks_debug.csv", self.td), ("slots.csv", self.slots),
                          ("static_lethal.csv", self.lethal)):
            if tab is None:
                self.notes.append(name + " missing")
        self.detF = Frames(self.det["t"]) if self.det else None
        self.tdF = Frames(self.td["t"]) if self.td else None
        self.slF = Frames(self.slots["t"]) if self.slots else None
        self.leF = Frames(self.lethal["t"]) if self.lethal else None
        self._hist = {}

    # --- per-track significance history (for the C2d run length) -------------------------------------------------
    def _sig_run_duration(self, tid, s):
        if tid not in self._hist:
            td = self.td
            m = np.where(td["track_id"] == tid)[0]
            m = m[np.argsort(td["t"][m], kind="stable")]
            sig = (col(td, "glrt_valid")[m] == 1) & (col(td, "glrt_T")[m] > self.p["motion_chi2"]) & \
                  (col(td, "glrt_speed")[m] > self.p["v_floor"])
            self._hist[tid] = (td["t"][m], sig)
        t, sig = self._hist[tid]
        i = int(np.searchsorted(t, s + 1e-6, side="right")) - 1
        if i < 0 or not sig[i]:
            return 0.0
        j = i
        while j - 1 >= 0 and sig[j - 1]:
            j -= 1
        return float(t[i] - t[j])

    def categorize(self, t, px, py):
        """-> (category, secondary dict). Order of precedence: C0, C1w, C1, C2a..C2e, C4 (plan section 4)."""
        rd, p = self.rd, self.p
        sec = {"mover_05_10": False, "censored": False}
        fi = rd.tf.latest(t, AGE_MAX)
        if fi is None:
            return "Cn", sec
        s = rd.stamps[fi]
        # detections within 0.5 m
        dets = []
        di = self.detF.near(s) if self.detF else None
        if di is not None:
            r = self.detF.rows(di)
            dd = np.hypot(self.det["x"][r] - px, self.det["y"][r] - py)
            for k in np.argsort(dd, kind="stable"):
                if dd[k] <= NEAR_D + 1e-9:
                    dets.append(int(round(self.det["det_id"][r][k])))
        # tracks of the frame
        ti = self.tdF.near(s) if self.tdF else None
        if ti is not None:
            r = self.tdF.rows(ti)
            tx, ty = self.td["x"][r], self.td["y"][r]
            dist = np.hypot(tx - px, ty - py)
            mover = col(self.td, "mover")[r] == 1
        else:
            r = np.zeros(0, int)
            tx = ty = dist = np.zeros(0)
            mover = np.zeros(0, bool)
        near = dist <= NEAR_D + 1e-9
        sec["mover_05_10"] = bool(np.any(mover & (dist > NEAR_D + 1e-9) & (dist <= FAR_D + 1e-9)) and not
                                  np.any(mover & near))
        if not dets:
            return "C0", sec
        if not near.any():
            upd = col(self.td, "updated")[r] if len(r) else np.zeros(0)
            did = col(self.td, "det_id")[r] if len(r) else np.zeros(0)
            pts = rd.gt.present(t)
            for d in dets:
                for k in range(len(r)):
                    if upd[k] == 1 and int(round(did[k])) == d:
                        if min_dist(tx[k], ty[k], pts) > FAR_D:
                            return "C1w", sec
            return "C1", sec
        if mover[near].any():
            return ("C4" if sec["mover_05_10"] else "Cx"), sec
        k = int(np.argmin(np.where(near, dist, INF)))
        rr = r[k]
        td = self.td
        sec["censored"] = bool(col(td, "censored")[rr] == 1)
        if col(td, "glrt_valid")[rr] != 1:
            return "C2a", sec
        if not col(td, "glrt_T")[rr] > p["motion_chi2"]:
            return "C2b", sec
        if not col(td, "glrt_speed")[rr] > p["v_floor"]:
            return "C2c", sec
        tid = int(td["track_id"][rr])
        if col(td, "on_count")[rr] < p["n_on"] or self._sig_run_duration(tid, s) < p["t_on"] - 1e-9:
            return "C2d", sec
        if sec["censored"]:
            return "C2e", sec
        return "Cx", sec

    # --- all diagnosis outputs of one run -------------------------------------------------------------------------
    def run_all(self):
        rd, p = self.rd, self.p
        out = {"notes": self.notes, "cat_time": {c: 0.0 for c in CATS}, "cat_n": {c: 0 for c in CATS},
               "by_ped": {}, "mover_05_10_time": 0.0, "censored_c2_time": 0.0}
        fov_time = float(np.sum(rd.s_w[rd.s_fov]))
        out["fov_time"] = fov_time
        if self.td is not None and self.det is not None:
            for i in np.where(rd.s_fov & ~rd.s_cov)[0]:
                cat, sec = self.categorize(rd.s_t[i], rd.s_x[i], rd.s_y[i])
                w = float(rd.s_w[i])
                out["cat_time"][cat] += w
                out["cat_n"][cat] += 1
                bp = out["by_ped"].setdefault(int(rd.s_id[i]), {})
                bp[cat] = bp.get(cat, 0.0) + w
                if sec["mover_05_10"]:
                    out["mover_05_10_time"] += w
                if sec["censored"] and cat.startswith("C2"):
                    out["censored_c2_time"] += w
        out["uncovered_time"] = float(sum(out["cat_time"].values()))
        out.update(self._slot_stats())
        out.update(self._lethal_stats())
        out.update(self._wall_tracks())
        out.update(self._labels(p))
        return out

    def _slot_stats(self):
        rd = self.rd
        if self.slots is None:
            return {"slot_share": None}
        hit, tot = 0.0, 0.0
        for i in np.where(rd.s_fov)[0]:
            w = float(rd.s_w[i])
            tot += w
            fi = self.slF.latest(rd.s_t[i], AGE_MAX)
            if fi is None:
                continue
            r = self.slF.rows(fi)
            if len(r) and np.min(np.hypot(self.slots["x"][r] - rd.s_x[i], self.slots["y"][r] - rd.s_y[i])) <= NEAR_D + 1e-9:
                hit += w
        return {"slot_share": (hit / tot) if tot > 0 else float("nan")}

    def _lethal_cells_near(self, t, px, py, radius):
        fi = self.leF.latest(t, 0.5)
        if fi is None:
            return None
        r = self.leF.rows(fi)
        return int(np.sum(np.hypot(self.lethal["x"][r] - px, self.lethal["y"][r] - py) <= radius + 1e-9))

    def _lethal_stats(self):
        rd = self.rd
        if self.lethal is None:
            return {"lethal_median": None}
        v = []
        for i in np.where(rd.s_fov)[0]:
            n = self._lethal_cells_near(rd.s_t[i], rd.s_x[i], rd.s_y[i], NEAR_D)
            v.append(0 if n is None else n)     # no costmap frame within 0.5 s counts as 0 cells (stated in the md)
        return {"lethal_median": median(v) if v else float("nan"), "lethal_n_samples": len(v)}

    def _wall_tracks(self):
        rd = self.rd
        if self.slots is None:
            return {"wall_slots": None}
        cnt = []
        for i in range(len(self.slF)):
            s = self.slF.uniq[i]
            if not (rd.t_go - 1e-9 <= s <= rd.t_end + 1e-9):
                continue
            r = self.slF.rows(i)
            pts = rd.gt.present(s)
            cnt.append(sum(1 for k in r if min_dist(self.slots["x"][k], self.slots["y"][k], pts) > FAR_D))
        cnt = np.array(cnt, dtype=float)
        return {"wall_slots": {"n_frames": int(len(cnt)), "mean_per_frame": float(cnt.mean()) if len(cnt) else float("nan"),
                               "frac_frames_ge1": float(np.mean(cnt >= 1)) if len(cnt) else float("nan")}}

    def _labels(self, p):
        """S-label contamination counts, eps sensitivity, T/T_comb/sig_alt preview from tracks_debug."""
        rd, td = self.rd, self.td
        out = {"s_contam": None, "eps": None, "preview": None}
        if td is None:
            return out
        t = td["t"]
        win = rd.in_window(t)
        X, Y = rd.gt.xy_at(t)
        if X.shape[0]:
            d = np.hypot(X - td["x"][None, :], Y - td["y"][None, :])
            d[np.isnan(d)] = INF
            mind, arg = d.min(axis=0), d.argmin(axis=0)
        else:
            mind, arg = np.full(len(t), INF), np.zeros(len(t), int)
        near = (mind <= NEAR_D + 1e-9) & win
        far = (mind > FAR_D) & win
        # S-label contamination
        lab = col(td, "fs_label")
        s_rows = np.where((lab == 2) & win)[0]
        c = {"s_total": int(len(s_rows)), "s_far": int(np.sum((lab == 2) & far)), "s_near_ped": 0,
             "s_near_ped_at_static": 0, "s_near_ped_not_at_static": 0, "s_near_ped_split_unavailable": 0}
        for i in s_rows:
            if not near[i]:
                continue
            c["s_near_ped"] += 1
            if self.lethal is None:
                c["s_near_ped_split_unavailable"] += 1
                continue
            k = int(arg[i])
            px, py = X[k, i], Y[k, i]
            n = self._lethal_cells_near(t[i], px, py, 0.3)
            if n is None:
                c["s_near_ped_split_unavailable"] += 1
            elif n > 0:
                c["s_near_ped_at_static"] += 1
            else:
                c["s_near_ped_not_at_static"] += 1
        out["s_contam"] = c
        # preview and eps sensitivity on rows with a fresh GLRT (valid and not censored)
        valid = win & (col(td, "glrt_valid") == 1) & ~(col(td, "censored") == 1)
        T, spd = col(td, "glrt_T"), col(td, "glrt_speed")
        Tc, lam = col(td, "T_comb"), col(td, "fs_lambda")
        L0 = math.log((1 - EPS_LOGGED) / EPS_LOGGED)
        nds = lam / L0                                # n_D - n_S per window (derived, descriptive)
        pv = {}
        for name, m in (("ped_near", valid & near), ("far", valid & far)):
            if not m.any():
                pv[name] = {"n": 0}
                continue
            pv[name] = {"n": int(m.sum()), "T_median": median(T[m]), "T_comb_median": median(Tc[m]),
                        "sig_used_frac": float(np.mean(col(td, "sig_used")[m] == 1)),
                        "sig_alt_frac": float(np.mean(col(td, "sig_alt")[m] == 1)),
                        "lambda_median": median(lam[m])}
        out["preview"] = pv
        ev = {}
        for name, m in (("ped_near", valid & near), ("far", valid & far)):
            row = {"n": int(m.sum()), "T_only": int(np.sum((T[m] > p["motion_chi2"]) & (spd[m] > p["v_floor"])))}
            for e in EPS_LIST:
                Le = math.log((1 - e) / e)
                tce = T[m] + 2 * Le * nds[m]
                row["eps_%g" % e] = int(np.sum((tce > p["motion_chi2"]) & (spd[m] > p["v_floor"])))
            ev[name] = row
        out["eps"] = ev
        return out


# ----------------------------------------------------------------------------------------------------------------
# main evaluation
METRIC_KEYS = ["goal_success", "collision_events_ped", "collision_events_static", "min_clearance_ped_m",
               "path_length_m", "mpc_success_frac", "cruise_speed_mps", "scot_tracker_ms_mean"]


def load_pairs(path):
    out = []
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = re.split(r"\t+|\s{2,}", line) if "\t" in line else line.split()
            if len(parts) < 3 or parts[0] == "episode_id":
                continue
            out.append((parts[0], parts[1], parts[2]))
    return out


def check_run(run, want_mode, keep_invalid, required=REQUIRED, allow_stale=False):
    """-> list of refusal reasons (empty = usable)."""
    why = []
    if run.d is None or run.error:
        return [run.error or "no run dir"]
    if want_mode is not None:
        m = run.read_mode()
        if m != want_mode:
            why.append("fs_mode is %r, expected %r" % (m, want_mode))
    if run.stale and not allow_stale:
        why.append("STALE_OVERLAY")
    if run.valid is False and not keep_invalid:
        why.append("valid=false (%s)" % ",".join(map(str, run.metrics.get("invalid_reasons", []))))
    miss = run.missing(required)
    if miss:
        why.append("missing csv: " + ",".join(miss))
    if "t_go" not in run.metrics:
        why.append("no t_go in planning_metrics.json")
    return why


def stats_ms(vals):
    v = np.asarray(vals, dtype=float)
    v = v[~np.isnan(v)]
    if not len(v):
        return {"n": 0, "median": float("nan"), "p95": float("nan"), "mean": float("nan")}
    return {"n": int(len(v)), "median": float(np.median(v)), "p95": float(np.percentile(v, 95)),
            "mean": float(np.mean(v))}


def run_ms(run, rd):
    fs = run.table("freespace_stats.csv")
    if fs is None or "ms_total" not in fs:
        return None
    m = rd.in_window(fs["t"]) if "t" in fs else np.ones(nrows(fs), bool)
    return fs["ms_total"][m]


def evaluate(args):
    res = {"inputs": {"pairs": args.pairs, "gt_run": args.gt_run, "refs": args.ref}, "refused": [], "flags": [],
           "pairs": {}, "criteria": {}}
    params = {"motion_chi2": args.chi2, "v_floor": args.v_floor, "n_on": args.n_on, "t_on": args.t_on}
    pairs = load_pairs(args.pairs)
    ok = {}
    for ep, b, n in pairs:
        rb, rn = Run(b, "base:" + ep), Run(n, "new:" + ep)
        why = ["base: " + w for w in check_run(rb, getattr(args, "base_mode", "shadow") or None, args.keep_invalid)] + \
              ["new: " + w for w in check_run(rn, getattr(args, "new_mode", "on") or None, args.keep_invalid)]
        if why:
            res["refused"].append({"episode": ep, "base": rb.root, "new": rn.root, "reasons": why})
            continue
        for r in (rb, rn):
            if r.valid is False:
                res["flags"].append("%s: valid=false kept (--keep-invalid)" % r.label)
        try:
            ok[ep] = (RunData(rb), RunData(rn))
        except Exception as e:  # a broken csv must not kill the other episodes
            res["refused"].append({"episode": ep, "base": rb.root, "new": rn.root, "reasons": ["load error: %r" % e]})
    res["episodes"] = sorted(ok)
    if not ok:
        res["error"] = "no usable pair"
        return res, ok, params

    sb = {ep: v[0].summary() for ep, v in ok.items()}
    sn = {ep: v[1].summary() for ep, v in ok.items()}
    pb, pn = pool(sb), pool(sn)
    res["pooled"] = {"base": pb, "new": pn}

    # diagnosis on the shadow (base) runs
    diag = {}
    walls_cause = None
    if args.diagnose:
        for ep, (rb, rn) in ok.items():
            diag[ep] = Diag(rb, dict(rb.run.params, **{k: params[k] for k in params if params[k] is not None}))
        res["diagnosis"] = {ep: d.run_all() for ep, d in diag.items()}
        tot = {c: 0.0 for c in CATS}
        for ep, d in res["diagnosis"].items():
            for c in CATS:
                tot[c] += d["cat_time"][c]
        res["diagnosis_pooled"] = {"cat_time": tot, "uncovered_time": sum(tot.values()),
                                   "mover_05_10_time": sum(d["mover_05_10_time"] for d in res["diagnosis"].values())}
        if sum(tot.values()) > 0:
            top = max(tot.values())
            winners = [c for c in CATS if abs(tot[c] - top) < 1e-12]
            walls_cause = (winners == ["C1w"])
            res["diagnosis_pooled"]["largest"] = winners
        res["diagnosis_pooled"]["walls_cause"] = walls_cause
        # labels of the on runs too (S contamination only)
        res["diagnosis_on_labels"] = {}
        for ep, (rb, rn) in ok.items():
            dd = Diag(rn, dict(rn.run.params))
            res["diagnosis_on_labels"][ep] = dd._labels(dict(rn.run.params))["s_contam"]

    # ---- criteria
    C = res["criteria"]
    v, red = verdict_a(pb["F"], pn["F"])
    C["a"] = {"statistic": "false mover track-seconds (> %.1f m from every GT ped), reduction (F_base-F_new)/F_base" % FAR_D,
              "base": pb["F"], "new": pn["F"], "value": red, "bound": ">= 0.80", "verdict": v,
              "per_episode": {ep: {"base": sb[ep]["F"], "new": sn[ep]["F"]} for ep in ok}}
    for ep in ok:
        if re.search(args.corridor, ep):
            C["a"]["corridor_s11"] = {"episode": ep, "base": sb[ep]["F"], "new": sn[ep]["F"]}
    vb = verdict_b(pb["C"], pn["C"], walls_cause)
    rule = "walls-cause rule: %s" % ("not evaluated (run with --diagnose)" if not args.diagnose else
                                     "not evaluable (no uncovered pedestrian time or diagnosis data)" if walls_cause is None
                                     else ("C1w largest -> need C_new > C_base" if walls_cause
                                           else "C1w not largest -> need C_new >= C_base"))
    C["b"] = {"statistic": "in-FOV GT-pedestrian samples covered by a published mover within 0.5 m",
              "base": pb["C"], "new": pn["C"], "value": pn["C"] - pb["C"], "bound": "C_new >= C_base (> if walls cause)",
              "verdict": vb, "note": rule, "n_in_fov": {"base": pb["n_in_fov"], "new": pn["n_in_fov"]}}
    vc = verdict_c(pb["lat_median"], pn["lat_median"])
    pm = paired_latency_median(pb, pn)
    C["c"] = {"statistic": "median emergence latency [s] over (episode, pedestrian) with >= 1 in-FOV sample (+inf = never covered)",
              "base": pb["lat_median"], "new": pn["lat_median"], "value": pn["lat_median"] - pb["lat_median"]
              if math.isfinite(pn["lat_median"]) and math.isfinite(pb["lat_median"]) else float("nan"),
              "bound": "median_new <= median_base + %.1f" % LAT_MARGIN, "verdict": vc,
              "n_peds": {"base": pb["n_peds"], "new": pn["n_peds"]},
              "paired_median_covered_both": {"base": pm[0], "new": pm[1], "n": pm[2]},
              "median_first_run_ge_1s": {"base": pb["lat_median_run1s"], "new": pn["lat_median_run1s"],
                                         "n_base": pb["n_peds_run1s"], "n_new": pn["n_peds_run1s"]}}
    # (d)
    per_run, allv, tm_b, tm_n = {}, [], [], []
    for ep, (rb, rn) in ok.items():
        ms = run_ms(rn.run, rn)
        if ms is not None:
            per_run[ep] = stats_ms(ms)
            allv.append(ms)
        if "scot_tracker_ms_mean" in rb.run.metrics:
            tm_b.append(rb.run.metrics["scot_tracker_ms_mean"])
        if "scot_tracker_ms_mean" in rn.run.metrics:
            tm_n.append(rn.run.metrics["scot_tracker_ms_mean"])
    pooled_ms = stats_ms(np.concatenate(allv)) if allv else stats_ms([])
    C["d"] = {"statistic": "pooled median ms_total (freespace_stats.csv) of the on runs, frames in [t_go, end]",
              "base": None, "new": pooled_ms["median"], "bound": "<= 5.0 ms",
              "verdict": ("inconclusive" if pooled_ms["n"] == 0 else "met" if pooled_ms["median"] <= 5.0 else "not met"),
              "p95": pooled_ms["p95"], "n_frames": pooled_ms["n"], "per_run": per_run,
              "tracker_ms_mean": {"shadow": float(np.mean(tm_b)) if tm_b else float("nan"),
                                  "on": float(np.mean(tm_n)) if tm_n else float("nan")}}
    # (e)
    gt_run = Run(args.gt_run, "gt")
    why = check_run(gt_run, None, args.keep_invalid, required=())
    cor = [ep for ep in ok if re.search(args.corridor, ep)]
    ce = {"statistic": "abs(cruise_speed_mps(on, corridor s11) - cruise_speed_mps(gt))", "bound": "<= 0.15 m/s"}
    if why or not cor or "cruise_speed_mps" not in gt_run.metrics:
        ce.update({"verdict": "inconclusive", "note": "; ".join(why) or ("no corridor pair" if not cor else "no cruise in gt run")})
        ce.update({"base": None, "new": None})
    else:
        on_c = ok[cor[0]][1].run.metrics.get("cruise_speed_mps", float("nan"))
        sh_c = ok[cor[0]][0].run.metrics.get("cruise_speed_mps", float("nan"))
        g = gt_run.metrics["cruise_speed_mps"]
        diff = abs(on_c - g)
        ce.update({"base": sh_c, "new": on_c, "gt": g, "value": diff,
                   "verdict": "inconclusive" if math.isnan(diff) else "met" if diff <= 0.15 + 1e-12 else "not met",
                   "note": "base = shadow cruise, new = on cruise, gt = gt front end cruise"})
    C["e"] = ce
    res["gt_run_flags"] = why

    # descriptive per-episode table
    pe = {}
    for ep, (rb, rn) in ok.items():
        row = {}
        for tag, r in (("base", rb), ("new", rn)):
            m = r.run.metrics
            row[tag] = {k: m.get(k) for k in METRIC_KEYS}
            row[tag].update({"F": (sb if tag == "base" else sn)[ep]["F"],
                             "C": (sb if tag == "base" else sn)[ep]["n_covered"] /
                                  max(1, (sb if tag == "base" else sn)[ep]["n_in_fov"]),
                             "n_in_fov": (sb if tag == "base" else sn)[ep]["n_in_fov"],
                             "valid": m.get("valid")})
        pe[ep] = row
    res["per_episode"] = pe

    # references R1/R2
    refs = {}
    for spec in args.ref or []:
        name, _, pat = spec.partition(":")
        dirs = sorted(glob.glob(os.path.expanduser(pat)))
        sm = {}
        notes = []
        for ep in ok:
            m = [d for d in dirs if os.path.basename(d.rstrip("/")).endswith(ep)]
            if not m:
                continue
            r = Run(m[0], name + ":" + ep)
            w = check_run(r, None, True, allow_stale=True)
            if w:
                notes.append("%s: %s" % (ep, "; ".join(w)))
                continue
            try:
                sm[ep] = RunData(r)
            except Exception as e:
                notes.append("%s: load error %r" % (ep, e))
        if sm:
            ss = {ep: rd.summary() for ep, rd in sm.items()}
            pp = pool(ss)
            cor_r = [ep for ep in sm if re.search(args.corridor, ep)]
            refs[name] = {"episodes": sorted(sm), "F": pp["F"], "C": pp["C"], "lat_median": pp["lat_median"],
                          "cruise_corridor": sm[cor_r[0]].run.metrics.get("cruise_speed_mps") if cor_r else None,
                          "stale_overlay": [ep for ep, rd in sm.items() if rd.run.stale], "notes": notes,
                          "n_in_fov": pp["n_in_fov"]}
        else:
            refs[name] = {"episodes": [], "notes": notes or ["no matching run dirs"]}
    res["refs"] = refs
    if "R1" in refs and "R2" in refs and refs["R1"].get("episodes") and refs["R2"].get("episodes"):
        res["ref_noise"] = {"C_R1_minus_R2": refs["R1"]["C"] - refs["R2"]["C"],
                            "F_R1_minus_R2": refs["R1"]["F"] - refs["R2"]["F"],
                            "lat_median_R1_minus_R2": refs["R1"]["lat_median"] - refs["R2"]["lat_median"]
                            if math.isfinite(refs["R1"]["lat_median"]) and math.isfinite(refs["R2"]["lat_median"])
                            else None}
    return res, ok, params


# ----------------------------------------------------------------------------------------------------------------
def table_md(head, rows):
    out = ["| " + " | ".join(head) + " |", "|" + "|".join(["---"] * len(head)) + "|"]
    for r in rows:
        out.append("| " + " | ".join(fmt(c) if not isinstance(c, str) else c for c in r) + " |")
    return "\n".join(out)


def write_md(res, path, args):
    L = []
    L.append("# fs_eval: free-space evidence against wall false movers")
    L.append("")
    L.append("All numbers are single-seed and preliminary. Episodes used: %s." % (", ".join(res.get("episodes", [])) or "none"))
    if res.get("refused"):
        L.append("")
        L.append("## Refused pairs (excluded from every pooled number)")
        for r in res["refused"]:
            L.append("- %s: %s" % (r["episode"], "; ".join(r["reasons"])))
    if res.get("flags"):
        L.append("")
        for f in res["flags"]:
            L.append("- FLAG: " + f)
    if res.get("error"):
        L.append("")
        L.append("**No usable pair; no verdict.**")
    else:
        C = res["criteria"]
        L.append("")
        L.append("## Verdict")
        refs = res.get("refs", {})
        head = ["criterion", "statistic", "base (shadow)", "new (on)", "bound", "verdict"] + sorted(refs)
        rows = []
        for k in "abcde":
            c = C[k]
            base, new = c.get("base"), c.get("new")
            extra = []
            for rn in sorted(refs):
                r = refs[rn]
                if not r.get("episodes"):
                    extra.append("-")
                elif k == "a":
                    extra.append("F=%s" % fmt(r["F"]))
                elif k == "b":
                    extra.append("C=%s" % fmt(r["C"]))
                elif k == "c":
                    extra.append("med=%s" % fmt(r["lat_median"]))
                elif k == "e":
                    extra.append("cruise=%s" % fmt(r["cruise_corridor"]))
                else:
                    extra.append("-")
            if k == "a":
                stat = c["statistic"] + "; reduction = " + fmt(c.get("value"))
            elif k == "e":
                stat = c["statistic"] + " = " + fmt(c.get("value"))
            else:
                stat = c["statistic"]
            rows.append([k, stat, fmt(base), fmt(new), c["bound"], "**%s**" % c["verdict"]] + extra)
        L.append(table_md(head, rows))
        L.append("")
        L.append("Notes: (b) %s. (d) p95 = %s ms over %s frames; `/scot/tracker_ms` mean shadow %s, on %s. "
                 "(e) base = shadow cruise, new = on cruise, gt cruise %s." % (
                     C["b"]["note"], fmt(C["d"]["p95"]), fmt(C["d"]["n_frames"]),
                     fmt(C["d"]["tracker_ms_mean"]["shadow"]), fmt(C["d"]["tracker_ms_mean"]["on"]),
                     fmt(C["e"].get("gt"))))
        if "corridor_s11" in C["a"]:
            cs = C["a"]["corridor_s11"]
            L.append("(a) on corridor s11 alone: F_base=%s s, F_new=%s s." % (fmt(cs["base"]), fmt(cs["new"])))
        c = C["c"]
        L.append("(c) descriptive: paired median over pedestrians covered in both runs: base %s, new %s (n=%s); "
                 "first in-FOV run >= 1 s: base %s (n=%s), new %s (n=%s)." % (
                     fmt(c["paired_median_covered_both"]["base"]), fmt(c["paired_median_covered_both"]["new"]),
                     c["paired_median_covered_both"]["n"], fmt(c["median_first_run_ge_1s"]["base"]),
                     c["median_first_run_ge_1s"]["n_base"], fmt(c["median_first_run_ge_1s"]["new"]),
                     c["median_first_run_ge_1s"]["n_new"]))
        if res.get("ref_noise"):
            rn = res["ref_noise"]
            L.append("Noise reference R1 - R2 (never used to rescue a verdict): C %s, F %s s, latency median %s s." % (
                fmt(rn["C_R1_minus_R2"]), fmt(rn["F_R1_minus_R2"]), fmt(rn["lat_median_R1_minus_R2"])))
        for rname, r in sorted(refs.items()):
            L.append("Reference %s: episodes %s; STALE_OVERLAY in %s; %s" % (
                rname, ",".join(r.get("episodes", [])) or "none", ",".join(r.get("stale_overlay", [])) or "none",
                "; ".join(r.get("notes", []))))

        # per-episode
        L.append("")
        L.append("## Per episode (descriptive)")
        head = ["episode", "run", "valid", "F [s]", "C", "in-FOV n", "goal", "ped coll", "static coll",
                "min ped clr [m]", "path [m]", "MPC ok", "cruise [m/s]"]
        rows = []
        for ep, row in res["per_episode"].items():
            for tag in ("base", "new"):
                r = row[tag]
                rows.append([ep, "shadow" if tag == "base" else "on", r["valid"], r["F"], r["C"], r["n_in_fov"],
                             r["goal_success"], r["collision_events_ped"], r["collision_events_static"],
                             r["min_clearance_ped_m"], r["path_length_m"], r["mpc_success_frac"], r["cruise_speed_mps"]])
        L.append(table_md(head, rows))

        # diagnosis
        if "diagnosis" in res:
            dp = res["diagnosis_pooled"]
            L.append("")
            L.append("## Diagnosis: why in-FOV pedestrians are uncovered (shadow runs, seconds)")
            tot = dp["uncovered_time"]
            rows = []
            for ccat in CATS:
                t = dp["cat_time"][ccat]
                rows.append([ccat, t, (t / tot) if tot else float("nan")] +
                            [res["diagnosis"][ep]["cat_time"][ccat] for ep in res["episodes"]])
            L.append(table_md(["cat", "pooled s", "share"] + list(res["episodes"]), rows))
            L.append("")
            L.append("Pre-stated rule 'C1w is the largest category pooled': **%s** (largest: %s). Mover within 0.5-1.0 m "
                     "(position-error tag, overlaps other categories): %s s." % (
                         {True: "TRUE", False: "FALSE", None: "not evaluable"}[dp["walls_cause"]],
                         ",".join(dp.get("largest", [])), fmt(dp["mover_05_10_time"])))
            L.append("")
            head = ["episode", "in-FOV s", "uncovered s", "slot share", "median lethal cells <=0.5 m", "wall slots/frame",
                    "frames with >=1 wall slot", "censored share of C2 s"]
            rows = []
            for ep in res["episodes"]:
                d = res["diagnosis"][ep]
                ws = d.get("wall_slots") or {}
                c2 = sum(d["cat_time"][k] for k in CATS if k.startswith("C2"))
                rows.append([ep, d["fov_time"], d["uncovered_time"], d.get("slot_share"), d.get("lethal_median"),
                             ws.get("mean_per_frame"), ws.get("frac_frames_ge1"),
                             (d["censored_c2_time"] / c2) if c2 else float("nan")])
            L.append(table_md(head, rows))
            miss = {ep: d["notes"] for ep, d in res["diagnosis"].items() if d["notes"]}
            if miss:
                L.append("")
                L.append("Missing inputs: " + "; ".join("%s: %s" % (k, ",".join(v)) for k, v in miss.items()))

            L.append("")
            L.append("## S-label contamination (track-frames with fs_label = S, descriptive)")
            rows = []
            for ep in res["episodes"]:
                for tag, c in (("shadow", res["diagnosis"][ep]["s_contam"]), ("on", res["diagnosis_on_labels"][ep])):
                    if c:
                        rows.append([ep, tag, c["s_total"], c["s_far"], c["s_near_ped"], c["s_near_ped_at_static"],
                                     c["s_near_ped_not_at_static"], c["s_near_ped_split_unavailable"]])
            L.append(table_md(["episode", "mode", "S total", "S on tracks > 1.0 m from GT", "S within 0.5 m of GT ped",
                               "... ped within 0.3 m of a static lethal cell", "... not", "split unavailable"], rows))

            L.append("")
            L.append("## T / T_comb / sig_alt preview and epsilon sensitivity (shadow runs, descriptive)")
            L.append("Rows with a fresh GLRT (glrt_valid=1, not censored). sig_used = decision of T (shadow), sig_alt = "
                     "what mode on would have decided. Frame-level significance before the n_on/t_on hysteresis. "
                     "Epsilon: (n_D - n_S) = fs_lambda / L(0.05), T_comb(eps) = glrt_T + 2 L(eps) (n_D - n_S), "
                     "L(eps) = ln((1-eps)/eps); a recomputation from logged window sums, not from per-sample labels.")
            rows = []
            for ep in res["episodes"]:
                d = res["diagnosis"][ep]
                pv = d.get("preview") or {}
                for g in ("ped_near", "far"):
                    p_ = pv.get(g, {"n": 0})
                    rows.append([ep, g, p_.get("n", 0), p_.get("T_median"), p_.get("T_comb_median"),
                                 p_.get("lambda_median"), p_.get("sig_used_frac"), p_.get("sig_alt_frac")])
            L.append(table_md(["episode", "group", "n rows", "median T", "median T_comb", "median Lambda_fs",
                               "frac sig (T)", "frac sig_alt (T_comb)"], rows))
            L.append("")
            rows = []
            for ep in res["episodes"]:
                e = res["diagnosis"][ep].get("eps") or {}
                for g in ("ped_near", "far"):
                    r = e.get(g)
                    if r:
                        rows.append([ep, g, r["n"], r["T_only"]] + [r["eps_%g" % x] for x in EPS_LIST])
            L.append(table_md(["episode", "group", "n rows", "sig, T only"] + ["sig, eps=%g" % x for x in EPS_LIST], rows))

    L.append("")
    L.append("## Definitions and choices where the plan left freedom")
    L.append(NOTES)
    with open(path, "w") as fh:
        fh.write("\n".join(L) + "\n")


NOTES = """\
- Run data dir: `<run>/data/*/*/run_*/` (verified on omen: `data/<scene>/scot_v2/run_N/{csv,planning_metrics.json,scot_tracker.yaml}`); the newest one is used if several exist. `fs_mode.txt` and `STALE_OVERLAY` are looked up in the run dir and in the data dir.
- Refusal: a pair is refused (both runs excluded from every pooled number) if a mode is not shadow (base) / on (new), if either run has `STALE_OVERLAY`, if `valid=false` (plan section 6; plan section 7.3 says invalid runs stay in the comparison, so `--keep-invalid` keeps them, flagged), or if tracker/gt/camera_optical csv or `t_go` is missing. References are not mode-checked and may carry STALE_OVERLAY (reported).
- Evaluation window `[t_go, last tracker.csv stamp]`. Frame duration = gap to the next distinct stamp, capped at 0.2 s; the last frame has duration 0 (no next stamp).
- Mover track position = weight-averaged `x0, x1` over modes of one (stamp, track_id); GT position = nearest gt sample of that id within 0.1 s; absent GT ids are ignored, no GT present means a track is far from all.
- In-FOV: nearest `camera_optical.csv` pose within 0.2 s; `yaw` is taken as the optical-axis heading in the plane; axial depth in [0.3, 7.0] m and |bearing| <= 43.5 deg; no occlusion test. Samples are the gt.csv rows in the window; every gt id counts as a pedestrian.
- Covered sample: the latest tracker.csv frame at or before the sample (not older than 0.2 s) holds a published mover within 0.5 m. Latency = time of the first covered sample (any, at or after the first in-FOV sample) minus the first in-FOV sample time, so an already covered pedestrian has latency 0. +inf if never covered; the median ranks +inf last (an even count straddling +inf gives +inf). Both medians +inf: inconclusive.
- (d) uses every `freespace_stats.csv` row of the on runs inside the window (frames without depth included).
- Diagnosis: sample time weight = gap to the next gt sample of that pedestrian, capped at 0.1 s. Frame = the latest tracker.csv stamp not older than 0.2 s (none: category Cn); detections.csv and tracks_debug.csv rows are matched to that stamp within 2 ms. Categories in the plan order C0, C1w, C1, C2a..C2e, C4. The plan's C4 ("mover within 0.5-1.0 m only") cannot be reached after C0..C2 in that order (a detection within 0.5 m with no track within 0.5 m is always C1/C1w), so it is reported (i) as an overlapping tag (`mover within 0.5-1.0 m, none within 0.5 m`) on every uncovered sample and (ii) as a primary category only for the residual case. Cx = residual that fits no category (a mover within 0.5 m in tracks_debug that is not published, or a significant, hysteresis-met, uncensored non-mover); Cn = no tracker frame within 0.2 s. C2d tests `on_count < n_on` or the trailing run of consecutive significant (glrt_valid, T > motion_chi2, speed > v_floor) tracks_debug frames shorter than t_on. C2e is checked last as the plan orders it, so a censored track whose held statistics fall into C2a..C2d is counted there; the censored share of C2 time is reported separately. The taker of a detection is a track with updated = 1 and the same det_id in that frame; C1w needs that track > 1.0 m from every GT pedestrian present. The 'C1w largest' rule compares the separate category codes (C2a..C2e are not merged).
- Static lethal cells: counted in the latest static_lethal frame not older than 0.5 s; no frame within 0.5 s counts as 0 cells (an empty costmap frame has no rows). Slot share: share of in-FOV pedestrian time with a slot within 0.5 m in the latest slots frame not older than 0.2 s. Wall slots per frame: slots > 1.0 m from every GT pedestrian, averaged over slot frames present in the csv inside the window (empty frames have no rows).
- S-label contamination: tracks_debug rows with fs_label = 2, inside the window, within 0.5 m of a GT pedestrian present; split by whether a static_lethal cell is within 0.3 m of that pedestrian (frame not older than 0.5 s). Counted in track-frames, not seconds.
- Epsilon sensitivity and T/T_comb/sig_alt preview use rows with glrt_valid = 1 and censored = 0, frame-level (no hysteresis). Everything in those two sections is descriptive and never used to choose epsilon.
"""


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pairs", required=True, help="tsv: episode_id, base (shadow) run dir, new (on) run dir")
    ap.add_argument("--gt-run", required=True, help="run dir of the GT front-end corridor s11 run (for criterion e)")
    ap.add_argument("--ref", action="append", default=[], help="NAME:GLOB of historic reference run dirs, e.g. R1:'~/SCOT/runs/q-eqR1-*'")
    ap.add_argument("--out", required=True)
    ap.add_argument("--diagnose", action="store_true", help="plan section 4 diagnosis (needs tracks_debug etc. in the shadow runs)")
    ap.add_argument("--base-mode", default="shadow", help="fs_mode.txt required of the base runs ('' = no check); variants of the follow-up (2026-11-22) use 'off'")
    ap.add_argument("--new-mode", default="on", help="fs_mode.txt required of the new runs ('' = no check); variants use 'off' (criterion d then has no freespace_stats and is inconclusive)")
    ap.add_argument("--keep-invalid", action="store_true", help="keep runs with valid=false (flagged) instead of refusing them")
    ap.add_argument("--corridor", default=r"corridor.*s11", help="regex of the corridor s11 episode id")
    ap.add_argument("--chi2", type=float, default=None, help="motion_chi2 (default: scot_tracker.yaml of the run, else 13.82)")
    ap.add_argument("--v-floor", type=float, default=None)
    ap.add_argument("--n-on", type=float, default=None)
    ap.add_argument("--t-on", type=float, default=None)
    args = ap.parse_args(argv)
    os.makedirs(args.out, exist_ok=True)
    res, ok, params = evaluate(args)
    # CLI overrides were None -> run yaml values are used inside Diag; copy them for the record
    with open(os.path.join(args.out, "fs_eval.json"), "w") as fh:
        json.dump(sanitize(res), fh, indent=1)
    write_md(res, os.path.join(args.out, "fs_eval.md"), args)
    if res.get("error"):
        sys.stderr.write("fs_eval: no usable pair, see %s\n" % os.path.join(args.out, "fs_eval.md"))
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
