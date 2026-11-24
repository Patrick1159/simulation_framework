"""Calibration of the pedestrian motion model used for PREDICTION (adapter / chance constraints).

  python -m scot_bench.calibrate_motion --gt gt.csv --out-dir OUT --self-consistent [--fps 25] [--horizons 0.2 0.5 1 2 3 4 6]

Why: with white-noise-acceleration CV and sigma_a = 1 the 1-sigma position error grows like
sigma_a*sqrt(tau^3/3) (6 s: about 9 m), far above what pedestrians do (bounded, mean-reverting speed;
CV error at 6 s is typically 1-2 m).  This tool fits models with bounded velocity variance by
maximising the multi-horizon predictive log-likelihood of the true future position.

Data.  GT trajectories (``t,id,x,y`` like gt.csv, or ETH/UCY ``frame,id,x,y`` with --fps; header
optional, comma/space separated).  Each id is split at gaps, resampled to a uniform grid ``dt``
(default max(median native spacing, 0.1 s)), and corrupted with isotropic noise ``sigma_meas`` (the R
of the perception, default 0.10 m).  A fixed CV Kalman filter (``filter_sigma_a``, the tracker's
sigma_a) produces the state [p, v] and covariance P at every step (P is data independent and identical
for both axes, because R is isotropic).  From every origin (spaced ``stride`` s, after ``burn_in`` s) each
model predicts the CLEAN GT position at tau for tau in ``horizons``.  Models (axes independent, identical;
state per axis [p, v]; beta = 1/tau_c):

  cv        mean p + tau v;           cov F P F^T + Q,  F = [[1, tau],[0, 1]],   Q = CV white-noise accel.
            Q_pp = s^2 t^3/3, Q_pv = s^2 t^2/2, Q_vv = s^2 t                          (s = sigma_a)
  ou        "bounded velocity change": velocity changes since the origin, delta(s) = v(t+s) - v(t), follow an
            OU process about 0 (dd = -beta d ds + sigma dW, delta(0) = 0), i.e. the pedestrian keeps its current
            velocity on average and wanders around it with bounded variance. Mean as CV, covariance
            F_cv P F_cv^T + Q_ou  (the filter's own errors still propagate with the CV transition).
            Only the NOISE term of an export prediction changes. Nests cv for tau_c -> inf (sigma = sigma_a).
  ou_zero   integrated OU velocity about zero (dv = -beta v dt + sigma dW): the velocity mean decays to rest.
            Mean F_ou x, cov F_ou P F_ou^T + Q_ou.

OU (per axis; e = exp(-beta t); same formulas for x and y, the 4-state matrices are
F4 = [[I, a I],[0, e I]], Q4 = [[Qpp I, Qpv I],[Qpv I, Qvv I]] in the order [px, py, vx, vy]):

  a   = (1 - e)/beta                                    (position gain of an initial velocity)
  Qvv = sigma^2 (1 - e^2)/(2 beta)
  Qpv = sigma^2 (1 - e)^2/(2 beta^2)
  Qpp = sigma^2/beta^2 * ( t - 2 (1 - e)/beta + (1 - e^2)/(2 beta) )
        small beta*t: Qpp = sigma^2 t^3 (1/3 - x/4 + 7 x^2/60), x = beta t   (the CV value for beta -> 0)
  stationary speed std sigma_v = sigma sqrt(tau_c/2);  long-horizon position std ~ sigma_v sqrt(2 tau_c t).

The filter matters: the state covariance P at the origin comes from the filter (fixed CV unless --self-consistent), so the short-horizon
ellipse can never be smaller than the filter's own uncertainty (lower ``filter_sigma_a`` to shrink it), and the
fitted predictor noise is only unbiased if the filter's short-time diffusion is close to the data's (the tests
use a matched filter).  Re-run with the tracker's real sigma_a.

Self-consistent filter (``--self-consistent``, recommended).  The Kalman filter that produces the initial states
(x, P) must use the SAME motion model as the predictor, otherwise the predictor's extra noise is fitted against a
state whose uncertainty was computed under another model.  With a fixed filter sigma_a = 1.0 on ETH/UCY data the
filter's own error P (which is propagated into every prediction) is already too wide, held-out coverage of the 95 %
region was 0.996-0.999 at all horizons and the extra predictor noise was fitted to 0.  A manual fixed point on zara01
gave sigma_a ~ 0.16 with coverage 0.95-0.97.  The option automates that fixed point, per model:
  cv        filter = CV with sigma_a; iterate  filter_sigma_a <- fitted sigma_a  until the relative change is < 1 %
            (at most 20 iterations; the sequence is reported).  The start value is ``--filter-sigma-a``.  The update is
            damped (new filter value = geometric mean of the old filter value and the fit): the plain update
            can 2-cycle (start 1.0 with sigma_meas 0.1: fit 1e-4, then 17, then 1e-4, ...) and at a fixed point
            the damped and plain updates coincide.
  ou_zero   filter = OU (F_ou, Q_ou) with the current (tau_c, sigma): the predictor's transition.
  ou        filter = the predictor's transition (F_cv, Q_ou) with the current (tau_c, sigma): the velocity is held and
            only the noise is OU.
  For ou/ou_zero the first fit uses the CV filter with ``--filter-sigma-a``; iterations then rebuild the filter from the
  last fitted (tau_c, sigma) until every parameter changes by < 1 % (max 20 iterations).  Each model has its own
  filter, so the held-out log scores compare complete pipelines (filter + predictor) on the same truth.  The
  bootstrap CIs keep the converged filter fixed.

Fitted parameters: ``cv``: sigma_a; ``ou``/``ou_zero``: (tau_c, sigma).  Everything is evaluated on
held-out ids (``test_frac``) and the recommendation uses the held-out mean log score.
"""
import argparse
import json
import math
import os
import re
import sys
from dataclasses import dataclass, field, asdict
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import minimize
from scipy.stats import chi2

from . import plots
from .io_csv import GT

# ------------------------------------------------------------------ closed-form model matrices
def cv_blocks(dt, sigma_a):
    """(a, e, Qpp, Qpv, Qvv) of the white-noise-acceleration CV model, per axis."""
    dt = np.asarray(dt, float)
    q = sigma_a * sigma_a
    return dt, np.ones_like(dt), q * dt ** 3 / 3.0, q * dt ** 2 / 2.0, q * dt


def ou_blocks(dt, tau_c, sigma):
    """(a, e, Qpp, Qpv, Qvv) of the velocity-OU model (beta = 1/tau_c, diffusion sigma [m/s^1.5])."""
    dt = np.asarray(dt, float)
    beta = 1.0 / tau_c
    x = beta * dt
    e = np.exp(-x)
    a = -np.expm1(-x) / beta
    s2 = sigma * sigma
    qvv = s2 * (-np.expm1(-2.0 * x)) / (2.0 * beta)
    qpv = s2 * np.expm1(-x) ** 2 / (2.0 * beta * beta)
    xs = np.where(x < 1e-3, 1.0, x)
    direct = s2 / beta ** 3 * (xs - 2.0 * (-np.expm1(-xs)) + (-np.expm1(-2.0 * xs)) / 2.0)
    series = s2 * dt ** 3 * (1.0 / 3.0 - x / 4.0 + 7.0 * x * x / 60.0)
    qpp = np.where(x < 1e-3, series, direct)
    return a, e, qpp, qpv, qvv


def _kron_axes(F2, Q2):
    I2 = np.eye(2)
    F4 = np.block([[F2[0, 0] * I2, F2[0, 1] * I2], [F2[1, 0] * I2, F2[1, 1] * I2]])
    Q4 = np.block([[Q2[0, 0] * I2, Q2[0, 1] * I2], [Q2[1, 0] * I2, Q2[1, 1] * I2]])
    return F4, Q4


def blocks_to_matrices(b) -> Tuple[np.ndarray, np.ndarray]:
    """4x4 F and Q ([px,py,vx,vy]) from scalar (a, e, Qpp, Qpv, Qvv)."""
    a, e, qpp, qpv, qvv = (float(v) for v in b)
    return _kron_axes(np.array([[1.0, a], [0.0, e]]), np.array([[qpp, qpv], [qpv, qvv]]))


def ou_matrices(dt: float, tau_c: float, sigma: float):
    """4-state planar OU model: F(dt), Q(dt) (drop-in for scot::transition / scot::processNoise)."""
    return blocks_to_matrices(ou_blocks(dt, tau_c, sigma))


def cv_matrices(dt: float, sigma_a: float):
    return blocks_to_matrices(cv_blocks(dt, sigma_a))


MODELS = ("cv", "ou", "ou_zero")
PARAM_NAMES = {"cv": ("sigma_a",), "ou": ("tau_c", "sigma"), "ou_zero": ("tau_c", "sigma")}


def model_blocks(model: str, params: Sequence[float], dt):
    if model == "cv":
        return cv_blocks(dt, params[0])
    return ou_blocks(dt, params[0], params[1])


# ------------------------------------------------------------------ data
def load_trajectories(path: str, fps: Optional[float] = None) -> GT:
    """GT dict id -> (t, xy). Accepts t,id,x,y[,..] / timestamp,id,x,y / frame,id,x,y (needs fps), with or
    without header, comma/space/tab separated; without header the columns are frame,id,x,y."""
    rows, header = [], None
    with open(path) as f:
        for line in f:
            tok = [x for x in re.split(r"[,\s]+", line.strip()) if x != ""]
            if not tok:
                continue
            try:
                vals = [float(x) for x in tok]
            except ValueError:
                header = [x.lower() for x in tok]
                continue
            rows.append(vals)
    if not rows:
        raise ValueError("no data rows in %s" % path)
    cols = header or ["frame", "id", "x", "y"]
    ix = {c: cols.index(c) for c in cols}
    if "t" in ix or "timestamp" in ix:
        tc = ix.get("t", ix.get("timestamp"))
        tfun = lambda r: r[tc]
    elif "frame" in ix:
        if not fps:
            raise ValueError("frame-indexed data needs --fps")
        tfun = lambda r: r[ix["frame"]] / float(fps)
    else:
        raise ValueError("need a t/timestamp or frame column")
    by = {}
    for r in rows:
        by.setdefault(int(r[ix["id"]]), []).append((tfun(r), r[ix["x"]], r[ix["y"]]))
    gt = {}
    for k, v in by.items():
        a = np.array(sorted(v))
        gt[k] = (a[:, 0], a[:, 1:3])
    return gt


def build_segments(gt: GT, dt: Optional[float] = None, gap: Optional[float] = None):
    """Uniform-grid segments: list of (track_id, xy (L,2)) and the grid step dt used."""
    spac = np.concatenate([np.diff(t) for t, _ in gt.values() if len(t) > 1] or [np.array([0.1])])
    native = float(np.median(spac)) if len(spac) else 0.1
    dt = float(dt) if dt else max(native, 0.1)
    gap = gap or max(2.5 * native, 0.5)
    segs = []
    for k, (t, xy) in sorted(gt.items()):
        if len(t) < 2:
            continue
        cuts = [0] + [i + 1 for i in np.nonzero(np.diff(t) > gap)[0]] + [len(t)]
        for a, b in zip(cuts[:-1], cuts[1:]):
            if b - a < 2:
                continue
            tt = t[a:b]
            grid = np.arange(tt[0], tt[-1] + 1e-9, dt)
            if len(grid) < 3:
                continue
            segs.append((k, np.stack([np.interp(grid, tt, xy[a:b, 0]), np.interp(grid, tt, xy[a:b, 1])], axis=1)))
    return segs, dt


@dataclass
class MotionConfig:
    horizons: Tuple[float, ...] = (0.2, 0.5, 1.0, 2.0, 3.0, 4.0, 6.0)
    dt: Optional[float] = None
    sigma_meas: float = 0.10        # [m] isotropic measurement noise R = sigma_meas^2 I
    sigma_v0: float = 1.0           # [m/s] filter initial velocity std
    filter_sigma_a: float = 1.0     # [m/s^2/sqrt(Hz)] CV filter that produces the states (tracker value)
    burn_in: float = 2.0            # [s] no origins before this age
    stride: float = 0.5             # [s] spacing of prediction origins
    eps: float = 0.05
    test_frac: float = 0.5
    seed: int = 0
    n_boot: int = 30
    models: Tuple[str, ...] = MODELS
    min_gain: float = 0.02          # [nat/sample] held-out gain of ou over cv needed to recommend it
    self_consistent: bool = False   # filter uses the predictor's motion model, iterated to a fixed point
    sc_tol: float = 0.01            # relative parameter change that counts as converged
    sc_max_iter: int = 20


def filter_matrices(model: str, params: Sequence[float], dt: float) -> Tuple[np.ndarray, np.ndarray]:
    """Per-axis 2x2 (F, Q) of the Kalman filter whose motion model is the PREDICTOR of ``model``:
    cv (F_cv, Q_cv(sigma_a)), ou (F_cv, Q_ou(tau_c, sigma)), ou_zero (F_ou, Q_ou)."""
    if model == "cv":
        a, e, qpp, qpv, qvv = (float(v) for v in cv_blocks(dt, params[0]))
    else:
        a, e, qpp, qpv, qvv = (float(v) for v in ou_blocks(dt, params[0], params[1]))
        if model == "ou":
            a, e = float(dt), 1.0
    return np.array([[1.0, a], [0.0, e]]), np.array([[qpp, qpv], [qpv, qvv]])


class MotionData(object):
    """Filtered states of all segments and, per horizon, the prediction origins with their truth.
    The filter's motion model is ``filter_model`` with ``filter_params`` (default: CV with cfg.filter_sigma_a)."""

    def __init__(self, segs, dt, cfg: MotionConfig, filter_model: str = "cv",
                 filter_params: Optional[Sequence[float]] = None):
        self.dt, self.cfg = dt, cfg
        self.filter_model = filter_model
        self.filter_params = list(filter_params) if filter_params is not None else [cfg.filter_sigma_a]
        self.ids = np.array([s[0] for s in segs])
        lens = np.array([len(s[1]) for s in segs])
        N, T = len(segs), int(lens.max())
        clean = np.full((N, T, 2), np.nan)
        for n, (_, xy) in enumerate(segs):
            clean[n, :lens[n]] = xy
        rng = np.random.RandomState(cfg.seed)
        z = clean + cfg.sigma_meas * rng.randn(N, T, 2)
        z = np.where(np.isfinite(clean), z, 0.0)
        # data-independent covariance sequence (same for both axes) and the mean recursion
        R = cfg.sigma_meas ** 2
        F, Q = filter_matrices(filter_model, self.filter_params, dt)
        P = np.diag([R, cfg.sigma_v0 ** 2])
        self.P00, self.P01, self.P11 = np.zeros(T), np.zeros(T), np.zeros(T)
        x = np.zeros((N, 2, 2))             # [track, axis, (p, v)]
        self.p = np.zeros((N, T, 2))
        self.v = np.zeros((N, T, 2))
        for k in range(T):
            if k == 0:
                x[:, :, 0] = z[:, 0, :]
            else:
                x = np.einsum("ij,naj->nai", F, x)
                P = F @ P @ F.T + Q
                S = P[0, 0] + R
                K = P[:, 0] / S
                innov = z[:, k, :] - x[:, :, 0]
                x = x + innov[:, :, None] * K[None, None, :]
                P = P - np.outer(K, P[0, :])
            self.P00[k], self.P01[k], self.P11[k] = P[0, 0], P[0, 1], P[1, 1]
            self.p[:, k, :], self.v[:, k, :] = x[:, :, 0], x[:, :, 1]
        self.clean, self.lens = clean, lens
        # origins per horizon
        stride = max(int(round(cfg.stride / dt)), 1)
        b0 = int(math.ceil(cfg.burn_in / dt))
        self.origins = {}
        for tau in cfg.horizons:
            h = tau / dt
            h0 = int(math.floor(h))
            fr = h - h0
            ns, ks = [], []
            for n in range(N):
                kmax = lens[n] - 1 - int(math.ceil(h))
                for k in range(b0, kmax + 1, stride):
                    ns.append(n)
                    ks.append(k)
            ns, ks = np.array(ns, int), np.array(ks, int)
            if len(ns):
                tr = ((1 - fr) * clean[ns, ks + h0] + fr * clean[ns, np.minimum(ks + h0 + 1, T - 1)]) if fr > 1e-9 \
                    else clean[ns, ks + h0]
            else:
                tr = np.zeros((0, 2))
            self.origins[tau] = {"n": ns, "k": ks, "truth": tr, "p": self.p[ns, ks], "v": self.v[ns, ks],
                                 "P00": self.P00[ks], "P01": self.P01[ks], "P11": self.P11[ks]}

    def predict(self, model: str, params: Sequence[float], tau: float):
        """Predicted mean (M,2) and per-axis variance (M,) of the position at tau."""
        o = self.origins[tau]
        if model == "cv":
            a_mean = a_cov = tau
            qpp = float(cv_blocks(tau, params[0])[2])
        elif model == "ou":
            a_mean = a_cov = tau
            qpp = float(ou_blocks(tau, params[0], params[1])[2])
        else:   # ou_zero
            a_mean = a_cov = float(ou_blocks(tau, params[0], params[1])[0])
            qpp = float(ou_blocks(tau, params[0], params[1])[2])
        mean = o["p"] + a_mean * o["v"]
        var = o["P00"] + 2.0 * a_cov * o["P01"] + a_cov * a_cov * o["P11"] + qpp
        return mean, var

    def split(self, seed: Optional[int] = None, frac: Optional[float] = None):
        rng = np.random.RandomState(self.cfg.seed if seed is None else seed)
        uid = np.unique(self.ids)
        rng.shuffle(uid)
        n_test = int(round((self.cfg.test_frac if frac is None else frac) * len(uid)))
        test_ids = set(uid[:n_test].tolist())
        te = np.array([i in test_ids for i in self.ids])
        return ~te, te


def _horizon_stats(data: MotionData, model, params, tau, seg_w: np.ndarray, eps: float):
    o = data.origins[tau]
    if len(o["n"]) == 0:
        return None
    w = seg_w[o["n"]]
    if w.sum() <= 0:
        return None
    mean, var = data.predict(model, params, tau)
    r2 = np.sum((o["truth"] - mean) ** 2, axis=1)
    ll = -np.log(2.0 * np.pi * var) - r2 / (2.0 * var)
    s = np.sqrt(var)
    W = w.sum()
    return {"n": int(np.count_nonzero(w)), "log_score": float((w * ll).sum() / W),
            "coverage": float((w * (r2 <= var * chi2.ppf(1 - eps, 2))).sum() / W),
            "semi_axis_1sigma": float((w * s).sum() / W),
            "ellipse_radius": float((w * s).sum() / W * math.sqrt(chi2.ppf(1 - eps, 2))),
            "rmse": float(math.sqrt((w * r2).sum() / W))}


def objective(theta, model, data: MotionData, seg_w, taus):
    params = np.exp(np.clip(theta, -9.0, 7.0))
    ll = []
    for tau in taus:
        s = _horizon_stats(data, model, params, tau, seg_w, 0.05)
        if s is not None:
            ll.append(s["log_score"])
    return -float(np.mean(ll)) if ll else 1e9


def fit_model(model: str, data: MotionData, seg_w: np.ndarray, x0: Optional[Sequence[float]] = None,
              extra_start: Optional[Sequence[float]] = None) -> Dict:
    """Maximise the multi-horizon log score.  ``x0``: single start (log parameters); default: a few fixed starts
    (plus ``extra_start``, e.g. the previous iterate: a warm start alone can sit on the flat clipped region)."""
    taus = list(data.cfg.horizons)
    starts = [x0] if x0 is not None else (
        [[math.log(0.3)], [math.log(1.0)]] if model == "cv"
        else [[math.log(2.0), math.log(0.3)], [math.log(5.0), math.log(0.2)], [math.log(1.0), math.log(0.5)]])
    if x0 is None and extra_start is not None:
        starts = starts + [list(extra_start)]
    best = None
    for s0 in starts:
        r = minimize(objective, np.array(s0, float), args=(model, data, seg_w, taus), method="Nelder-Mead",
                     options={"xatol": 1e-3, "fatol": 1e-6, "maxiter": 400})
        if best is None or r.fun < best.fun:
            best = r
    params = np.exp(np.clip(best.x, -9.0, 7.0))
    return {"params": params.tolist(), "theta": best.x.tolist(), "objective": float(-best.fun)}


def evaluate(data: MotionData, model: str, params: Sequence[float], seg_w: np.ndarray) -> Dict[float, Dict]:
    out = {}
    for tau in data.cfg.horizons:
        s = _horizon_stats(data, model, params, tau, seg_w, data.cfg.eps)
        if s is not None:
            out[tau] = s
    return out


def fit_self_consistent(model: str, segs, dt, cfg: MotionConfig, seg_w: np.ndarray):
    """Fixed point of (filter model parameters <- fitted predictor parameters) on the segments weighted by
    ``seg_w``.  Returns (data of the last fit, its fit dict, trace dict).  The data's filter parameters are the ones
    the last fit was made under; ``converged`` means the fit changed them by less than cfg.sc_tol (relative, max over
    parameters).  The first iteration uses the CV filter with cfg.filter_sigma_a."""
    data = MotionData(segs, dt, cfg, "cv", [cfg.filter_sigma_a])
    seq, prev_fit, converged = [], None, False
    for it in range(cfg.sc_max_iter):
        fit = fit_model(model, data, seg_w, extra_start=None if prev_fit is None else prev_fit["theta"])
        params = fit["params"]
        used = list(data.filter_params) if (model == "cv" or it > 0) else None
        seq.append({"iteration": it, "filter_model": data.filter_model, "filter_params": list(data.filter_params),
                    "fitted_params": list(params)})
        rel = max(abs(p - u) / max(abs(u), 1e-12) for p, u in zip(params, used)) if used is not None else float("inf")
        seq[-1]["rel_change"] = None if used is None else float(rel)
        prev_fit = fit
        if rel < cfg.sc_tol:
            converged = True
            break
        if it + 1 < cfg.sc_max_iter:
            # geometric-mean damping (the plain update filter <- fitted can 2-cycle, e.g. 1e-4 <-> 17 when the start
            # is far too large); at a fixed point it is the same thing.  No damping where there is no previous
            # parameter of this model (first OU iteration, which comes from the CV start filter).
            nxt = params if used is None or model != data.filter_model else [
                math.sqrt(max(u, 1e-12) * max(p, 1e-12)) for u, p in zip(used, params)]
            data = MotionData(segs, dt, cfg, model, nxt)
    return data, prev_fit, {"converged": converged, "n_iterations": len(seq), "tol": cfg.sc_tol,
                            "param_names": list(PARAM_NAMES[model]), "sequence": seq}


def calibrate_motion(gt: GT, cfg: Optional[MotionConfig] = None) -> Dict:
    cfg = cfg or MotionConfig()
    segs, dt = build_segments(gt, cfg.dt)
    if not segs:
        raise ValueError("no usable trajectory segments")
    data0 = MotionData(segs, dt, cfg)
    tr, te = data0.split()
    if te.sum() == 0 or tr.sum() == 0:
        tr = te = np.ones(len(segs), bool)
    w_tr, w_te = tr.astype(float), te.astype(float)
    res = {"dt": dt, "n_segments": len(segs), "n_ids": int(len(np.unique(data0.ids))), "n_train_segments": int(tr.sum()),
           "n_test_segments": int(te.sum()), "config": {k: (list(v) if isinstance(v, tuple) else v)
                                                       for k, v in asdict(cfg).items()}, "models": {}}
    if cfg.self_consistent:
        res["self_consistent"] = {}
    rng = np.random.RandomState(cfg.seed + 1)
    datas = {}
    for m in cfg.models:
        if cfg.self_consistent:
            data, fit, trace = fit_self_consistent(m, segs, dt, cfg, w_tr)
            res["self_consistent"][m] = trace
        else:
            data, fit = data0, fit_model(m, data0, w_tr)
        datas[m] = data
        rec = {"param_names": PARAM_NAMES[m], "params": fit["params"], "theta": fit["theta"], "train_objective": fit["objective"],
               "filter": {"model": data.filter_model, "params": list(data.filter_params)},
               "train": evaluate(data, m, fit["params"], w_tr), "test": evaluate(data, m, fit["params"], w_te)}
        tl = [v["log_score"] for v in rec["test"].values()]
        rec["test_mean_log_score"] = float(np.mean(tl)) if tl else float("nan")
        idx = np.nonzero(tr)[0]
        boots = []
        for _ in range(cfg.n_boot):
            pick = rng.choice(idx, len(idx), replace=True)
            w = np.bincount(pick, minlength=len(segs)).astype(float)
            boots.append(fit_model(m, data, w, x0=fit["theta"])["params"])
        if boots:
            b = np.array(boots)
            rec["ci95"] = [[float(np.percentile(b[:, i], 2.5)), float(np.percentile(b[:, i], 97.5))] for i in range(b.shape[1])]
        if m != "cv":
            tc, sg = rec["params"]
            rec["sigma_v_stationary"] = float(sg * math.sqrt(tc / 2.0))
        res["models"][m] = rec
    res["recommended"] = recommend(res, cfg)
    # final fit on all ids for the recommended model (what goes into the config); filter kept as converged
    allw = np.ones(len(segs))
    rm = res["recommended"]["model"]
    res["recommended"]["params_all_data"] = fit_model(rm, datas[rm], allw, x0=res["models"][rm]["theta"])["params"]
    return res


def recommend(res: Dict, cfg: MotionConfig) -> Dict:
    ms = res["models"]
    best = max(ms, key=lambda m: ms[m]["test_mean_log_score"])
    why = "highest held-out mean log score"
    if best != "cv" and "cv" in ms:
        gain = ms[best]["test_mean_log_score"] - ms["cv"]["test_mean_log_score"]
        if gain < cfg.min_gain:
            best, why = "cv", "gain over cv below %.3f nat/sample" % cfg.min_gain
    cov = [v["coverage"] for v in ms[best]["test"].values()]
    return {"model": best, "reason": why, "params": ms[best]["params"], "param_names": list(PARAM_NAMES[best]),
            "test_coverage_min": float(min(cov)) if cov else float("nan"),
            "test_coverage_max": float(max(cov)) if cov else float("nan")}


# ------------------------------------------------------------------ outputs
SNIPPETS = """## Drop-in formulas

Per axis, `beta = 1/tau_c`, `e = exp(-beta*dt)`; the state order is `[px, py, vx, vy]`.

```
a   = (1 - e)/beta
Qvv = sigma^2 (1 - e^2)/(2 beta)
Qpv = sigma^2 (1 - e)^2/(2 beta^2)
Qpp = sigma^2/beta^2 * (dt - 2 (1 - e)/beta + (1 - e^2)/(2 beta))   # series for beta*dt < 1e-3:
                                                                        #   sigma^2 dt^3 (1/3 - x/4 + 7 x^2/60), x = beta*dt
F = [[1,0,a,0],[0,1,0,a],[0,0,e,0],[0,0,0,e]]
Q = [[Qpp,0,Qpv,0],[0,Qpp,0,Qpv],[Qpv,0,Qvv,0],[0,Qpv,0,Qvv]]
```

Prediction from a tracker state `(x, P)` for the adapter:

```
ou      mean = [px + dt*vx, py + dt*vy, vx, vy]   cov = F_cv(dt) P F_cv(dt)^T + Q_ou(dt)   (only the noise term changes)
ou_zero mean = F_ou(dt) x                         cov = F_ou(dt) P F_ou(dt)^T + Q_ou(dt)
cv      mean as ou                                cov = F_cv P F_cv^T + Q_cv(dt, sigma_a)
```

C++ (`cv_filter.h`):

```cpp
inline void ouBlocks(double dt, double tau_c, double sigma, double& a, double& e, double& qpp, double& qpv, double& qvv) {
  const double beta = 1.0 / tau_c, x = beta * dt, s2 = sigma * sigma;
  e = std::exp(-x);
  a = -std::expm1(-x) / beta;
  qvv = s2 * (-std::expm1(-2.0 * x)) / (2.0 * beta);
  qpv = s2 * std::expm1(-x) * std::expm1(-x) / (2.0 * beta * beta);
  qpp = (x < 1e-3) ? s2 * dt * dt * dt * (1.0 / 3.0 - x / 4.0 + 7.0 * x * x / 60.0)
                   : s2 / (beta * beta * beta) * (x - 2.0 * (-std::expm1(-x)) + (-std::expm1(-2.0 * x)) / 2.0);
}
```

Python (`scot_bridge.py`):

```python
def ou_blocks(dt, tau_c, sigma):
    beta = 1.0 / tau_c; x = beta * dt; s2 = sigma * sigma
    e = math.exp(-x); a = -math.expm1(-x) / beta
    qvv = s2 * (-math.expm1(-2 * x)) / (2 * beta)
    qpv = s2 * math.expm1(-x) ** 2 / (2 * beta * beta)
    qpp = (s2 * dt ** 3 * (1 / 3 - x / 4 + 7 * x * x / 60) if x < 1e-3
           else s2 / beta ** 3 * (x - 2 * (-math.expm1(-x)) + (-math.expm1(-2 * x)) / 2))
    return a, e, qpp, qpv, qvv
```
"""


def _filter_desc(res: Dict, model: str) -> str:
    if "self_consistent" in res:
        f = res["models"][model]["filter"]
        tr = res["self_consistent"][model]
        return "self-consistent %s filter (%s, %s after %d iterations)" % (
            f["model"], ", ".join("%.4g" % v for v in f["params"]), "converged" if tr["converged"] else "NOT converged",
            tr["n_iterations"])
    return "filter sigma_a %.2f" % res["config"]["filter_sigma_a"]


def to_yaml(res: Dict, source: str) -> str:
    r = res["recommended"]
    L = ["# Motion model for prediction (generated by scot_bench.calibrate_motion)",
         "# source: %s; dt %.2f s; %d segments (%d train / %d test); sigma_meas %.3f m, %s" % (
             source, res["dt"], res["n_segments"], res["n_train_segments"], res["n_test_segments"],
             res["config"]["sigma_meas"], _filter_desc(res, r["model"])),
         "# %s: %s; held-out coverage per horizon %.3f-%.3f (target %.2f)" % (
             r["model"], r["reason"], r["test_coverage_min"], r["test_coverage_max"], 1 - res["config"]["eps"]),
         "motion_model: %s" % r["model"]]
    for n, v in zip(r["param_names"], r["params_all_data"]):
        L.append("motion_%s: %.5g" % (n, v))
    if r["model"] != "cv":
        tc, sg = r["params_all_data"]
        L.append("# stationary speed std sigma_v = sigma*sqrt(tau_c/2) = %.4f m/s" % (sg * math.sqrt(tc / 2.0)))
    return "\n".join(L) + "\n"


def report_md(res: Dict, source: str, pngs: Sequence[str]) -> str:
    cfg = res["config"]
    L = ["# Motion model calibration", "", "Source `%s`, %d ids / %d segments (%d train, %d test), dt %.2f s, "
         "sigma_meas %.3f m, %s." % (source, res["n_ids"], res["n_segments"], res["n_train_segments"],
                                     res["n_test_segments"], res["dt"], cfg["sigma_meas"],
                                     "self-consistent filter (see below)" if "self_consistent" in res
                                     else "fixed CV filter sigma_a %.2f" % cfg["filter_sigma_a"]), ""]
    r = res["recommended"]
    L += ["**Recommended: `%s`** (%s), parameters %s = %s (fitted on all ids)." % (
        r["model"], r["reason"], r["param_names"], ", ".join("%.4g" % v for v in r["params_all_data"])), ""]
    L += ["## Models (fit on train ids, scores on held-out ids)", "",
          "| model | parameters (train fit) | 95% CI (bootstrap over segments) | held-out mean log score |", "|---|---|---|---|"]
    for m, rec in res["models"].items():
        ci = rec.get("ci95")
        L.append("| %s | %s | %s | %.3f |" % (m, ", ".join("%s=%.4g" % (n, v) for n, v in zip(rec["param_names"], rec["params"])),
                                            "; ".join("%.3g-%.3g" % tuple(c) for c in ci) if ci else "n/a", rec["test_mean_log_score"]))
    if "self_consistent" in res:
        L += ["", "## Self-consistent filter", "",
              "The filter that produces (x, P) uses the predictor's motion model; its parameters are iterated to the "
              "fitted ones (tolerance %.3g, max %d iterations). Iteration 0 uses the CV filter with sigma_a = %.3g." % (
                  cfg["sc_tol"], cfg["sc_max_iter"], cfg["filter_sigma_a"]), ""]
        for m, tr in res["self_consistent"].items():
            L.append("- `%s`: %s after %d iterations. Fitted %s per iteration: %s" % (
                m, "converged" if tr["converged"] else "NOT converged", tr["n_iterations"], tr["param_names"],
                " -> ".join("(" + ", ".join("%.4g" % v for v in q["fitted_params"]) + ")" for q in tr["sequence"])))
    for m, rec in res["models"].items():
        L += ["", "### %s, held-out per horizon" % m, "",
              "| tau [s] | n | log score | coverage (target %.2f) | mean 1-sigma semi-axis [m] | 1-eps ellipse radius [m] | RMSE [m] |" % (1 - cfg["eps"]),
              "|---|---|---|---|---|---|---|"]
        for tau, s in rec["test"].items():
            L.append("| %g | %d | %.3f | %.3f | %.3f | %.3f | %.3f |" % (tau, s["n"], s["log_score"], s["coverage"],
                                                                       s["semi_axis_1sigma"], s["ellipse_radius"], s["rmse"]))
    L += ["", "Position covariance is isotropic here (isotropic R, identical axes), so the 1-sigma semi-axis is the "
          "same on both axes; the ellipse radius is sqrt(chi2_2(1-eps)) times it.",
          "Caveats: simulator pedestrians (social force) are smoother than real ones; the fit is only as good as the "
          "GT dynamics. Origins within a track are correlated, CIs come from a segment bootstrap.", ""]
    L.append(SNIPPETS)
    if pngs:
        L += ["", "## Plots", ""] + ["![%s](%s)" % (p, p) for p in pngs]
    return "\n".join(L) + "\n"


def plot_horizons(res: Dict, path: str) -> bool:
    plt = plots.get_plt()
    if plt is None:
        return False
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.4))
    for m, rec in res["models"].items():
        taus = list(rec["test"])
        axs[0].plot(taus, [rec["test"][t]["log_score"] for t in taus], "o-", label=m)
        axs[1].plot(taus, [rec["test"][t]["coverage"] for t in taus], "o-", label=m)
        axs[2].plot(taus, [rec["test"][t]["semi_axis_1sigma"] for t in taus], "o-", label=m)
    axs[1].axhline(1 - res["config"]["eps"], color="k", ls="--", lw=0.7)
    for ax, yl in zip(axs, ("held-out log score", "coverage of 1-eps region", "mean 1-sigma semi-axis [m]")):
        ax.set_xlabel("horizon tau [s]")
        ax.set_ylabel(yl)
        ax.grid(alpha=0.3)
    axs[0].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return True


def main(argv=None):
    ap = argparse.ArgumentParser(description="Fit pedestrian motion models by multi-horizon predictive likelihood")
    ap.add_argument("--gt", required=True, help="t,id,x,y CSV (gt.csv) or frame,id,x,y (with --fps)")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--fps", type=float, help="frames per second for frame-indexed data (ETH/UCY: 25)")
    d = MotionConfig()
    ap.add_argument("--horizons", type=float, nargs="+", default=list(d.horizons))
    ap.add_argument("--dt", type=float, default=None)
    ap.add_argument("--sigma-meas", type=float, default=d.sigma_meas)
    ap.add_argument("--filter-sigma-a", type=float, default=d.filter_sigma_a,
                    help="fixed CV filter sigma_a; with --self-consistent only the start value")
    ap.add_argument("--self-consistent", action="store_true",
                    help="filter uses the predictor's motion model, iterated to a fixed point (recommended)")
    ap.add_argument("--sc-tol", type=float, default=d.sc_tol)
    ap.add_argument("--sc-max-iter", type=int, default=d.sc_max_iter)
    ap.add_argument("--sigma-v0", type=float, default=d.sigma_v0)
    ap.add_argument("--burn-in", type=float, default=d.burn_in)
    ap.add_argument("--stride", type=float, default=d.stride)
    ap.add_argument("--eps", type=float, default=d.eps)
    ap.add_argument("--test-frac", type=float, default=d.test_frac)
    ap.add_argument("--n-boot", type=int, default=d.n_boot)
    ap.add_argument("--min-gain", type=float, default=d.min_gain)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args(argv)
    if os.path.isdir(a.out_dir) and os.listdir(a.out_dir):
        sys.exit("output dir %s exists and is not empty" % a.out_dir)
    cfg = MotionConfig(horizons=tuple(a.horizons), dt=a.dt, sigma_meas=a.sigma_meas, sigma_v0=a.sigma_v0,
                       filter_sigma_a=a.filter_sigma_a, burn_in=a.burn_in, stride=a.stride, eps=a.eps,
                       test_frac=a.test_frac, seed=a.seed, n_boot=a.n_boot, min_gain=a.min_gain,
                       self_consistent=a.self_consistent, sc_tol=a.sc_tol, sc_max_iter=a.sc_max_iter)
    res = calibrate_motion(load_trajectories(a.gt, a.fps), cfg)
    os.makedirs(a.out_dir, exist_ok=True)
    png = "motion_horizons.png" if plot_horizons(res, os.path.join(a.out_dir, "motion_horizons.png")) else None
    src = os.path.basename(a.gt)
    y = to_yaml(res, src)
    open(os.path.join(a.out_dir, "motion.yaml"), "w").write(y)
    open(os.path.join(a.out_dir, "motion_report.md"), "w").write(report_md(res, src, [png] if png else []))
    json.dump(res, open(os.path.join(a.out_dir, "motion.json"), "w"), indent=1,
              default=lambda o: o.tolist() if isinstance(o, np.ndarray) else float(o))
    if "self_consistent" in res:
        for m, tr in res["self_consistent"].items():
            print("# self-consistent %s: %s after %d iterations: %s" % (
                m, "converged" if tr["converged"] else "NOT converged", tr["n_iterations"],
                " -> ".join("(" + ", ".join("%.4g" % v for v in q["fitted_params"]) + ")" for q in tr["sequence"])))
    print(y)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
