"""Predictive-distribution scores for CV tracker outputs.

A tracker mode (weight w, x=[px,py,vx,vy], P) valid at time t is propagated to t+tau with the
exact white-noise-acceleration CV model (same Q as DOA ``umap/scot/cv_filter.h``,
sigma_a in m/s^2/sqrt(Hz)) and the 2D position marginal is scored against the true position at t+tau.

  NEES      single mode (highest weight): (z-mu)^T S^-1 (z-mu); calibrated => chi2(2), mean 2.
  NLL       mixture negative log-likelihood of the true position (log score).
  coverage  truth lies in the (1-eps) highest-density region of the position mixture.
  area      area of that region [m^2] (sharpness).
"""
import math
from typing import List, Optional, Sequence

import numpy as np
from scipy.stats import chi2

LOG2PI = math.log(2.0 * math.pi)


def cv_F(tau: float) -> np.ndarray:
    F = np.eye(4)
    F[0, 2] = F[1, 3] = tau
    return F


def cv_Q(tau: float, sigma_a: float) -> np.ndarray:
    q = sigma_a * sigma_a
    Q = np.zeros((4, 4))
    Q[0, 0] = Q[1, 1] = q * tau ** 3 / 3.0
    Q[0, 2] = Q[2, 0] = Q[1, 3] = Q[3, 1] = q * tau ** 2 / 2.0
    Q[2, 2] = Q[3, 3] = q * tau
    return Q


def propagate(x: np.ndarray, P: np.ndarray, tau: float, sigma_a: float):
    if tau == 0.0:
        return np.asarray(x, float), np.asarray(P, float)
    F = cv_F(tau)
    return F @ x, F @ P @ F.T + cv_Q(tau, sigma_a)


def position_marginal(x: np.ndarray, P: np.ndarray):
    return np.asarray(x[:2], float), np.asarray(P[:2, :2], float)


def _sym(S: np.ndarray) -> np.ndarray:
    S = 0.5 * (S + S.T)
    return S + 1e-12 * np.eye(2)


def nees(z: np.ndarray, mu: np.ndarray, S: np.ndarray) -> float:
    d = z - mu
    return float(d @ np.linalg.solve(_sym(S), d))


def gauss_logpdf(z: np.ndarray, mu: np.ndarray, S: np.ndarray) -> np.ndarray:
    """log N(z; mu, S) for z of shape (..., 2)."""
    S = _sym(S)
    d = np.asarray(z, float) - mu
    Si = np.linalg.inv(S)
    m = np.einsum("...i,ij,...j->...", d, Si, d)
    return -0.5 * (m + np.linalg.slogdet(S)[1] + 2 * LOG2PI)


def mixture_logpdf(z: np.ndarray, mus: List[np.ndarray], Ss: List[np.ndarray], ws: Sequence[float]) -> np.ndarray:
    comps = np.stack([math.log(max(w, 1e-300)) + gauss_logpdf(z, m, S) for m, S, w in zip(mus, Ss, ws)], axis=0)
    mx = comps.max(axis=0)
    return mx + np.log(np.exp(comps - mx).sum(axis=0))


def mixture_sample(mus, Ss, ws, n: int, rng: np.random.RandomState) -> np.ndarray:
    w = np.asarray(ws, float)
    w = w / w.sum()
    k = rng.choice(len(w), size=n, p=w)
    out = np.empty((n, 2))
    for j in range(len(w)):
        idx = np.nonzero(k == j)[0]
        if len(idx):
            L = np.linalg.cholesky(_sym(Ss[j]))
            out[idx] = mus[j] + rng.randn(len(idx), 2) @ L.T
    return out


def hdr_threshold_area(mus, Ss, ws, eps: float, rng: np.random.RandomState, n_mc: int = 4000):
    """Density threshold c with P(p(X) >= c) = 1-eps and the area of {p >= c}.
    One Gaussian: exact (ellipse). Mixture: Monte Carlo from the mixture itself; the area is the
    unbiased importance estimate mean(1{p_i>=c} / p_i)."""
    if len(mus) == 1:
        q = float(chi2.ppf(1.0 - eps, 2))
        S = _sym(Ss[0])
        c = float(np.exp(gauss_logpdf(mus[0], mus[0], S) - 0.5 * q))
        return c, math.pi * q * math.sqrt(float(np.linalg.det(S)))
    z = mixture_sample(mus, Ss, ws, n_mc, rng)
    lp = mixture_logpdf(z, mus, Ss, ws)
    c_log = float(np.quantile(lp, eps))
    inside = lp >= c_log
    area = float(np.mean(np.where(inside, np.exp(-lp), 0.0)))
    return math.exp(c_log), area


def score_prediction(modes: List[dict], truth_xy: np.ndarray, tau: float, sigma_a: float, eps: float,
                     rng: np.random.RandomState, n_mc: int = 4000) -> dict:
    """modes: list of dict(weight, x (4,), P (4,4)) of one track at one time."""
    ws = np.array([m["weight"] for m in modes], float)
    ws = ws / ws.sum()
    mus, Ss = [], []
    for m in modes:
        x, P = propagate(m["x"], m["P"], tau, sigma_a)
        mu, S = position_marginal(x, P)
        mus.append(mu)
        Ss.append(S)
    best = int(np.argmax(ws))
    n_best = nees(truth_xy, mus[best], Ss[best])
    nll = -float(mixture_logpdf(truth_xy, mus, Ss, ws))
    c, area = hdr_threshold_area(mus, Ss, ws, eps, rng, n_mc)
    if len(mus) == 1:
        covered = n_best <= float(chi2.ppf(1.0 - eps, 2))
    else:
        covered = bool(mixture_logpdf(truth_xy, mus, Ss, ws) >= math.log(c))
    return {"nees": n_best, "nll": nll, "covered": bool(covered), "area": area, "n_modes": len(modes)}
