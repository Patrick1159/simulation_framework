"""Small statistics helpers shared by the calibration and episode tools (numpy/scipy only)."""
import math
from typing import Dict, Optional, Sequence, Tuple

import numpy as np
from scipy.stats import chi2, norm, rankdata


def wilson_ci(k, n, conf: float = 0.95) -> Tuple[float, float]:
    """Wilson score interval for a binomial proportion k/n (n = 0 -> (0, 1))."""
    if n <= 0:
        return (0.0, 1.0)
    z = norm.ppf(0.5 + conf / 2.0)
    p = float(k) / n
    den = 1.0 + z * z / n
    c = (p + z * z / (2.0 * n)) / den
    h = z * math.sqrt(p * (1.0 - p) / n + z * z / (4.0 * n * n)) / den
    return (max(0.0, c - h), min(1.0, c + h))


def poisson_ci(k, conf: float = 0.95) -> Tuple[float, float]:
    """Exact (Garwood) interval for a Poisson mean given one count k."""
    a = 1.0 - conf
    lo = 0.0 if k <= 0 else 0.5 * chi2.ppf(a / 2.0, 2 * k)
    hi = 0.5 * chi2.ppf(1.0 - a / 2.0, 2 * (k + 1))
    return (float(lo), float(hi))


def auc_score(pos: np.ndarray, neg: np.ndarray) -> float:
    """P(score_pos > score_neg) + 0.5 P(tie) (Mann-Whitney U / (n_pos n_neg)). NaN if a class is empty."""
    pos = np.asarray(pos, float).ravel()
    neg = np.asarray(neg, float).ravel()
    if len(pos) == 0 or len(neg) == 0:
        return float("nan")
    r = rankdata(np.concatenate([pos, neg]))
    u = r[:len(pos)].sum() - len(pos) * (len(pos) + 1) / 2.0
    return float(u / (len(pos) * len(neg)))


def reliability(p: np.ndarray, y: np.ndarray, n_bins: int = 10, strategy: str = "uniform",
                conf: float = 0.95) -> Dict:
    """Reliability diagram data. p: predicted probabilities in [0, 1]; y: 0/1 outcomes.

    Returns dict with per-bin arrays (n, mean_p, freq, ci_lo, ci_hi) for non-empty bins, plus
    ece (count-weighted |freq - mean_p|), brier and n. ``strategy``: 'uniform' bin edges on
    [0, 1] or 'quantile' (equal counts).
    """
    p = np.asarray(p, float).ravel()
    y = np.asarray(y, float).ravel()
    ok = np.isfinite(p) & np.isfinite(y)
    p, y = np.clip(p[ok], 0.0, 1.0), y[ok]
    if len(p) == 0:
        return {"n": 0, "bins": [], "ece": float("nan"), "brier": float("nan")}
    if strategy == "quantile":
        edges = np.unique(np.quantile(p, np.linspace(0.0, 1.0, n_bins + 1)))
        if len(edges) < 2:
            edges = np.array([0.0, 1.0])
        edges[0], edges[-1] = 0.0, 1.0
    else:
        edges = np.linspace(0.0, 1.0, n_bins + 1)
    idx = np.clip(np.searchsorted(edges, p, side="right") - 1, 0, len(edges) - 2)
    bins = []
    ece = 0.0
    for b in range(len(edges) - 1):
        m = idx == b
        n = int(m.sum())
        if n == 0:
            continue
        mp, fr = float(p[m].mean()), float(y[m].mean())
        lo, hi = wilson_ci(int(round(y[m].sum())), n, conf)
        bins.append({"lo": float(edges[b]), "hi": float(edges[b + 1]), "n": n, "mean_p": mp, "freq": fr,
                     "ci_lo": lo, "ci_hi": hi})
        ece += n * abs(fr - mp)
    return {"n": int(len(p)), "bins": bins, "ece": float(ece / len(p)), "brier": float(np.mean((p - y) ** 2))}


def gauss_fit(x: np.ndarray) -> Tuple[float, float]:
    """Mean and unbiased standard deviation (sd = NaN for fewer than 2 samples)."""
    x = np.asarray(x, float).ravel()
    if len(x) == 0:
        return (float("nan"), float("nan"))
    return (float(x.mean()), float(x.std(ddof=1)) if len(x) > 1 else float("nan"))


def block_ids(t: np.ndarray, run: np.ndarray, block_s: float) -> np.ndarray:
    """Integer cluster id per sample from (run index, time block) for block bootstrapping."""
    t = np.asarray(t, float)
    run = np.asarray(run, int)
    key = run.astype(np.int64) * 1000003 + np.floor(t / max(block_s, 1e-9)).astype(np.int64)
    _, inv = np.unique(key, return_inverse=True)
    return inv


def bootstrap_blocks(rng: np.random.RandomState, groups: np.ndarray) -> np.ndarray:
    """Sample indices of a cluster bootstrap: draw whole groups with replacement."""
    n_g = int(groups.max()) + 1 if len(groups) else 0
    if n_g == 0:
        return np.zeros(0, dtype=int)
    order = np.argsort(groups, kind="stable")
    starts = np.searchsorted(groups[order], np.arange(n_g))
    ends = np.searchsorted(groups[order], np.arange(n_g), side="right")
    pick = rng.randint(0, n_g, size=n_g)
    parts = [order[starts[g]:ends[g]] for g in pick]
    return np.concatenate(parts) if parts else np.zeros(0, dtype=int)
