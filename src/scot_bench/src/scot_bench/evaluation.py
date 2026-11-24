"""Tracker evaluation against GT: MOT metrics and predictive-calibration metrics."""
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.stats import chi2

from .io_csv import GT, TrackerFrames, gt_at
from .mot import compute_mot
from .predictive import score_prediction


@dataclass
class EvalConfig:
    match_thr: float = 0.5                 # [m] gate for MOT matching
    min_existence: float = 0.5             # tracks below this are not evaluated
    horizons: Tuple[float, ...] = (0.0, 0.5, 1.0, 1.5, 2.0)
    sigma_a: float = 1.0                   # [m/s^2/sqrt(Hz)] must equal the tracker's value
    eps: float = 0.05                      # risk level: coverage of the (1-eps) HDR
    n_mc: int = 4000
    seed: int = 0
    mot_backend: str = "auto"
    max_gt_gap: float = 1.0                # [s] GT sampling gaps larger than this count as absent


class PredTable(object):
    """Column store of per-(frame, track, tau) predictive scores."""
    COLS = ("t", "track_id", "gt_id", "tau", "nees", "nll", "covered", "area", "n_modes")

    def __init__(self, rows: Optional[List[tuple]] = None):
        rows = rows or []
        self.cols = {c: np.array([r[i] for r in rows]) for i, c in enumerate(self.COLS)}
        if not rows:
            self.cols = {c: np.zeros(0) for c in self.COLS}

    def __len__(self):
        return len(self.cols["t"])

    def select(self, mask: np.ndarray) -> "PredTable":
        p = PredTable()
        p.cols = {c: v[mask] for c, v in self.cols.items()}
        return p

    def __getitem__(self, k):
        return self.cols[k]


@dataclass
class EvalResult:
    mot: dict
    table: PredTable
    config: EvalConfig
    n_frames: int = 0


def best_mode(rec: dict) -> dict:
    return max(rec["modes"], key=lambda m: m["weight"])


def build_frames(gt: GT, trk: TrackerFrames, cfg: EvalConfig) -> Tuple[List[dict], List[List[dict]]]:
    frames, kept = [], []
    gids = sorted(gt)
    for t, tracks in zip(trk.times, trk.tracks):
        pos = [gt_at(gt, g, t, cfg.max_gt_gap)[0] for g in gids]
        present = [(g, p) for g, p in zip(gids, pos) if not np.isnan(p).any()]
        ok = [r for r in tracks if r["existence"] >= cfg.min_existence]
        frames.append({
            "t": t,
            "gt_ids": [g for g, _ in present],
            "gt_xy": np.array([p for _, p in present]).reshape(-1, 2),
            "trk_ids": [r["track_id"] for r in ok],
            "trk_xy": np.array([best_mode(r)["x"][:2] for r in ok]).reshape(-1, 2),
        })
        kept.append(ok)
    return frames, kept


def evaluate(gt: GT, trk: TrackerFrames, cfg: Optional[EvalConfig] = None) -> EvalResult:
    cfg = cfg or EvalConfig()
    frames, kept = build_frames(gt, trk, cfg)
    mot = compute_mot(frames, cfg.match_thr, cfg.mot_backend)
    rng = np.random.RandomState(cfg.seed)
    rows = []
    for fr, tracks, m in zip(frames, kept, mot["matches"]):
        by_id = {r["track_id"]: r for r in tracks}
        for tid, g in m.items():
            rec = by_id[tid]
            for tau in cfg.horizons:
                z = gt_at(gt, g, fr["t"] + tau, cfg.max_gt_gap)[0]
                if np.isnan(z).any():
                    continue
                s = score_prediction(rec["modes"], z, tau, cfg.sigma_a, cfg.eps, rng, cfg.n_mc)
                rows.append((fr["t"], tid, g, tau, s["nees"], s["nll"], float(s["covered"]), s["area"], s["n_modes"]))
    return EvalResult(mot=mot, table=PredTable(rows), config=cfg, n_frames=len(frames))


def summarize_predictive(table: PredTable, cfg: EvalConfig) -> Dict[float, dict]:
    """Per horizon: n, mean NEES with a chi2 interval (assumes independent samples; consecutive
    frames are correlated, so the interval is optimistic), fraction of NEES inside the two-sided
    95% chi2 gate (calibrated => ~0.95), mean NLL, coverage of the 1-eps HDR, mean/median area."""
    out = {}
    for tau in cfg.horizons:
        m = np.isclose(table["tau"], tau)
        n = int(m.sum())
        if n == 0:
            out[tau] = {"n": 0}
            continue
        ne = table["nees"][m]
        lo = float(chi2.ppf(0.025, 2 * n) / n)
        hi = float(chi2.ppf(0.975, 2 * n) / n)
        out[tau] = {"n": n, "mean_nees": float(ne.mean()), "nees_ci95": (lo, hi),
                    "frac_nees_le_chi2_95": float(np.mean(ne <= chi2.ppf(0.95, 2))),
                    "mean_nll": float(table["nll"][m].mean()),
                    "coverage": float(table["covered"][m].mean()), "nominal_coverage": 1.0 - cfg.eps,
                    "mean_area_m2": float(table["area"][m].mean()),
                    "median_area_m2": float(np.median(table["area"][m]))}
    return out


def event_mask(table: PredTable, events: Sequence, pre: float = 1.0, post: float = 3.0,
               post_default: float = 2.0) -> np.ndarray:
    """Rows (prediction issue time t, gt id) inside an event window [t_event - pre, t_sep + post]."""
    mask = np.zeros(len(table), dtype=bool)
    for e in events:
        t1 = (e.t_separate if e.t_separate is not None else e.t + post_default) + post
        for g in (e.ped_a, e.ped_b):
            mask |= (table["gt_id"] == g) & (table["t"] >= e.t - pre) & (table["t"] <= t1)
    return mask


def event_aligned(table: PredTable, events: Sequence, tau: float, window: Tuple[float, float] = (-2.0, 4.0),
                  bin_w: float = 0.5, align: str = "separate", eps: float = 0.05) -> dict:
    """Aggregate rows at horizon ``tau`` over time relative to each event (t - t_ref, t = prediction
    issue time; t_ref = separation time or closest-approach time). Rows of both pedestrians of an
    event count; overlapping events can contribute the same row twice."""
    edges = np.arange(window[0], window[1] + 1e-9, bin_w)
    nb = len(edges) - 1
    acc = {k: [[] for _ in range(nb)] for k in ("nees", "nll", "covered", "area")}
    sel = np.isclose(table["tau"], tau)
    for e in events:
        t_ref = e.t_separate if (align == "separate" and e.t_separate is not None) else e.t
        for g in (e.ped_a, e.ped_b):
            m = sel & (table["gt_id"] == g)
            rel = table["t"][m] - t_ref
            b = np.floor((rel - window[0]) / bin_w).astype(int)
            vals = {k: table[k][m] for k in acc}
            for idx in np.nonzero((b >= 0) & (b < nb))[0]:
                for k in acc:
                    acc[k][b[idx]].append(vals[k][idx])
    res = {"t_rel": (edges[:-1] + edges[1:]) / 2.0, "n": np.array([len(v) for v in acc["nees"]]),
           "nominal_coverage": 1.0 - eps}
    for k, name in (("nees", "mean_nees"), ("nll", "mean_nll"), ("covered", "coverage"), ("area", "mean_area_m2")):
        res[name] = np.array([np.mean(v) if len(v) else np.nan for v in acc[k]])
    return res
