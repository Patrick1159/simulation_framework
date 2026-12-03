"""Tracker evaluation against GT: MOT metrics (the predictive-calibration scoring was removed 2026-12-02: nothing read it)."""
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from .io_csv import GT, TrackerFrames, gt_at
from .mot import compute_mot


@dataclass
class EvalConfig:
    match_thr: float = 0.5                 # [m] gate for MOT matching
    min_existence: float = 0.5             # tracks below this are not evaluated
    mot_backend: str = "auto"
    max_gt_gap: float = 1.0                # [s] GT sampling gaps larger than this count as absent


@dataclass
class EvalResult:
    mot: dict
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
    frames, _ = build_frames(gt, trk, cfg)
    mot = compute_mot(frames, cfg.match_thr, cfg.mot_backend)
    return EvalResult(mot=mot, config=cfg, n_frames=len(frames))
