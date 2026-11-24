"""Detection <-> ground-truth association used by the calibration and episode tools.

Per frame: Hungarian assignment between the (odom-frame) detection centroids and the GT pedestrian
positions interpolated to the frame stamp, with a hard distance gate. Pure numpy/scipy.
"""
from typing import Dict, List, Optional, Sequence

import numpy as np
from scipy.optimize import linear_sum_assignment

from .io_csv import GT, DetFrame, gt_at


def match_frame(det_xy: np.ndarray, gt_ids: Sequence[int], gt_xy: np.ndarray, gate: float) -> Dict[int, int]:
    """Hungarian match; returns {detection index -> gt id} for pairs closer than ``gate``."""
    det_xy = np.asarray(det_xy, float).reshape(-1, 2)
    gt_xy = np.asarray(gt_xy, float).reshape(-1, 2)
    if len(det_xy) == 0 or len(gt_xy) == 0:
        return {}
    D = np.linalg.norm(det_xy[:, None, :] - gt_xy[None, :, :], axis=2)
    big = 1e6
    C = np.where(D <= gate, D, big)
    r, c = linear_sum_assignment(C)
    return {int(i): int(gt_ids[j]) for i, j in zip(r, c) if D[i, j] <= gate}


def gt_snapshot(gt: GT, t: float, max_gap: float = 1.0):
    """(ids, xy) of all GT pedestrians present at time t."""
    ids, xy = [], []
    for g in sorted(gt):
        p = gt_at(gt, g, t, max_gap)[0]
        if not np.isnan(p).any():
            ids.append(g)
            xy.append(p)
    return ids, np.array(xy).reshape(-1, 2)


def match_run(gt: GT, frames: Sequence[DetFrame], gate: float, min_z: Optional[float] = None,
              max_gap: float = 1.0) -> List[Dict[int, int]]:
    """Per frame {detection index -> gt id}. Detections with non-finite position (or odom z below
    ``min_z``) never match (they are not seen by the tracker either)."""
    out = []
    for fr in frames:
        ids, xy = gt_snapshot(gt, fr.t, max_gap)
        ok = np.isfinite(fr.odom).all(axis=1)
        if min_z is not None:
            ok &= fr.odom[:, 2] >= min_z
        idx = np.nonzero(ok)[0]
        m = match_frame(fr.odom[idx, :2], ids, xy, gate)
        out.append({int(idx[i]): g for i, g in m.items()})
    return out


def det_gt_map(frames: Sequence[DetFrame], matches: Sequence[Dict[int, int]]) -> Dict[float, Dict[int, int]]:
    """{frame stamp -> {det_id (box id) -> gt id}} (unmatched detections absent)."""
    return {fr.t: {int(fr.ids[i]): g for i, g in m.items()} for fr, m in zip(frames, matches)}
