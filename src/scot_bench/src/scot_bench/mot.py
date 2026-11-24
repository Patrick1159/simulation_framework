"""CLEAR-MOT (MOTA, MOTP, ID switches) and IDF1 on per-frame point detections.

A frame is a dict(t, gt_ids, gt_xy (G,2), trk_ids, trk_xy (T,2)). Matching: Euclidean distance
with a hard threshold; previous correspondences that still hold are kept first (CLEAR-MOT), the
rest are matched by Hungarian. ``backend``: 'own', 'motmetrics' or 'auto' (motmetrics if
importable, otherwise own). The per-frame correspondence used downstream always comes from the
own implementation.
"""
from typing import Dict, List, Optional

import numpy as np
from scipy.optimize import linear_sum_assignment

try:  # optional dependency
    import motmetrics as _mm  # type: ignore
except Exception:  # pragma: no cover - depends on environment
    _mm = None


def have_motmetrics() -> bool:
    return _mm is not None


def _dist(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    if len(a) == 0 or len(b) == 0:
        return np.zeros((len(a), len(b)))
    return np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2)


def clear_mot(frames: List[dict], thr: float) -> dict:
    corr = {}        # gt id -> track id (persistent correspondence)
    last_match = {}  # gt id -> last matched track id
    fp = fn = idsw = n_gt = n_match = 0
    dist_sum = 0.0
    matches = []     # per frame: dict track_id -> gt_id
    # IDF1 accumulators: overlap[(g, t)] frames with distance < thr
    overlap = {}
    gt_count = {}
    trk_count = {}
    for fr in frames:
        gids, tids = list(fr["gt_ids"]), list(fr["trk_ids"])
        D = _dist(np.asarray(fr["gt_xy"], float).reshape(-1, 2), np.asarray(fr["trk_xy"], float).reshape(-1, 2))
        n_gt += len(gids)
        for g in gids:
            gt_count[g] = gt_count.get(g, 0) + 1
        for t in tids:
            trk_count[t] = trk_count.get(t, 0) + 1
        for i, g in enumerate(gids):
            for j, t in enumerate(tids):
                if D[i, j] < thr:
                    overlap[(g, t)] = overlap.get((g, t), 0) + 1
        m = {}
        used_g, used_t = set(), set()
        for i, g in enumerate(gids):
            t = corr.get(g)
            if t is not None and t in tids:
                j = tids.index(t)
                if D[i, j] < thr and t not in used_t:
                    m[g] = t
                    used_g.add(i)
                    used_t.add(j)
        rem_g = [i for i in range(len(gids)) if i not in used_g]
        rem_t = [j for j in range(len(tids)) if j not in used_t]
        if rem_g and rem_t:
            sub = D[np.ix_(rem_g, rem_t)]
            cost = np.where(sub < thr, sub, 1e6)
            r, c = linear_sum_assignment(cost)
            for a, b in zip(r, c):
                if sub[a, b] < thr:
                    m[gids[rem_g[a]]] = tids[rem_t[b]]
        for g, t in m.items():
            i, j = gids.index(g), tids.index(t)
            dist_sum += D[i, j]
            if g in last_match and last_match[g] != t:
                idsw += 1
            last_match[g] = t
            corr[g] = t
        n_match += len(m)
        fp += len(tids) - len(m)
        fn += len(gids) - len(m)
        matches.append({t: g for g, t in m.items()})
    mota = 1.0 - (fn + fp + idsw) / n_gt if n_gt else float("nan")
    motp = dist_sum / n_match if n_match else float("nan")
    # IDF1: best one-to-one assignment of GT ids to track ids maximising IDTP
    gl, tl = sorted(gt_count), sorted(trk_count)
    idtp = 0
    if gl and tl:
        M = np.zeros((len(gl), len(tl)))
        for (g, t), v in overlap.items():
            M[gl.index(g), tl.index(t)] = v
        r, c = linear_sum_assignment(-M)
        idtp = int(M[r, c].sum())
    n_trk = sum(trk_count.values())
    idfn, idfp = n_gt - idtp, n_trk - idtp
    den = 2 * idtp + idfp + idfn
    return {"mota": mota, "motp_m": motp, "idsw": idsw, "fp": fp, "fn": fn, "n_gt": n_gt,
            "n_match": n_match, "idf1": (2.0 * idtp / den) if den else float("nan"),
            "idp": idtp / n_trk if n_trk else float("nan"), "idr": idtp / n_gt if n_gt else float("nan"),
            "matches": matches, "backend": "own"}


def motmetrics_summary(frames: List[dict], thr: float) -> dict:
    if _mm is None:
        raise RuntimeError("motmetrics not installed")
    acc = _mm.MOTAccumulator(auto_id=True)
    for fr in frames:
        D = _dist(np.asarray(fr["gt_xy"], float).reshape(-1, 2), np.asarray(fr["trk_xy"], float).reshape(-1, 2))
        D = np.where(D < thr, D, np.nan)
        acc.update(list(fr["gt_ids"]), list(fr["trk_ids"]), D)
    mh = _mm.metrics.create()
    s = mh.compute(acc, metrics=["mota", "motp", "idf1", "num_switches", "num_false_positives",
                                 "num_misses"], name="x").iloc[0]
    return {"mota": float(s["mota"]), "motp_m": float(s["motp"]), "idf1": float(s["idf1"]),
            "idsw": int(s["num_switches"]), "fp": int(s["num_false_positives"]), "fn": int(s["num_misses"])}


def compute_mot(frames: List[dict], thr: float = 0.5, backend: str = "auto") -> dict:
    res = clear_mot(frames, thr)
    use_mm = (backend == "motmetrics") or (backend == "auto" and _mm is not None)
    if use_mm:
        res.update(motmetrics_summary(frames, thr))
        res["backend"] = "motmetrics"
    return res
