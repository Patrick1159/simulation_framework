"""Perception-to-planner latency chain per ground-truth pedestrian (pure numpy; no ROS).

For every GT pedestrian the chain starts at its FIRST VISIBLE frame (FOV, range, not occluded; the
caller supplies ``visible_at``) at or after ``max(t_min, motion onset)`` and lists when each stage first reacted to it
(2026-11-08: a pedestrian that stands still in view cannot be a mover yet; the latency of the mover chain is measured from
the moment it is both visible and moving. ``t_onset[pid]`` = first GT time at which its speed from POSITION differences
exceeds a small floor, see :func:`motion_onsets`; without ``t_onset`` the chain starts at the first visible frame as before.
``rec["t_fov_entry"]`` keeps the plain first visible frame, ``rec["n_det_before_onset"]`` /
``rec["n_track_before_onset"]`` count detections / published tracks at the pedestrian's GT position before its onset)

    t_entry -> first detection -> first published track (/scot/tracks, any status)
            -> first published CONFIRMED/COASTING track -> first planner obstacle (/doa_obstacles_tmpc)

A stage "reacts" when one of its items lies within ``tol`` metres of the GT position at the item's
time (nearest-neighbour, no identity: this is a latency chain, MOT does the identity bookkeeping).
All times are in the same clock (sensor stamps in simulation; planner messages carry the adapter's
``now``, which is the same sim clock). Values are returned both absolute and relative to t_entry.

Input arrays:
  gt[pid]   = (t (K,), xy (K,2))                  GT samples, sorted
  det       = (t (M,), xy (M,2))                  all detections (sentinel rows removed)
  frames    = (F,) sorted unique detection-frame stamps (the perception frame clock)
  trk       = dict(t, xy, status, mover)          every published track row (first mode)
  obs       = (t (O,), xy (O,2))                  every planner obstacle
  visible_at(pid, t_array) -> bool mask           first-visible test
"""
import numpy as np

MOVE_SPEED_FLOOR = 0.05   # [m/s] a pedestrian "moves" when its speed from GT POSITION differences exceeds this (the scene node's own walking gate)

STATUS_TENTATIVE, STATUS_CONFIRMED, STATUS_COASTING = 0, 1, 2
STAGES = ("detection", "track_published", "track_confirmed_published", "track_mover_published", "planner_obstacle")


def _gt_at(gt, pid, t):
    tt, xy = gt[pid]
    return np.stack([np.interp(t, tt, xy[:, 0]), np.interp(t, tt, xy[:, 1])], axis=-1)


def _first_near(t, xy, mask, gt, pid, t0, tol):
    """First time >= t0 of an item (with mask) within tol of the GT position of pid, else None."""
    t = np.asarray(t, float)
    sel = np.nonzero(mask & (t >= t0 - 1e-9))[0]
    if len(sel) == 0:
        return None
    d = np.hypot(*(np.asarray(xy, float)[sel] - _gt_at(gt, pid, t[sel])).T)
    ok = np.nonzero(d <= tol)[0]
    return float(t[sel][ok[0]]) if len(ok) else None


def _det_hit(det, gt, pid, f, tol):
    dt, dxy = det
    m = np.abs(np.asarray(dt, float) - f) < 1e-6
    return bool(m.any() and np.hypot(*(np.asarray(dxy, float).reshape(-1, 2)[m] - _gt_at(gt, pid, f)).T).min() <= tol)


def motion_onsets(gt, floor=MOVE_SPEED_FLOOR, half_window=0.1):
    """pid -> first GT time at which the speed from position differences (central, +-half_window s) exceeds ``floor``
    (the velocity columns of old gt.csv files were the PLANNED velocity, also while the pedestrian stood still); None if it never moves.
    A pedestrian already moving at the first GT sample has its first sample time as onset (the true onset lies before the recording)."""
    from .io_csv import gt_speed_from_positions
    out = {}
    for pid, (t, xy) in gt.items():
        sp, _ = gt_speed_from_positions(t, xy, half_window)
        k = np.nonzero(sp > floor)[0]
        out[pid] = float(np.asarray(t)[k[0]]) if len(k) else None
    return out


def latency_chain(gt, det, frames, trk, obs, visible_at, t_min=-np.inf, tol_det=0.6, tol_trk=0.8, t_onset=None):
    out = {}
    frames = np.asarray(frames, float)
    frames_all = frames
    frames = frames[frames >= t_min]
    dt, dxy = det
    trk_t = np.asarray(trk["t"], float)
    trk_status = np.asarray(trk["status"], int)
    trk_mover = np.asarray(trk["mover"], bool)
    trk_all = np.ones(len(trk_t), bool)
    for pid in sorted(gt):
        rec = {"t_entry": None, "t_fov_entry": None, "t_onset": None,
               "range_note": "first visible frame at or after the motion onset", "n_visible_frames": 0, "det_hit_rate": None}
        vis_all = visible_at(pid, frames) if len(frames) else np.zeros(0, bool)
        if vis_all.any():
            rec["t_fov_entry"] = float(frames[np.nonzero(vis_all)[0][0]])
        onset = None if t_onset is None else t_onset.get(pid)
        rec["t_onset"] = onset
        vis = vis_all & (frames >= onset - 1e-9) if (t_onset is not None and onset is not None) else (
            vis_all if t_onset is None else np.zeros(len(frames), bool))     # never moves: no chain
        rec["n_visible_frames"] = int(vis.sum())
        if onset is not None:     # proof that nothing reacted to a pedestrian that has not moved yet (all frames, also before t_min)
            fb = frames_all[frames_all < onset - 1e-9]
            rec["n_det_before_onset"] = int(sum(1 for f in fb if _det_hit(det, gt, pid, f, tol_det)))
            m = trk_t < onset - 1e-9
            rec["n_track_before_onset"] = int((np.hypot(*(np.asarray(trk["xy"], float).reshape(-1, 2)[m] - _gt_at(gt, pid, trk_t[m])).T)
                                               <= tol_trk).sum()) if m.any() else 0
        if not vis.any():
            out[pid] = rec
            continue
        t_entry = float(frames[np.nonzero(vis)[0][0]])
        rec["t_entry"] = t_entry
        # detection hit rate over the visible frames (a hit = a detection within tol_det at the frame stamp)
        hits = 0
        dt = np.asarray(dt, float)
        dxy = np.asarray(dxy, float).reshape(-1, 2)
        for f in frames[vis]:
            m = np.abs(dt - f) < 1e-6
            if m.any() and np.hypot(*(dxy[m] - _gt_at(gt, pid, f)).T).min() <= tol_det:
                hits += 1
        rec["det_hit_rate"] = hits / max(int(vis.sum()), 1)
        abs_t = {
            "detection": _first_near(dt, dxy, np.ones(len(dt), bool), gt, pid, t_entry, tol_det),
            "track_published": _first_near(trk_t, trk["xy"], trk_all, gt, pid, t_entry, tol_trk),
            "track_confirmed_published": _first_near(
                trk_t, trk["xy"], trk_status != STATUS_TENTATIVE, gt, pid, t_entry, tol_trk),
            "track_mover_published": _first_near(trk_t, trk["xy"], trk_mover, gt, pid, t_entry, tol_trk),
            "planner_obstacle": _first_near(obs[0], obs[1], np.ones(len(obs[0]), bool), gt, pid, t_entry, tol_trk),
        }
        for k in STAGES:
            rec["t_" + k] = abs_t[k]
            rec["lat_" + k + "_s"] = None if abs_t[k] is None else abs_t[k] - t_entry
        out[pid] = rec
    return out
