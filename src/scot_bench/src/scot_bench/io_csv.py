"""CSV conventions.

gt.csv        t,id,x,y[,vx,vy,radius]      (v1 files use `timestamp` instead of `t`; both accepted)
              vx,vy: for the Arena scene node (since 2026-11-08) the ACTUAL velocity of the scripted pose (0 while the
              pedestrian is held, slope of the trajectory otherwise); before that the PLANNED velocity, also while held.
              ANY analysis that needs a pedestrian's speed should use position differences (`gt_speed_from_positions`)
              and can run `gt_velocity_check` to see whether the columns agree.
camera.csv    t,x,y,yaw                    camera (or robot) pose in the same frame as gt
tracker.csv   t,track_id,mode_idx,weight,x0,x1,x2,x3,P0..P15,existence[,extra columns]
              one row per (frame, track, mode); x = [px,py,vx,vy], P row-major 4x4.
              A frame with no tracks is written as ONE sentinel row with track_id=-1 so that
              "observed, nothing there" stays distinguishable from "no message".
"""
import csv
from typing import Dict, List, Sequence, Tuple

import numpy as np

GT = Dict[int, Tuple[np.ndarray, np.ndarray]]  # id -> (t (K,), xy (K,2)), sorted by t

TRACKER_HEADER = (["t", "track_id", "mode_idx", "weight"] + ["x%d" % i for i in range(4)]
                  + ["P%d" % i for i in range(16)] + ["existence"])


def _tcol(row: dict) -> float:
    return float(row["t"] if "t" in row else row["timestamp"])


def _rows(f, cols):
    """csv.DictReader over f, after checking that the header holds every column in cols and a time column (t or timestamp).
    Every writer of these files writes the header, also with zero rows, so a missing column means a corrupt or foreign file: raise, never read it as empty."""
    r = csv.DictReader(f)
    have = set(r.fieldnames or [])
    miss = [c for c in cols if c not in have] + ([] if have & {"t", "timestamp"} else ["t"])
    if miss:
        raise ValueError("%s: header lacks column(s) %s (header: %s)" % (getattr(f, "name", "csv"), ",".join(miss), ",".join(r.fieldnames or [])[:200]))
    return r


def load_gt_csv(path: str) -> GT:
    by_id = {}
    with open(path, newline="") as f:
        for row in _rows(f, ("id", "x", "y")):
            by_id.setdefault(int(row["id"]), []).append((_tcol(row), float(row["x"]), float(row["y"])))
    gt = {}
    for k, rows in by_id.items():
        a = np.array(sorted(rows))
        gt[k] = (a[:, 0], a[:, 1:3])
    return gt


def write_gt_csv(path: str, gt: GT) -> None:
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "id", "x", "y"])
        rows = []
        for k, (t, xy) in gt.items():
            for i in range(len(t)):
                rows.append((float(t[i]), k, float(xy[i, 0]), float(xy[i, 1])))
        for r in sorted(rows):
            w.writerow(r)


def gt_speed_from_positions(t, xy, half_window: float = 0.1):
    """Speed [m/s] and velocity (K,2) from positions only: central difference over +-half_window seconds (nearest samples)."""
    t = np.asarray(t, float)
    xy = np.asarray(xy, float).reshape(-1, 2)
    lo = np.searchsorted(t, t - half_window - 1e-9, side="left")
    hi = np.clip(np.searchsorted(t, t + half_window + 1e-9, side="right") - 1, 0, len(t) - 1)
    dt = np.maximum(t[hi] - t[lo], 1e-9)
    v = (xy[hi] - xy[lo]) / dt[:, None]
    return np.linalg.norm(v, axis=1), v


def gt_velocity_check(rows, tol: float = 0.2):
    """Do the vx,vy columns of gt.csv agree with the positions?  ``rows`` = iterable of (t, id, x, y, vx, vy).

    A sample is flagged when |(vx,vy) - dp/dt| > ``tol`` m/s against BOTH the backward and the forward position
    difference (a velocity kink, e.g. a pedestrian starting to walk, agrees with one of them and is not flagged).
    Returns {"n_samples", "n_flagged", "flagged_s" (seconds covered), "max_err", "per_id": {id: [n, n_flagged, first t flagged]}}."""
    by = {}
    for r in rows:
        by.setdefault(int(r[1]), []).append((float(r[0]), float(r[2]), float(r[3]), float(r[4]), float(r[5])))
    out = {"tol": tol, "n_samples": 0, "n_flagged": 0, "flagged_s": 0.0, "max_err": 0.0, "per_id": {}}
    for pid, lst in sorted(by.items()):
        a = np.array(sorted(set(lst)))
        a = a[np.concatenate([[True], np.diff(a[:, 0]) > 1e-6])]        # one sample per stamp
        if len(a) < 3:
            continue
        t, xy, v = a[:, 0], a[:, 1:3], a[:, 3:5]
        dtf, dtb = np.diff(t), np.diff(t)
        fwd = np.vstack([(xy[1:] - xy[:-1]) / dtf[:, None], np.full((1, 2), np.nan)])
        bwd = np.vstack([np.full((1, 2), np.nan), (xy[1:] - xy[:-1]) / dtb[:, None]])
        ef = np.linalg.norm(v - fwd, axis=1)
        eb = np.linalg.norm(v - bwd, axis=1)
        ef[np.isnan(ef)] = np.inf
        eb[np.isnan(eb)] = np.inf
        err = np.minimum(ef, eb)
        flag = err > tol
        dts = float(np.median(np.diff(t)))
        out["n_samples"] += len(t)
        out["n_flagged"] += int(flag.sum())
        out["flagged_s"] += float(flag.sum()) * dts
        out["max_err"] = max(out["max_err"], float(err[np.isfinite(err)].max()))
        out["per_id"][pid] = [int(len(t)), int(flag.sum()), float(t[flag][0]) if flag.any() else None]
    return out


def load_camera_csv(path: str):
    a = []
    with open(path, newline="") as f:
        for row in _rows(f, ("x", "y", "yaw")):
            a.append((_tcol(row), float(row["x"]), float(row["y"]), float(row["yaw"])))
    a = np.array(sorted(a))
    return a[:, 0], a[:, 1:3], a[:, 3]


def write_camera_csv(path: str, t, xy, yaw) -> None:
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "yaw"])
        for i in range(len(t)):
            w.writerow([float(t[i]), float(xy[i][0]), float(xy[i][1]), float(yaw[i])])


class TrackerFrames(object):
    """frames: sorted unique times; tracks[k]: list of dicts per track in frame k with keys
    track_id, existence, modes (list of dict(weight, x (4,), P (4,4)))."""

    def __init__(self):
        self.times = []    # type: List[float]
        self.tracks = []   # type: List[List[dict]]

    def __len__(self):
        return len(self.times)


def load_tracker_csv(path: str) -> TrackerFrames:
    frames = {}
    with open(path, newline="") as f:
        for row in _rows(f, [c for c in TRACKER_HEADER if c != "t"]):
            t = _tcol(row)
            tr = frames.setdefault(t, {})
            tid = int(row["track_id"])
            if tid < 0:
                continue  # empty-frame sentinel
            x = np.array([float(row["x%d" % i]) for i in range(4)])
            P = np.array([float(row["P%d" % i]) for i in range(16)]).reshape(4, 4)
            rec = tr.setdefault(tid, {"track_id": tid, "existence": float(row["existence"]), "modes": []})
            rec["modes"].append({"mode_idx": int(row["mode_idx"]), "weight": float(row["weight"]), "x": x, "P": P})
    out = TrackerFrames()
    for t in sorted(frames):
        out.times.append(t)
        tracks = list(frames[t].values())
        for rec in tracks:
            rec["modes"].sort(key=lambda m: m["mode_idx"])
        out.tracks.append(tracks)
    return out


def filter_tracker_frames(frames: TrackerFrames, keep) -> TrackerFrames:
    """Copy of ``frames`` keeping only the tracks for which ``keep(t, track_id)`` is true. Frames stay
    (possibly empty), so "observed, nothing tracked" is preserved for the MOT false-negative count."""
    out = TrackerFrames()
    for t, tracks in zip(frames.times, frames.tracks):
        out.times.append(t)
        out.tracks.append([r for r in tracks if keep(t, r["track_id"])])
    return out


def tracker_row(t: float, track_id: int, mode_idx: int, weight: float, x: Sequence[float],
                P: Sequence[float], existence: float) -> list:
    return [t, track_id, mode_idx, weight] + [float(v) for v in x] + [float(v) for v in np.asarray(P).reshape(16)] + [existence]


def empty_frame_row(t: float) -> list:
    return tracker_row(t, -1, -1, 0.0, [float("nan")] * 4, [float("nan")] * 16, 0.0)


def write_tracker_csv(path: str, frames: TrackerFrames) -> None:
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(TRACKER_HEADER)
        for t, tracks in zip(frames.times, frames.tracks):
            if not tracks:
                w.writerow(empty_frame_row(t))
            for rec in tracks:
                for m in rec["modes"]:
                    w.writerow(tracker_row(t, rec["track_id"], m["mode_idx"], m["weight"], m["x"], m["P"], rec["existence"]))


def gt_at(gt: GT, pid: int, t, max_gap: float = 1.0):
    """Interpolated GT position of ``pid`` at time(s) ``t``; NaN outside the observed span or
    inside a sampling gap larger than ``max_gap``."""
    tt, xy = gt[pid]
    t = np.atleast_1d(np.asarray(t, dtype=float))
    out = np.stack([np.interp(t, tt, xy[:, 0]), np.interp(t, tt, xy[:, 1])], axis=-1)
    bad = (t < tt[0] - 1e-9) | (t > tt[-1] + 1e-9)
    idx = np.clip(np.searchsorted(tt, t), 1, len(tt) - 1) if len(tt) > 1 else np.zeros(len(t), dtype=int)
    if len(tt) > 1:
        gap = tt[idx] - tt[idx - 1]
        far = (np.minimum(np.abs(t - tt[idx]), np.abs(t - tt[idx - 1])) > 1e-9) & (gap > max_gap)
        bad |= far
    out[bad] = np.nan
    return out


# ---------------------------------------------------------------- detections (D2 calibration)
# detections.csv : one row per detection of /umap/3D_bounding_boxes, plus ONE sentinel row
#                  (det_id=-1, NaN fields) for a frame without detections, so that "observed,
#                  nothing there" is distinguishable from "no message".
#   t            sensor stamp (header.stamp) [s]
#   det_id       box_ids[i] (the id the tracker uses as det_id)
#   cx,cy,cz     centroid in the CAMERA OPTICAL frame as published [m] (x right, y down, z forward);
#                the noise model of cv_filter.h::measurementCovariance is defined in these axes
#   x,y,z        the same centroid in the world (odom) frame, TF at the message stamp [m]
#   width,height,thickness  box extents as published [m]
#   u_min,u_max,v_min,v_max  image box [px] of the detection (u = column, v = row); img_w,img_h image size [px];
#                box_from_2d  1 = taken from /umap/2D_bounding_boxes (index-aligned with the 3D list),
#                0 = reconstructed from the 3D box and the camera intrinsics (ros_mapping.box_px_from_3d),
#                NaN fields if neither was available. Added 2026-11-07 for the image-border truncation
#                test of the tracker (u_min <= margin or u_max >= img_w - margin).
DET_HEADER_BASE = ["t", "det_id", "cx", "cy", "cz", "x", "y", "z", "width", "height", "thickness"]
DET_HEADER = DET_HEADER_BASE + ["u_min", "u_max", "v_min", "v_max", "img_w", "img_h", "box_from_2d"]
# camera_optical.csv : pose of the optical frame of the detections at every detection stamp
#   t,x,y,yaw,z,pitch   position in the world frame [m]; yaw = heading of the optical z axis
#   projected on the world xy plane [rad]; pitch = elevation of that axis [rad].  The first four
#   columns make the file readable by load_camera_csv().
CAMERA_OPTICAL_HEADER = ["t", "x", "y", "yaw", "z", "pitch"]


class DetFrame(object):
    """One detection frame: ids (n,), cam (n,3), odom (n,3), size (n,3 = width,height,thickness)."""

    def __init__(self, t, ids, cam, odom, size):
        self.t = float(t)
        self.ids = np.asarray(ids, dtype=int).reshape(-1)
        self.cam = np.asarray(cam, dtype=float).reshape(-1, 3)
        self.odom = np.asarray(odom, dtype=float).reshape(-1, 3)
        self.size = np.asarray(size, dtype=float).reshape(-1, 3)

    def __len__(self):
        return len(self.ids)


def load_detections_csv(path: str) -> List[DetFrame]:
    frames = {}
    with open(path, newline="") as f:
        for row in _rows(f, DET_HEADER_BASE[1:]):
            t = _tcol(row)
            fr = frames.setdefault(t, [])
            if int(row["det_id"]) < 0:
                continue
            fr.append([int(row["det_id"])] + [float(row[k]) for k in
                                              ("cx", "cy", "cz", "x", "y", "z", "width", "height", "thickness")])
    out = []
    for t in sorted(frames):
        a = np.array(frames[t], dtype=float).reshape(-1, 10)
        out.append(DetFrame(t, a[:, 0], a[:, 1:4], a[:, 4:7], a[:, 7:10]))
    return out


def write_detections_csv(path: str, frames: Sequence[DetFrame]) -> None:
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(DET_HEADER_BASE)
        for fr in frames:
            if len(fr) == 0:
                w.writerow([fr.t, -1] + [float("nan")] * 9)
            for i in range(len(fr)):
                w.writerow([fr.t, int(fr.ids[i])] + [float(v) for v in fr.cam[i]]
                           + [float(v) for v in fr.odom[i]] + [float(v) for v in fr.size[i]])


class CameraTrack(object):
    """Camera pose samples: t (K,), xy (K,2), yaw (K,), z (K,), pitch (K,); lookup by nearest stamp."""

    def __init__(self, t, xy, yaw, z=None, pitch=None):
        self.t = np.asarray(t, float)
        self.xy = np.asarray(xy, float).reshape(-1, 2)
        self.yaw = np.asarray(yaw, float)
        self.z = np.zeros(len(self.t)) if z is None else np.asarray(z, float)
        self.pitch = np.zeros(len(self.t)) if pitch is None else np.asarray(pitch, float)

    def index(self, t: float, tol: float = 0.05) -> int:
        """Index of the sample nearest to t, or -1 if farther than tol seconds."""
        if len(self.t) == 0:
            return -1
        k = int(np.clip(np.searchsorted(self.t, t), 1, len(self.t) - 1)) if len(self.t) > 1 else 0
        if len(self.t) > 1 and abs(self.t[k - 1] - t) < abs(self.t[k] - t):
            k -= 1
        return k if abs(self.t[k] - t) <= tol else -1


def load_camera_optical_csv(path: str) -> CameraTrack:
    a = []
    with open(path, newline="") as f:
        for row in _rows(f, ("x", "y", "yaw")):
            a.append((_tcol(row), float(row["x"]), float(row["y"]), float(row["yaw"]),
                      float(row.get("z", 0.0) or 0.0), float(row.get("pitch", 0.0) or 0.0)))
    a = np.array(sorted(a)).reshape(-1, 6)
    return CameraTrack(a[:, 0], a[:, 1:3], a[:, 3], a[:, 4], a[:, 5])


def write_camera_optical_csv(path: str, cam: CameraTrack) -> None:
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(CAMERA_OPTICAL_HEADER)
        for i in range(len(cam.t)):
            w.writerow([float(cam.t[i]), float(cam.xy[i, 0]), float(cam.xy[i, 1]), float(cam.yaw[i]),
                        float(cam.z[i]), float(cam.pitch[i])])
