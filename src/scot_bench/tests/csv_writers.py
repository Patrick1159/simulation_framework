"""Writers of the csv formats scot_bench.io_csv reads (test fixtures: the run csvs are written by bag_to_csv / ros_mapping)."""
import csv
from typing import Sequence

from scot_bench.io_csv import (CAMERA_OPTICAL_HEADER, DET_HEADER_BASE, GT, TRACKER_HEADER, CameraTrack, DetFrame, TrackerFrames,
                               empty_frame_row, tracker_row)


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


def write_camera_csv(path: str, t, xy, yaw) -> None:
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "yaw"])
        for i in range(len(t)):
            w.writerow([float(t[i]), float(xy[i][0]), float(xy[i][1]), float(yaw[i])])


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


def write_camera_optical_csv(path: str, cam: CameraTrack) -> None:
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(CAMERA_OPTICAL_HEADER)
        for i in range(len(cam.t)):
            w.writerow([float(cam.t[i]), float(cam.xy[i, 0]), float(cam.xy[i, 1]), float(cam.yaw[i]),
                        float(cam.z[i]), float(cam.pitch[i])])
