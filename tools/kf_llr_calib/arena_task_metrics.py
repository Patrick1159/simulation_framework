#!/usr/bin/env python3
"""Task metrics (EPA@1s, 1 s prediction RMSE, coverage, FP, IDF1 ...) of one Arena run directory, in the world frame.

Reads from the run dir (all small files, no bag): csv/gt.csv (t,id,x,y,vx,vy at 50 Hz), skins.csv (kind, height_m; only kind == person is scored),
csv/camera_optical.csv (t,x,y,yaw,z,pitch of the optical frame at every depth frame), kf_log/fine_tracks.csv.gz (K6 fine tracks of a v1.1 front end, world frame, z up),
csv/meta.json (fx, width), planning_metrics.json (t_go), scene.yaml (camera max_depth).
Writes into --out (new dir, default <run dir>/eval_world; refused if it exists): gt.csv (t,gt_id,x,y,z), cam_pose.csv (stamp,x,y,z,qx,qy,qz,qw = optical frame in the world),
common_frames.csv (stamp), task_metrics.json / task_metrics.txt (output of task_metrics.py --cam-pose), cmd.txt.

Choices
  GT z      : half the standing height of the skin (skins.csv height_m; 0.9 m if missing).  Only used by the frustum transform; the camera is level so z does not change the test.
  Camera    : camera_optical.csv gives x, y, z, yaw (heading of the optical z axis projected on the xy plane) and pitch (elevation of that axis); the optical frame is rebuilt as
              z_opt = forward (cos p cos y, cos p sin y, sin p), x_opt = right = (sin y, -cos y, 0), y_opt = z_opt x x_opt (down) -> quaternion.
  Frustum   : fx, width from csv/meta.json, max depth from scene.yaml camera.max_depth (Arena 7 m; the real-bag default 4.5 m does not apply), horizontal test only, as task_metrics.py.
  Frames    : the common frames are the depth-frame stamps of camera_optical.csv, i.e. every frame the camera delivered to the front end, restricted to t >= t_go (the episode;
              before GO the robot and the scripted pedestrians stand still) unless --all-frames.  A frame in which the tracker published nothing, or which it did not process, therefore still
              counts its in-frustum GT persons (N_GT) as misses, exactly as the real-bag protocol does with common_frames.csv.  Track rows whose stamp is not a depth-frame stamp are ignored.
Usage: arena_task_metrics.py <run dir> [--out DIR] [--tracks fine_tracks.csv.gz] [--all-frames] [--max-depth M] [extra task_metrics.py args]
"""
import argparse
import json
import os
import subprocess
import sys

import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.abspath(__file__))


def find_run_dir(p):
    p = os.path.abspath(p)
    if os.path.isdir(os.path.join(p, "csv")):
        return p
    import glob
    c = sorted(glob.glob(os.path.join(p, "data", "*", "*", "run_*")))
    if len(c) == 1:
        return c[0]
    sys.exit("not a run dir (no csv/) and not a launch dir with exactly one data/*/*/run_*: %s" % p)


def optical_quats(d):
    yaw, pit = d["yaw"].values, d["pitch"].values
    f = np.stack([np.cos(pit) * np.cos(yaw), np.cos(pit) * np.sin(yaw), np.sin(pit)], 1)
    right = np.stack([np.sin(yaw), -np.cos(yaw), np.zeros(len(yaw))], 1)
    down = np.cross(f, right)
    R = np.stack([right, down, f], 2)  # columns = optical axes in the world
    return Rotation.from_matrix(R).as_quat()  # x, y, z, w


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--out")
    ap.add_argument("--tracks", help="default <run>/kf_log/fine_tracks.csv.gz")
    ap.add_argument("--all-frames", action="store_true", help="also score frames before GO")
    ap.add_argument("--max-depth", type=float)
    a, extra = ap.parse_known_args()
    R = find_run_dir(a.run_dir)
    out = a.out or os.path.join(R, "eval_world")
    if os.path.exists(out):
        sys.exit("output dir exists, refusing to overwrite: " + out)
    os.makedirs(out)
    meta = json.load(open(os.path.join(R, "csv", "meta.json")))
    pm = json.load(open(os.path.join(R, "planning_metrics.json")))
    t_go = float(pm["t_go"])
    max_depth = a.max_depth
    if max_depth is None:
        import yaml
        max_depth = float(((yaml.safe_load(open(os.path.join(R, "scene.yaml"))) or {}).get("camera") or {}).get("max_depth", 7.0))

    # GT: persons only
    gt = pd.read_csv(os.path.join(R, "csv", "gt.csv"))
    h = {}
    sk = os.path.join(R, "skins.csv")
    if os.path.exists(sk):
        s = pd.read_csv(sk)
        persons = set(s.loc[s["kind"] == "person", "ped_id"].astype(int))
        h = {int(r.ped_id): float(r.height_m) for r in s.itertuples() if np.isfinite(getattr(r, "height_m", np.nan))}
        gt = gt[gt["id"].isin(persons)]
    gt = gt.assign(gt_id=gt["id"].astype(int), z=gt["id"].map(lambda i: 0.5 * h.get(int(i), 1.8)))
    gt[["t", "gt_id", "x", "y", "z"]].to_csv(os.path.join(out, "gt.csv"), index=False)

    # camera pose
    co = pd.read_csv(os.path.join(R, "csv", "camera_optical.csv")).sort_values("t")
    q = optical_quats(co)
    cp = pd.DataFrame(dict(stamp=co["t"], x=co["x"], y=co["y"], z=co["z"], qx=q[:, 0], qy=q[:, 1], qz=q[:, 2], qw=q[:, 3]))
    cp.to_csv(os.path.join(out, "cam_pose.csv"), index=False, float_format="%.9g")

    # common frames
    st = co["t"].values if a.all_frames else co["t"].values[co["t"].values >= t_go]
    pd.DataFrame(dict(stamp=st)).to_csv(os.path.join(out, "common_frames.csv"), index=False)

    tracks = a.tracks or os.path.join(R, "kf_log", "fine_tracks.csv.gz")
    cmd = [sys.executable, os.path.join(HERE, "task_metrics.py"), "--tracks", tracks, "--format", "fine_tracks", "--gt", os.path.join(out, "gt.csv"),
           "--common-frames", os.path.join(out, "common_frames.csv"), "--cam-pose", os.path.join(out, "cam_pose.csv"), "--up-axis=z",
           "--cam-fx", repr(float(meta["fx"])), "--img-w", str(int(meta["width"])), "--max-depth", repr(max_depth),
           "--json", os.path.join(out, "task_metrics.json")] + extra
    open(os.path.join(out, "cmd.txt"), "w").write(" ".join(cmd) + "\n")
    r = subprocess.run(cmd, capture_output=True, text=True)
    open(os.path.join(out, "task_metrics.txt"), "w").write(r.stdout + r.stderr)
    sys.stdout.write(r.stdout)
    sys.stderr.write(r.stderr)
    print("run %s | t_go %.3f | frames %d (%s) | GT persons %d | fx %.2f width %d max_depth %.1f | out %s" % (
        R, t_go, len(st), "all" if a.all_frames else "t >= t_go", gt["gt_id"].nunique(), meta["fx"], meta["width"], max_depth, out))
    sys.exit(r.returncode)


if __name__ == "__main__":
    main()
