#!/usr/bin/env python3
"""Test helper: rewrite a make_synthetic.py output dir in the camera OPTICAL frame (x right, y down, z forward), the frame the real-bag
tracker logs in.  p_opt = C^T (p_odom - cam_pos), R_opt = C^T R C (C = odom<-optical from cam_pose.csv, truth.json holds cam_pos).
The NIS columns are frame invariant and copied unchanged.  Output: new dir with the six K6 logs, gt.csv, cam_pose.csv (identity at the
origin), truth.json, truth_cands.csv.  Test with:  calib.py --up-axis -y --cam-pose <new>/cam_pose.csv --gt <new>/gt.csv ...
"""
import argparse
import gzip
import json
import os
import shutil

import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

ap = argparse.ArgumentParser()
ap.add_argument("--src", required=True)
ap.add_argument("--out", required=True)
a = ap.parse_args()
os.makedirs(a.out, exist_ok=False)
truth = json.load(open(os.path.join(a.src, "truth.json")))
cpos = np.array(truth["camera_pos"])
cp = pd.read_csv(os.path.join(a.src, "cam_pose.csv"))
C = Rotation.from_quat(cp[["qx", "qy", "qz", "qw"]].values[0]).as_matrix()


def pts(df, cols):
    df[cols] = (df[cols].values - cpos) @ C  # row-wise C^T (p - cpos)
    return df


def cov(df):
    c6 = ["R00", "R01", "R02", "R11", "R12", "R22"]
    v = df[c6].values
    R = np.empty((len(v), 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 0, 2], R[:, 1, 1], R[:, 1, 2], R[:, 2, 2] = v.T
    R[:, 1, 0], R[:, 2, 0], R[:, 2, 1] = R[:, 0, 1], R[:, 0, 2], R[:, 1, 2]
    Ro = np.einsum("ji,njk,kl->nil", C, R, C)
    df[c6] = np.stack([Ro[:, 0, 0], Ro[:, 0, 1], Ro[:, 0, 2], Ro[:, 1, 1], Ro[:, 1, 2], Ro[:, 2, 2]], axis=1)
    return df


for nme in ["coarse_dets", "coarse_nis", "fine_assoc", "fine_cands", "fine_tracks", "fine_nis"]:
    df = pd.read_csv(os.path.join(a.src, nme + ".csv.gz"))
    if nme in ("coarse_dets", "fine_cands"):
        df = cov(pts(df, ["meas_x", "meas_y", "meas_z"]))
    elif nme == "fine_tracks":
        df = pts(df, ["x", "y", "z"])
        # velocity / P diagonal entries are rotated too in principle; calib.py reads only positions and the updated flag
    with gzip.open(os.path.join(a.out, nme + ".csv.gz"), "wt") as f:
        df.to_csv(f, index=False, float_format="%.6f")
gt = pts(pd.read_csv(os.path.join(a.src, "gt.csv")), ["x", "y", "z"])
gt.to_csv(os.path.join(a.out, "gt.csv"), index=False, float_format="%.6f")
pd.DataFrame({"t": cp["t"], "x": 0.0, "y": 0.0, "z": 0.0, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0}).to_csv(os.path.join(a.out, "cam_pose.csv"), index=False)
shutil.copy(os.path.join(a.src, "truth_cands.csv"), a.out)
truth["frame"] = "camera optical"
json.dump(truth, open(os.path.join(a.out, "truth.json"), "w"), indent=1)
print("wrote", a.out)
