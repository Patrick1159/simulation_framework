#!/usr/bin/env python3
"""Hand-computed unit test of EPA@1s (task_metrics.compute_epa, the function the CLI calls).  Run: python3 test_task_metrics_epa.py  (or pytest).

Setup: up axis -y (optical frame), so the horizontal plane is (x, z).  Frames t = 0, 0.5, 1.0, 1.5 s, horizon 1 s.  Notation (x, z).
GT A: (0.5 t, 2.0) valid for t in [0, 3].   GT B: (-1.0, 3.0) valid for t in [0, 1.2] only, so B has no GT at t+1 s for the frames t = 0.5 and 1.0
(excluded person-frames = 2) and is gone at t = 1.5.  Kept GT person-frames per k: f0 {A,B}, f1 {A}, f2 {A}, f3 {A} -> N_GT = 5.
Tracks (position; velocity), horizontal only:
  f0: T1 (0.3, 2.0) v (0.5, 0)   [0.3 from A: inside tau_cur 0.5 and 1.0, not 0.25; pred (0.8,2.0) vs A(1.0 s) = (0.5,2.0): err 0.3]
      T2 (-1.0, 3.4) v 0         [0.4 from B: inside 0.5 and 1.0, not 0.25; pred (-1,3.4) vs B(1.0 s) = (-1,3): err 0.4]
      T3 (1.5, 3.5) v 0          [far from everything: FP]
  f1: T1 (0.25, 2.0) v (0.5, 0)  [on A; pred (0.75,2) vs A(1.5 s) = (0.75,2): err 0]
      T2 (-1.0, 3.0) v 0         [sits on B, but B is excluded at f1]
  f2: T1 (0.5, 2.0) v (-0.7, 0)  [on A; pred (-0.2,2) vs A(2.0 s) = (1.0,2): err 1.2]
      T2 (-1.0, 3.0) v 0         [on B, excluded]
      T3 (1.5, 3.5) v 0          [FP]
  f3: no track output (A still counts in N_GT).
Hand computation, exclusion BEFORE matching (primary):
  tau_cur 0.25 / tau_fut 0.5 : matched only T1 at f1 (err 0, hit) and f2 (err 1.2, miss); FP = f0 3 + f1 1 (T2) + f2 2 (T2, T3) = 6; hits 1.
      EPA_1 = (1 - 0.5*6)/5 = -0.4; coverage 2/5; FP/frame 6/4 = 1.5; errors [0, 1.2] -> rmse sqrt(0.72), median 0.6
  tau_cur 0.5 / tau_fut 1.0  : matched f0 T1 (0.3), f0 T2 (0.4), f1 T1 (0), f2 T1 (1.2) = 4; the 1.2 error exceeds 1.0 -> hits 3; FP = f0 1 (T3) + f1 1 + f2 2 = 4.
      EPA_2 = (3 - 2)/5 = 0.2; coverage 4/5; FP/frame 1.0; rmse sqrt((0.09+0.16+0+1.44)/4) = 0.65, median (0.3+0.4)/2 = 0.35
  tau_cur 1.0 / tau_fut 2.0  : same 4 matches (T2 at f1/f2 is 1.25/1.8 from A, T3 is > 1 from A), all four errors <= 2.0 -> hits 4; FP 4.
      EPA_3 = (4 - 2)/5 = 0.4; coverage 4/5; FP/frame 1.0; rmse 0.65, median 0.35
  EPA@1s = (-0.4 + 0.2 + 0.4)/3 = 0.2/3
Exclusion AFTER matching (alt): T2 at f1, f2 matches the excluded B and is dropped from FP (and from hits/N_GT):
  FP = 4 / 2 / 2, hits 1 / 3 / 4  -> EPA = (1-2)/5 = -0.2, (3-1)/5 = 0.4, (4-1)/5 = 0.6;  EPA@1s = 0.8/3
"""
import json
import os
import sys
import tempfile
from types import SimpleNamespace

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import task_metrics as tm

ARGS = SimpleNamespace(up_axis="-y", gt_max_gap=0.2, horizon=1.0, cam_fx=605.3289, img_w=640, max_depth=4.5)
FRAMES = np.array([0.0, 0.5, 1.0, 1.5])


def make():
    rows = []
    for t in np.arange(0, 31) / 10.0:
        rows.append(dict(t=t, gt_id=1, x=0.5 * t, y=0.0, z=2.0))
    for t in np.arange(0, 13) / 10.0:
        rows.append(dict(t=t, gt_id=2, x=-1.0, y=0.0, z=3.0))
    gdf = pd.DataFrame(rows)
    T = [  # stamp, id, x, z, vx, vz
        (0.0, 1, 0.3, 2.0, 0.5, 0), (0.0, 2, -1.0, 3.4, 0, 0), (0.0, 3, 1.5, 3.5, 0, 0),
        (0.5, 1, 0.25, 2.0, 0.5, 0), (0.5, 2, -1.0, 3.0, 0, 0),
        (1.0, 1, 0.5, 2.0, -0.7, 0), (1.0, 2, -1.0, 3.0, 0, 0), (1.0, 3, 1.5, 3.5, 0, 0)]
    trk = pd.DataFrame([dict(stamp=s, track_id=i, x=x, y=0.0, z=z, vx=vx, vy=0.0, vz=vz, conf=1.0) for s, i, x, z, vx, vz in T])
    return trk, gdf


def check(e, epas, fps, hits, covs, fpf, rmse, med):
    assert e["N_GT"] == 5 and e["excluded_person_frames"] == 2 and e["frames_scored"] == 4
    for p, a, f, h, c, ff, r, m in zip(e["per_k"], epas, fps, hits, covs, fpf, rmse, med):
        assert abs(p["EPA"] - a) < 1e-9, (p, a)
        assert p["N_FP"] == f and p["hits"] == h and p["N_GT"] == 5
        assert abs(p["coverage"] - c) < 1e-9 and abs(p["fp_per_frame"] - ff) < 1e-9
        assert abs(p["rmse_1s"] - r) < 1e-9 and abs(p["median_1s"] - m) < 1e-9
    assert abs(e["EPA_1s"] - np.mean(epas)) < 1e-9


def test_pre_match():
    trk, gdf = make()
    e = tm.compute_epa(trk, gdf, FRAMES, ARGS)
    assert e["exclude_before_match"]
    check(e, [-0.4, 0.2, 0.4], [6, 4, 4], [1, 3, 4], [0.4, 0.8, 0.8], [1.5, 1.0, 1.0],
          [np.sqrt(0.72), 0.65, 0.65], [0.6, 0.35, 0.35])
    assert abs(e["EPA_1s"] - 0.2 / 3) < 1e-9


def test_post_match():
    trk, gdf = make()
    e = tm.compute_epa(trk, gdf, FRAMES, ARGS, exclude_before_match=False)
    check(e, [-0.2, 0.4, 0.6], [4, 2, 2], [1, 3, 4], [0.4, 0.8, 0.8], [1.0, 0.5, 0.5],
          [np.sqrt(0.72), 0.65, 0.65], [0.6, 0.35, 0.35])
    assert abs(e["EPA_1s"] - 0.8 / 3) < 1e-9


def test_cli_writes_epa_and_keeps_old_keys():
    trk, gdf = make()
    with tempfile.TemporaryDirectory() as d:
        trk.rename(columns={"track_id": "track_id"}).to_csv(d + "/trk.csv", index=False)
        gdf.to_csv(d + "/gt.csv", index=False)
        pd.DataFrame(dict(stamp=FRAMES)).to_csv(d + "/cf.csv", index=False)
        sys.argv = ["task_metrics.py", "--tracks", d + "/trk.csv", "--format", "fine_tracks", "--gt", d + "/gt.csv", "--common-frames", d + "/cf.csv",
                    "--up-axis=-y", "--json", d + "/o.json"]
        tm.main()
        o = json.load(open(d + "/o.json"))
    assert abs(o["epa"]["EPA_1s"] - 0.8 / 3) < 1e-9 and "pred_rmse_1s" in o and "IDF1" in o
    assert abs(o["epa"]["alt_pre_match"]["EPA_1s"] - 0.2 / 3) < 1e-9


def test_published_col():
    """--published-col: rows with a zero flag are not scored; without the option the extra column changes nothing.
    Tracks of make() with published = 0 on the two rows of track 3 (both are false positives at every tau_cur): FP (post-match primary) 4 / 2 / 2 -> 2 / 0 / 0, hits and N_GT
    unchanged (1 / 3 / 4, 5) -> EPA = (1 - 1)/5 = 0, (3 - 0)/5 = 0.6, (4 - 0)/5 = 0.8, EPA@1s = 1.4/3."""
    trk, gdf = make()
    trk["published"] = (trk["track_id"] != 3).astype(int)
    outs = {}
    with tempfile.TemporaryDirectory() as d:
        trk.to_csv(d + "/trk.csv", index=False)
        trk.drop(columns=["published"]).to_csv(d + "/trk_plain.csv", index=False)
        gdf.to_csv(d + "/gt.csv", index=False)
        pd.DataFrame(dict(stamp=FRAMES)).to_csv(d + "/cf.csv", index=False)
        for name, f, extra in (("plain", "trk_plain.csv", []), ("col_unused", "trk.csv", []), ("pub", "trk.csv", ["--published-col", "published"])):
            sys.argv = ["task_metrics.py", "--tracks", d + "/" + f, "--format", "fine_tracks", "--gt", d + "/gt.csv", "--common-frames", d + "/cf.csv",
                        "--up-axis=-y", "--json", d + "/o_%s.json" % name] + extra
            tm.main()
            outs[name] = json.load(open(d + "/o_%s.json" % name))
        assert open(d + "/o_plain.json").read() == open(d + "/o_col_unused.json").read()   # default behaviour is byte-identical
        sys.argv = ["task_metrics.py", "--tracks", d + "/trk_plain.csv", "--gt", d + "/gt.csv", "--common-frames", d + "/cf.csv", "--published-col", "published"]
        try:
            tm.main(); raise AssertionError("missing column accepted")
        except SystemExit as e:
            assert "published" in str(e)
    assert abs(outs["plain"]["epa"]["EPA_1s"] - 0.8 / 3) < 1e-9
    o = outs["pub"]
    assert abs(o["epa"]["EPA_1s"] - 1.4 / 3) < 1e-9
    assert [p["N_FP"] for p in o["epa"]["per_k"]] == [2, 0, 0] and [p["hits"] for p in o["epa"]["per_k"]] == [1, 3, 4]
    assert o["published_col"] == "published" and o["rows_unpublished_dropped"] == 2 and o["rows_total"] == outs["plain"]["rows_total"] - 2


# ---------------------------------------------------------------------------------------------------------------------------------------------------------
# World-frame mode (--cam-pose).  Up axis z, horizontal plane (x, y); camera optical frame (z forward, x right, y down) at height 0.5 m, cam_fx 320 / img_w 640 -> |x/z| < 1.
# Moving camera: f0 t=0 pos (0,0) yaw 0 | f1 t=0.5 pos (0.5,0) yaw 0 | f2 t=1.0 pos (1,0) yaw 90 deg (looks +y) | f3 t=1.5 pos (1.5,0) yaw 90 deg.  Frames FRAMES, horizon 1 s.
# GT A: (2 + t, 0.5), v (1,0), valid t in [0,3].  In view at f0 (depth 2, right -0.5) and f1 (depth 2, right -0.5); out at f2 / f3 (the camera has turned: depth 0.5, right 2 -> |x/z| = 4).
# GT B: static (1.0, 3.0), valid t in [0, 2.2].  Out of view at f0 / f1 (depth 1 / 0.5, right -3), in view at f2 (depth 3, right 0) and f3 (depth 3, right -0.5);
#   at f3 there is no GT at t + 1 s = 2.5 > 2.2: excluded person-frame.  Kept GT person-frames: f0 {A}, f1 {A}, f2 {B} -> N_GT = 3, excluded 1.
# Tracks (position; velocity):
#   f0: T1 (2.3, 0.5) v (1,0)   [0.3 from A; pred (3.3,0.5) vs A(1 s) = (3,0.5): err 0.3]    T2 (1,3) v 0  [on B, but B is out of view: FP]
#   f1: T1 (2.5, 0.5) v (1,0)   [on A; pred (3.5,0.5) = A(1.5 s): err 0]                     T2 (1,3) v 0  [FP]
#   f2: T3 (1, 3.1) v (0,0.5)   [0.1 from B; pred (1,3.6) vs B = (1,3): err 0.6]              T4 (3,0.5) v 0 [on A, which is out of view: FP]
#   f3: T4 (3.5,0.5) v 0        [FP]
# tau (0.25, 0.5): matches f1 T1 (err 0, hit), f2 T3 (0.1 <= 0.25, err 0.6 > 0.5, miss); f0 T1 at 0.3 > 0.25 unmatched.  FP = f0 2 + f1 1 + f2 1 + f3 1 = 5, hits 1.
#     EPA = (1 - 2.5)/3 = -0.5, coverage 2/3, FP/frame 5/4, errors [0, 0.6]: rmse sqrt(0.18), median 0.3
# tau (0.5, 1.0) and (1.0, 2.0): matches f0 T1 (0.3), f1 T1 (0), f2 T3 (0.6): all hits (0.6 <= 1.0); FP = 4.  EPA = (3 - 2)/3 = 1/3, coverage 1, FP/frame 1,
#     errors [0.3, 0, 0.6]: rmse sqrt(0.15), median 0.3.     EPA@1s = (-0.5 + 1/3 + 1/3)/3 = 1/18.   Excluding before or after matching gives the same numbers (no track on B at f3).
# The same data seen by a (wrong) static camera at the origin looking along +x would count A at f2 / f3 and not B at f2: the numbers below would differ.


def yaw_quat(yaw):
    """Quaternion (x,y,z,w) of the optical frame whose z axis points along the horizontal heading yaw: columns (right, down, forward)."""
    from scipy.spatial.transform import Rotation
    f = np.array([np.cos(yaw), np.sin(yaw), 0.0]); r = np.array([np.sin(yaw), -np.cos(yaw), 0.0]); d = np.cross(f, r)
    return Rotation.from_matrix(np.stack([r, d, f], 1)).as_quat()


WARGS = SimpleNamespace(up_axis="z", gt_max_gap=0.2, horizon=1.0, cam_fx=320.0, img_w=640, max_depth=4.5, cam_tol=0.05, cam=None)
CAM_STAMP_OFFSET = 0.01  # pose stamps differ slightly from the frame stamps: nearest lookup must absorb it


def make_world():
    rows = []
    for t in np.arange(0, 31) / 10.0:
        rows.append(dict(t=t, gt_id=1, x=2.0 + t, y=0.5, z=0.9))
    for t in np.arange(0, 23) / 10.0:
        rows.append(dict(t=t, gt_id=2, x=1.0, y=3.0, z=0.9))
    gdf = pd.DataFrame(rows)
    T = [(0.0, 1, 2.3, 0.5, 1, 0), (0.0, 2, 1.0, 3.0, 0, 0),
         (0.5, 1, 2.5, 0.5, 1, 0), (0.5, 2, 1.0, 3.0, 0, 0),
         (1.0, 3, 1.0, 3.1, 0, 0.5), (1.0, 4, 3.0, 0.5, 0, 0),
         (1.5, 4, 3.5, 0.5, 0, 0)]
    trk = pd.DataFrame([dict(stamp=s, track_id=i, x=x, y=y, z=1.0, vx=vx, vy=vy, vz=0.0, conf=1.0) for s, i, x, y, vx, vy in T])
    cam = pd.DataFrame([dict(stamp=t + CAM_STAMP_OFFSET, x=cx, y=0.0, z=0.5, **dict(zip(("qx", "qy", "qz", "qw"), yaw_quat(yw))))
                        for t, cx, yw in zip(FRAMES, (0.0, 0.5, 1.0, 1.5), (0.0, 0.0, np.pi / 2, np.pi / 2))])
    return trk, gdf, cam


def world_args(cam_df):
    with tempfile.TemporaryDirectory() as d:
        cam_df.to_csv(d + "/cam.csv", index=False)
        a = SimpleNamespace(**vars(WARGS))
        a.cam = tm.load_cam_pose(d + "/cam.csv")
    return a


def test_quat_and_frustum():
    cam = tm.CamPose([0.0], [[0, 0, 0.5]], [tm.quat_to_R(yaw_quat(np.pi / 2))])
    assert np.allclose(cam.R[0] @ [0, 0, 1], [0, 1, 0], atol=1e-12)   # optical z -> world +y
    assert np.allclose(cam.R[0] @ [1, 0, 0], [1, 0, 0], atol=1e-12)   # optical x (right) -> world +x
    assert np.allclose(cam.R[0] @ [0, 1, 0], [0, 0, -1], atol=1e-12)  # optical y (down) -> world -z
    P = np.array([[0.0, 3.0, 0.9], [3.0, 0.5, 0.9], [0.0, -1.0, 0.9], [0.0, 5.0, 0.9]])
    ok = tm.frustum_visible(P, np.zeros(4, int), cam, WARGS)
    assert list(ok) == [True, False, False, False]  # in view / 71 deg off axis / behind / beyond max_depth 4.5


def test_world_epa():
    trk, gdf, cam = make_world()
    args = world_args(cam)
    for pre in (False, True):
        e = tm.compute_epa(trk, gdf, FRAMES, args, exclude_before_match=pre)
        assert e["N_GT"] == 3 and e["excluded_person_frames"] == 1 and e["frames_scored"] == 4
        r = [(-0.5, 5, 1, 2 / 3, 1.25, np.sqrt(0.18), 0.3), (1 / 3, 4, 3, 1.0, 1.0, np.sqrt(0.15), 0.3), (1 / 3, 4, 3, 1.0, 1.0, np.sqrt(0.15), 0.3)]
        for p, (epa, fp, h, cov, ff, rm, md) in zip(e["per_k"], r):
            assert abs(p["EPA"] - epa) < 1e-9 and p["N_FP"] == fp and p["hits"] == h and p["N_GT"] == 3, p
            assert abs(p["coverage"] - cov) < 1e-9 and abs(p["fp_per_frame"] - ff) < 1e-9
            assert abs(p["rmse_1s"] - rm) < 1e-9 and abs(p["median_1s"] - md) < 1e-9
        assert abs(e["EPA_1s"] - 1 / 18) < 1e-9
    # a static camera at f0's pose would see A at every frame and never B at f2: different N_GT (A f0..f3 = 4 kept minus none excluded)
    cam0 = cam.copy(); cam0[["x", "qx", "qy", "qz", "qw"]] = cam.iloc[0][["x", "qx", "qy", "qz", "qw"]].values
    e0 = tm.compute_epa(trk, gdf, FRAMES, world_args(cam0), exclude_before_match=False)
    assert e0["N_GT"] == 4 and e0["N_GT"] != 3


def test_world_cli():
    trk, gdf, cam = make_world()
    with tempfile.TemporaryDirectory() as d:
        trk.to_csv(d + "/trk.csv", index=False); gdf.to_csv(d + "/gt.csv", index=False); cam.to_csv(d + "/cam.csv", index=False)
        pd.DataFrame(dict(stamp=FRAMES)).to_csv(d + "/cf.csv", index=False)
        sys.argv = ["task_metrics.py", "--tracks", d + "/trk.csv", "--format", "fine_tracks", "--gt", d + "/gt.csv", "--common-frames", d + "/cf.csv",
                    "--cam-pose", d + "/cam.csv", "--cam-fx", "320", "--img-w", "640", "--json", d + "/o.json"]  # up axis defaults to z in this mode
        tm.main()
        o = json.load(open(d + "/o.json"))
    assert abs(o["epa"]["EPA_1s"] - 1 / 18) < 1e-9 and o["world_frame"]["up_axis"] == "z" and o["world_frame"]["frames_without_pose_dropped"] == 0
    # primary / secondary keys of run(): GT person-frames in view (A f0 f1, B f2 f3) = 4, matches 3 (B at f3 has no track), FP 4, pred_N 3
    assert o["gt_person_frames"] == 4 and o["matches"] == 3 and o["FP_all"] == 4 and o["FN"] == 1 and o["pred_N"] == 3
    assert abs(o["pred_rmse_1s"] - np.sqrt(0.15)) < 1e-9
    # a pose gap larger than --cam-tol drops that frame from tracks and GT alike
    with tempfile.TemporaryDirectory() as d:
        trk.to_csv(d + "/trk.csv", index=False); gdf.to_csv(d + "/gt.csv", index=False); cam.iloc[[0, 1, 3]].to_csv(d + "/cam.csv", index=False)
        pd.DataFrame(dict(stamp=FRAMES)).to_csv(d + "/cf.csv", index=False)
        sys.argv = ["task_metrics.py", "--tracks", d + "/trk.csv", "--gt", d + "/gt.csv", "--common-frames", d + "/cf.csv",
                    "--cam-pose", d + "/cam.csv", "--cam-fx", "320", "--json", d + "/o.json"]
        tm.main()
        o = json.load(open(d + "/o.json"))
    assert o["world_frame"]["frames_without_pose_dropped"] == 1 and o["epa"]["frames_scored"] == 3 and o["epa"]["N_GT"] == 2


if __name__ == "__main__":
    test_pre_match(); test_post_match(); test_cli_writes_epa_and_keeps_old_keys(); test_published_col()
    test_quat_and_frustum(); test_world_epa(); test_world_cli()
    print("all EPA tests passed")
