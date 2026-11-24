#!/usr/bin/env python3
"""Mocap GT adapter for the real dev bag multi_3_occlusion.bag  ->  gt.csv (t,gt_id,x,y,z) + cam_pose.csv.

Needs ROS noetic python (rosbag); numpy only (no scipy/pandas: the omen system python has neither).  Run on omen:  source /opt/ros/noetic/setup.bash; python3 gt_from_bag.py ...

Frames (from the earlier evaluation, /data/rosbag_rerun/RERUN_RECIPE.md and benchmark_utils/GT_NOKOV.py):
  * mocap topics are PoseStamped in frame `world` (NOKOV).
  * the legacy camera frame L (x forward = optical z, y left = -optical x, z up = -optical y) is
        p_L = (C_cam * corr)^T (p_world - T_cam),   corr = [[0,-1,0],[1,0,0],[0,0,1]],
    with (C_cam, T_cam) the mocap pose of /camera/current_pose (this is exactly GT_NOKOV.py).
  * the replay launch (pilot_ours*.launch) publishes odom -> t265_link identity and t265_link -> d400_depth_optical_frame with
    yaw=-90, roll=-90 deg, i.e. odom == L exactly, with the camera FIXED at the origin of odom.  So in the replay `odom` is L at
    one fixed camera pose.
  --odom static_cam (default): GT in L at a fixed reference camera pose (median position / mean rotation of /camera/current_pose over the
        bag); cam_pose.csv is odom<-optical = R_leg_opt, position 0, constant.  Matches the replay as launched for v1.
  --odom optical: GT and cam_pose in the camera OPTICAL frame d400_depth_optical_frame (x right, y down, z forward), exactly the
        frame the v1.1 trackers log in (the real-bag launch forces COARSE/REMATCH_OUTPUT_FRAME = d400_depth_optical_frame):
        p_opt = R_leg_opt^T p_L with the same fixed reference camera pose as static_cam; cam_pose.csv = identity rotation at the origin.
        Use together with calib.py --up-axis -y.
  --odom world: GT in the mocap world frame; cam_pose.csv = the moving mocap camera pose composed with R_leg_opt.  Use only if the
        v1.1 launch publishes odom = mocap world with the mocap camera pose as TF.
No frame transform is FITTED (no Umeyama).  Known unmodelled constant: the mocap body origin of the camera is not the optical centre;
that extrinsic and the head-marker-vs-centroid offset land in the detection-GT offset reported by calib.py part 2.

Only multi_3_occlusion.bag is accepted (the test bags are never read).
"""
import argparse
import os
import sys

import numpy as np

CORR = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], dtype=float)
R_LEG_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
HUMANS = {"/human_pose_1": 1, "/human_pose_2": 2, "/human_pose_3": 3}
CAM = "/camera/current_pose"


def quat_to_mat(q):
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    M = np.empty(q.shape[:-1] + (3, 3))
    M[..., 0, 0] = 1 - 2 * (y * y + z * z); M[..., 0, 1] = 2 * (x * y - z * w); M[..., 0, 2] = 2 * (x * z + y * w)
    M[..., 1, 0] = 2 * (x * y + z * w); M[..., 1, 1] = 1 - 2 * (x * x + z * z); M[..., 1, 2] = 2 * (y * z - x * w)
    M[..., 2, 0] = 2 * (x * z - y * w); M[..., 2, 1] = 2 * (y * z + x * w); M[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return M


def mat_to_quat(M):
    M = np.asarray(M, dtype=float)
    single = M.ndim == 2
    M = M[None] if single else M
    out = np.empty((len(M), 4))
    for i, m in enumerate(M):
        t = np.trace(m)
        if t > 0:
            s = 2 * np.sqrt(t + 1); w = s / 4; x = (m[2, 1] - m[1, 2]) / s; y = (m[0, 2] - m[2, 0]) / s; z = (m[1, 0] - m[0, 1]) / s
        elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
            s = 2 * np.sqrt(1 + m[0, 0] - m[1, 1] - m[2, 2]); w = (m[2, 1] - m[1, 2]) / s; x = s / 4; y = (m[0, 1] + m[1, 0]) / s; z = (m[0, 2] + m[2, 0]) / s
        elif m[1, 1] > m[2, 2]:
            s = 2 * np.sqrt(1 + m[1, 1] - m[0, 0] - m[2, 2]); w = (m[0, 2] - m[2, 0]) / s; x = (m[0, 1] + m[1, 0]) / s; y = s / 4; z = (m[1, 2] + m[2, 1]) / s
        else:
            s = 2 * np.sqrt(1 + m[2, 2] - m[0, 0] - m[1, 1]); w = (m[1, 0] - m[0, 1]) / s; x = (m[0, 2] + m[2, 0]) / s; y = (m[1, 2] + m[2, 1]) / s; z = s / 4
        q = np.array([x, y, z, w])
        out[i] = q / np.linalg.norm(q)
    return out[0] if single else out


def mean_rotation(Ms):
    """Chordal L2 mean of rotation matrices (SVD projection of the arithmetic mean)."""
    U, _, Vt = np.linalg.svd(Ms.mean(axis=0))
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    return U @ D @ Vt


def write_csv(path, cols, rows, fmts):
    with open(path, "w") as f:
        f.write(",".join(cols) + "\n")
        for r in rows:
            f.write(",".join(fm % v for fm, v in zip(fmts, r)) + "\n")


def read_pose_topics(bag_path, topics):
    import rosbag
    out = {t: [] for t in topics}
    frames = set()
    with rosbag.Bag(bag_path) as b:
        info = b.get_type_and_topic_info()[1]
        for t in topics:
            if t not in info:
                sys.exit("topic %s not in bag (has %s)" % (t, sorted(info)))
        for topic, msg, bt in b.read_messages(topics=topics):
            p, q = msg.pose.position, msg.pose.orientation
            out[topic].append((msg.header.stamp.to_sec(), bt.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            frames.add(msg.header.frame_id)
    res = {}
    for t, v in out.items():
        a = np.array(v, dtype=np.float64)
        a = a[np.argsort(a[:, 0], kind="stable")]
        keep = np.concatenate([[True], np.diff(a[:, 0]) > 0])
        res[t] = a[keep]  # columns: t, bag_t, x, y, z, qx, qy, qz, qw
    return res, frames


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--odom", choices=["static_cam", "optical", "world"], default="static_cam")
    args = ap.parse_args()
    if os.path.basename(args.bag) != "multi_3_occlusion.bag":
        sys.exit("REFUSED: only multi_3_occlusion.bag (the development bag) may be read; got %s" % args.bag)
    os.makedirs(args.out_dir, exist_ok=True)
    d, frames = read_pose_topics(args.bag, list(HUMANS) + [CAM])
    cam = d[CAM]
    lines = ["bag %s ; odom mode %s" % (args.bag, args.odom),
             "topics used: %s (person rigid bodies, gt_id = topic suffix), %s (camera mocap body); header frame_ids: %s" % (", ".join(HUMANS), CAM, sorted(frames))]
    Mc = quat_to_mat(cam[:, 5:9])
    def ang_to(M0):
        rel = np.einsum("ij,njk->nik", M0.T, Mc)
        return np.degrees(np.arccos(np.clip((np.trace(rel, axis1=1, axis2=2) - 1) / 2, -1, 1)))
    Mref = mean_rotation(Mc)
    ang_raw = ang_to(Mref)
    for _ in range(3):  # the mocap camera orientation has glitch spikes (up to ~20 deg): re-take the mean over messages within 5 deg of it
        Mref = mean_rotation(Mc[ang_to(Mref) < 5.0])
    ang = ang_to(Mref)
    lines.append("camera reference rotation = chordal mean over the messages within 5 deg of the mean (iterated 3x); plain mean was off by up to %.2f deg from some messages, %d messages (%.1f %%) lie > 5 deg from the final reference" %
                 (ang_raw.max(), int((ang > 5).sum()), 100 * (ang > 5).mean()))
    pm = np.median(cam[:, 2:5], axis=0)
    lines.append("camera msgs %d, header stamp - bag time: median %.4f s, min %.3f s" % (len(cam), np.median(cam[:, 0] - cam[:, 1]), (cam[:, 0] - cam[:, 1]).min()))
    lines.append("camera position: median %s, std %s, max abs dev from median %.4f m" % (pm.round(4), cam[:, 2:5].std(0).round(4), np.abs(cam[:, 2:5] - pm).max()))
    lines.append("camera rotation: angle to the mean rotation: median %.2f deg, 95%% %.2f deg, max %.2f deg" % (np.median(ang), np.percentile(ang, 95), ang.max()))
    Q = Mref @ CORR  # axes of the legacy camera frame L in world, static reference pose
    rows = []
    for topic, gid in HUMANS.items():
        h = d[topic]
        P = h[:, 2:5]
        Pl = (P - pm) @ Q if args.odom in ("static_cam", "optical") else P  # row-wise Q^T (p - T)
        if args.odom == "optical":
            Pl = Pl @ R_LEG_OPT  # row-wise R_leg_opt^T p_L: legacy (x fwd, y left, z up) -> optical (x right, y down, z fwd)
        for t_, (x, y, z) in zip(h[:, 0], Pl):
            rows.append((t_, gid, x, y, z))
        dt = np.diff(h[:, 0])
        lines.append("human %d (%s): %d msgs, t [%.3f, %.3f], hdr-bag lag median %.4f s, dt median %.4f s, gaps > 0.2 s: %d (max %.2f s); odom xyz range x [%.2f, %.2f] y [%.2f, %.2f] z [%.2f, %.2f]" %
                     (gid, topic, len(h), h[0, 0], h[-1, 0], np.median(h[:, 0] - h[:, 1]), np.median(dt), int((dt > 0.2).sum()), dt.max(),
                      Pl[:, 0].min(), Pl[:, 0].max(), Pl[:, 1].min(), Pl[:, 1].max(), Pl[:, 2].min(), Pl[:, 2].max()))
        if args.odom == "static_cam":
            vis = (Pl[:, 0] > 0.2) & (np.abs(Pl[:, 1]) < 1.5 * Pl[:, 0])
            lines.append("   inside the camera view cone (x>0.2, |y|<1.5x): %.1f %% of samples" % (100 * vis.mean()))
        elif args.odom == "optical":
            vis = (Pl[:, 2] > 0.2) & (np.abs(Pl[:, 0]) < 1.5 * Pl[:, 2])
            lines.append("   inside the camera view cone (optical z>0.2, |x|<1.5z): %.1f %% of samples" % (100 * vis.mean()))
    rows.sort(key=lambda r: (r[0], r[1]))
    # self-check against the scalar code of GT_NOKOV.py (R_cam = C_cam * corr; p = R_cam^-1 (p_w - T_cam)) for one message, static reference pose
    h0 = d["/human_pose_1"][0]
    ref = np.linalg.inv(Mref @ CORR) @ (h0[2:5] - pm)
    mine = (h0[2:5] - pm) @ Q
    if args.odom == "optical":
        mine = mine @ R_LEG_OPT
        ref = R_LEG_OPT.T @ ref
    lines.append("self-check vs the GT_NOKOV.py formula on one message (static pose): max abs diff %.2e m" % np.abs(ref - mine).max())
    write_csv(os.path.join(args.out_dir, "gt.csv"), ["t", "gt_id", "x", "y", "z"], rows, ["%.6f", "%d", "%.6f", "%.6f", "%.6f"])
    if args.odom == "optical":
        cp = [(t_, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0) for t_ in cam[:, 0]]
        lines.append("cam_pose.csv: identity rotation at the origin (frame = the camera optical frame itself), %d rows at the camera message stamps" % len(cp))
    elif args.odom == "static_cam":
        q = mat_to_quat(R_LEG_OPT)
        cp = [(t_, 0.0, 0.0, 0.0, q[0], q[1], q[2], q[3]) for t_ in cam[:, 0]]
        lines.append("cam_pose.csv: constant odom<-optical = R_leg_opt = [[0,0,1],[-1,0,0],[0,-1,0]], position 0 (optical centre taken at the mocap camera body origin), %d rows at the camera message stamps" % len(cp))
    else:
        qs = mat_to_quat(Mc @ CORR @ R_LEG_OPT)
        cp = [(t_, x, y, z, *qq) for t_, x, y, z, qq in zip(cam[:, 0], cam[:, 2], cam[:, 3], cam[:, 4], qs)]
        lines.append("cam_pose.csv: moving mocap camera pose composed with R_leg_opt (odom = mocap world), %d rows" % len(cp))
    write_csv(os.path.join(args.out_dir, "cam_pose.csv"), ["t", "x", "y", "z", "qx", "qy", "qz", "qw"], cp, ["%.6f"] + ["%.6f"] * 3 + ["%.8f"] * 4)
    lines.append("wrote gt.csv (%d rows, ids %s) and cam_pose.csv" % (len(rows), sorted(set(r[1] for r in rows))))
    lines.append("table_pose (rigid body on the table, not a person) is NOT written to gt.csv.")
    open(os.path.join(args.out_dir, "summary.txt"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
