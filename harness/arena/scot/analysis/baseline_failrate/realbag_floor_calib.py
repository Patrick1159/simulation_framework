#!/usr/bin/env python3
"""realbag_floor_calib.py <bag> [<depth_stamps.csv>]: static camera extrinsic for the real-robot bags (2026-11-30).
The baselines build their world cloud as p_w = R(q_mocap) * rotx * p_opt + t_mocap (pointcloud_generator chain). Measured on all
four bags: (1) the camera is static (mocap position within 2 cm of its median) but the mocap orientation jitters 1-2 deg per sample
and glitches by up to 36 deg for whole seconds (multi_2), so a static wall at 4 m jumps 8-17 cm per pose sample (p95); (2) with the
mocap orientation the floor of the cloud is tilted 4-8 deg (rigid body not aligned with the optical frame).
Correction (standard for a fixed RGB-D camera: one constant extrinsic, levelled on the floor plane):
  q0 = chordal mean of the mocap orientations within 3 deg of the sample median (glitches dropped), t0 = median mocap position;
  floor: over 30 depth frames spread over the bag, RANSAC plane on the lowest half of the points of p_w = R(q0) rotx p_opt + t0
  (|n_z| > 0.8, 2 cm band), median normal n; R_fix = rotation taking n onto +z (Rodrigues) about t0; dz = median floor height after it.
  Static pose: q_static = R_fix q0, t_static = t0 - (0, 0, dz)  -> level floor at z = 0, camera xy = mocap median.
Prints one yaml entry '<bag basename>: {q_static: [x,y,z,w], t_static: [x,y,z], ...diagnostics}'.
Optionally writes the depth-image record times (one per line) for the dev-bag scorer. Needs rosbag + numpy only."""
import os, sys, rosbag, numpy as np
FX, FY, CX, CY = 605.3289184570312, 603.8843994140625, 325.57720947265625, 242.66864013671875
RX = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)
def qm(x, y, z, w):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
def mq(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    return np.array([(R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w])
bagp = sys.argv[1]; bag = rosbag.Bag(bagp)
poses, deps, rec = [], [], []
for top, m, t in bag.read_messages(topics=['/camera/current_pose', '/d400/aligned_depth_to_color/image_raw']):
    if top == '/camera/current_pose': poses.append((t.to_sec(), m.pose))
    else: deps.append((t.to_sec(), m)); rec.append(t.to_sec())
if len(sys.argv) > 2: open(sys.argv[2], 'w').write('rec_t\n' + '\n'.join(f'{x:.6f}' for x in rec) + '\n')
pt = np.array([p[0] for p in poses]); rng = np.random.default_rng(0)
Q = np.array([[p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w] for _, p in poses]); T0 = np.array([[p.position.x, p.position.y, p.position.z] for _, p in poses])
Rs = np.array([qm(*q) for q in Q])
def angdeg(A, B): return np.degrees(np.arccos(np.clip((np.einsum('nij,ij->n', A, B) - 1) / 2, -1, 1)))
sub = Rs[np.linspace(0, len(Rs) - 1, min(300, len(Rs))).astype(int)]
Rmed = sub[int(np.argmin([np.median(angdeg(sub, r)) for r in sub]))]   # medoid start (not a glitch sample)
for _ in range(3):   # robust centre: median-like iteration, then chordal mean of the inliers
    a = angdeg(Rs, Rmed); inl = a < 3.0; M = Rs[inl].mean(0); U, _, Vt = np.linalg.svd(M); Rmed = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
R0 = Rmed; t0 = np.median(T0, 0); a0 = angdeg(Rs, R0)
fits = []
for di in np.linspace(0, len(deps) - 1, 30).astype(int):
    ts, m = deps[di]
    d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width).astype(float) / 1000.0
    v, u = np.nonzero((d > 0.2) & (d < 5.0)); z = d[v, u]
    P = np.stack([(u - CX) * z / FX, (v - CY) * z / FY, z], 1)
    t = t0
    W = P @ (R0 @ RX).T + t
    L = W[W[:, 2] < np.percentile(W[:, 2], 50)]; best = (0, None, None)
    for _ in range(300):
        a = L[rng.choice(len(L), 3, replace=False)]; n = np.cross(a[1] - a[0], a[2] - a[0])
        if np.linalg.norm(n) < 1e-9: continue
        n /= np.linalg.norm(n); n = n if n[2] > 0 else -n
        if n[2] < 0.8: continue
        k = int((abs(L @ n - n @ a[0]) < 0.02).sum())
        if k > best[0]: best = (k, n, n @ a[0])
    if best[1] is None or best[0] < 0.3 * len(L): continue
    fits.append((best[1], best[2], t, W[abs(W @ best[1] - best[2]) < 0.02]))
N = np.array([f[0] for f in fits]); n = np.median(N, 0); n /= np.linalg.norm(n)
ang = np.degrees(np.arccos(np.clip(N @ n, -1, 1)))
keep = ang < 2.0                                   # drop frames where the camera was moved / picked up
N = N[keep]; n = np.median(N, 0); n /= np.linalg.norm(n)
ax = np.cross(n, [0, 0, 1.0]); s = np.linalg.norm(ax); c = n[2]; K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]]) / s
Rfix = np.eye(3) + s * K + (1 - c) * K @ K
zs = np.concatenate([((f[3] - f[2]) @ Rfix.T + f[2])[:, 2] for f, k in zip(fits, keep) if k])
dz = float(np.median(zs)); resid = np.degrees(np.arccos(np.clip(N @ n, -1, 1)))
q = mq(Rfix @ R0); ts_ = t0 - [0, 0, dz]
print(f"{os.path.splitext(os.path.basename(bagp))[0]}: {{q_static: [{q[0]:.6f}, {q[1]:.6f}, {q[2]:.6f}, {q[3]:.6f}], t_static: [{ts_[0]:.4f}, {ts_[1]:.4f}, {ts_[2]:.4f}], "
      f"mocap_orient_inliers_3deg: {inl.mean():.3f}, mocap_dev_deg_p50_p95_max: [{np.percentile(a0,50):.2f}, {np.percentile(a0,95):.2f}, {a0.max():.2f}], "
      f"mocap_pos_dev_max: {np.linalg.norm(T0 - t0, axis=1).max():.3f}, dz: {dz:.4f}, "
      f"tilt_deg: {np.degrees(np.arccos(n[2])):.2f}, n_frames: {int(keep.sum())}, resid_deg_p90: {np.percentile(resid, 90):.2f}, floor_z_spread_p5_p95: [{np.percentile(zs,5)-dz:.3f}, {np.percentile(zs,95)-dz:.3f}]}}")
