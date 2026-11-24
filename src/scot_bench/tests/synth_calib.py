"""Synthetic sim data with a KNOWN detector model, shared by the calibration/episode tests."""
import numpy as np

from scot_bench.calibrate import RunData
from scot_bench.io_csv import CameraTrack, DetFrame

FX = 554.38
TRUE = dict(sigma_px=4.0, depth_quad=0.004, sigma_body=0.08)
LAMBDA = 0.004          # clutter per m^2 per frame
FOV_DEG, RMIN, RMAX = 86.0, 0.3, 7.0


def true_pd(r):
    return np.clip(0.97 - 0.06 * (np.asarray(r, float) - 1.0), 0.0, 1.0)   # 0.97 at 1 m, 0.61 at 7 m


def make_run(seed=0, n_frames=5000, n_ped=4, dt=0.05, pd_fn=true_pd, lam=LAMBDA, noise=TRUE, run_id="synth",
             bias=(0.0, 0.0)):
    rng = np.random.RandomState(seed)
    t = np.arange(n_frames) * dt
    gt = {}
    for g in range(n_ped):
        # slow sweeps over depth 1..6.5 at distinct bearings (no mutual occlusion)
        ph = rng.rand() * 6.28
        zc = 3.75 + 2.7 * np.sin(0.15 * t * (1 + 0.1 * g) + ph)
        bearing = np.radians(-30 + 20 * g) * 0.9
        x = zc * np.cos(bearing)
        y = zc * np.sin(bearing)
        gt[g] = (t, np.stack([x, y], axis=1))
    area = np.tan(0.5 * np.radians(FOV_DEG)) * (RMAX ** 2 - RMIN ** 2)   # FOV area, axial depth limits
    frames = []
    for k in range(n_frames):
        ids, odom = [], []
        for g in range(n_ped):
            p = gt[g][1][k]
            r = p[0]   # axial depth (camera at the origin facing +x); P_D is a function of it
            if rng.rand() < float(true_pd(r) if pd_fn is None else pd_fn(r)):
                zc = p[0]   # camera at origin facing +x: depth = x, right = -y
                sl = zc * noise["sigma_px"] / FX
                sd = noise["depth_quad"] * zc * zc
                dx = bias[1] + np.hypot(sd, noise["sigma_body"]) * rng.randn()
                dr = bias[0] + np.hypot(sl, noise["sigma_body"]) * rng.randn()   # right
                ids.append(g)
                odom.append([p[0] + dx, p[1] - dr, 1.0])
        for _ in range(rng.poisson(lam * area)):
            zc = np.sqrt(rng.uniform(RMIN ** 2, RMAX ** 2))   # uniform over the trapezoid: density of z ~ z
            ids.append(100 + len(ids))
            odom.append([zc, rng.uniform(-1, 1) * zc * np.tan(np.radians(FOV_DEG) / 2), 1.0])
        odom = np.array(odom).reshape(-1, 3)
        cam = np.stack([-odom[:, 1], np.zeros(len(odom)), odom[:, 0]], axis=1)   # optical (x right, y down, z fwd)
        frames.append(DetFrame(t[k], ids, cam, odom, np.full((len(odom), 3), 0.5)))
    cam = CameraTrack(t, np.zeros((n_frames, 2)), np.zeros(n_frames))
    return RunData(run_id, gt, frames, cam, [], 0.25, FX)
