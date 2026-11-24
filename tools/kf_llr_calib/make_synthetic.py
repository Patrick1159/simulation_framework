#!/usr/bin/env python3
"""Synthetic K6 logs for testing calib.py.

Constant-velocity targets with known CWNA process noise q and a known depth-dependent R(z), seen by a static
camera at a non-trivial pose; a correctly specified KF (the same model, the same q and R) produces the log schemas
of impl_plan.md exactly.  Fine-stage association follows spec K4 (gate, kinematic LLR + appearance LLR, Hungarian with
non-assignment cost 0).  Writes the run dir, gt.csv, cam_pose.csv and truth.json (the true parameters).

Independent of calib.py on purpose (no shared code), so the recovery is a real test.
"""
import argparse
import gzip
import json
import math
import os

import numpy as np
import pandas as pd
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

R_LEG_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)  # p_legacy = R p_optical


def qmat(dt, qa):
    Q = np.zeros((6, 6))
    for k in range(3):
        Q[k, k] = qa[k] * dt ** 3 / 3
        Q[k, k + 3] = Q[k + 3, k] = qa[k] * dt ** 2 / 2
        Q[k + 3, k + 3] = qa[k] * dt
    return Q


def Fmat(dt):
    F = np.eye(6)
    F[0, 3] = F[1, 4] = F[2, 5] = dt
    return F


class KF:
    H = np.hstack([np.eye(3), np.zeros((3, 3))])

    def __init__(self, t, z, R, qa):
        self.t, self.qa = t, qa
        self.x = np.concatenate([z, np.zeros(3)])
        self.P = np.zeros((6, 6)); self.P[:3, :3] = R; self.P[3:, 3:] = np.eye(3)
        self.last_upd = t

    def predict(self, t):
        dt = t - self.t
        if dt > 1e-9:
            F = Fmat(dt)
            self.x = F @ self.x
            self.P = F @ self.P @ F.T + qmat(dt, self.qa)
            self.t = t

    def innov(self, z, R):
        S = self.P[:3, :3] + R
        nu = z - self.x[:3]
        return nu, S

    def update(self, z, R):
        nu, S = self.innov(z, R)
        K = np.linalg.solve(S, self.H @ self.P).T
        I = np.eye(6) - K @ self.H
        self.x = self.x + K @ nu
        self.P = I @ self.P @ I.T + K @ R @ K.T
        self.last_upd = self.t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--q-xy", type=float, default=0.3)
    ap.add_argument("--q-z", type=float, default=0.02)
    ap.add_argument("--a-d", type=float, default=0.04)
    ap.add_argument("--b-d", type=float, default=0.012)
    ap.add_argument("--a-l", type=float, default=0.02)
    ap.add_argument("--b-l", type=float, default=0.008)
    ap.add_argument("--duration", type=float, default=150.0)
    ap.add_argument("--n-episodes", type=int, default=60)
    ap.add_argument("--ep-len", type=float, default=8.0)
    ap.add_argument("--p-det", type=float, default=0.9)
    ap.add_argument("--clutter", type=float, default=0.3, help="clutter detections per frame")
    ap.add_argument("--beta", type=float, default=0.05)
    ap.add_argument("--gate", type=float, default=11.34)
    ap.add_argument("--l-clip", type=float, default=4.0)
    ap.add_argument("--r-true-depth", action="store_true", help="filter R evaluated at the TRUE depth (removes the Jensen effect of R(z_meas))")
    ap.add_argument("--partner-sep", type=float, nargs=2, default=[0.6, 1.0], help="depth separation range of convoy partners (m)")
    ap.add_argument("--jump-prob", type=float, default=0.0, help="heavy-tail test: probability that a detection's centroid jumps (extra isotropic optical-frame displacement, the filter's R is NOT inflated)")
    ap.add_argument("--jump-sigma", type=float, default=0.3, help="std (m) of one coordinate of a jump")
    ap.add_argument("--gt-dz", type=float, default=0.8, help="GT (head marker) above the detection centroid")
    ap.add_argument("--gt-off-xy", type=float, nargs=2, default=[0.04, -0.03])
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=False)
    rng = np.random.default_rng(args.seed)
    qa = np.array([args.q_xy, args.q_xy, args.q_z])
    FPS = 30.0
    dt_f = 1.0 / FPS
    # camera pose odom<-optical: yaw 0.3 rad, position (0.5,-0.3,0.8); odom<-legacy = Rz(yaw) (legacy axes: x fwd, y left, z up)
    yaw, cpos = 0.3, np.array([0.5, -0.3, 0.8])
    Rz = Rotation.from_euler("z", yaw).as_matrix()
    C = Rz @ R_LEG_OPT  # odom <- optical
    quat = Rotation.from_matrix(C).as_quat()

    def to_odom(pl):  # legacy-camera coordinates -> odom
        return cpos + pl @ Rz.T

    def Rodom(zdepth):
        sd = args.a_d + args.b_d * zdepth ** 2
        sl = args.a_l + args.b_l * zdepth
        Rc = np.diag([sl ** 2, sl ** 2, sd ** 2])  # optical x,y,z
        return C @ Rc @ C.T

    def depth_of(p_odom):  # optical-axis depth
        return float((C.T @ (p_odom - cpos))[2])

    # ---- episodes (true process, simulated on the 30 Hz frame grid exactly) ----
    frames = np.arange(0.0, args.duration, dt_f) + 1765266991.0
    eps = []
    n_ep = args.n_episodes
    for i in range(n_ep):
        if i % 2 == 1 and eps:  # convoy partner of previous episode: close and similar velocity, same time
            prev = eps[-1]
            t0 = prev["t0"]
            p0 = prev["p0"] + np.array([rng.uniform(args.partner_sep[0], args.partner_sep[1]) * rng.choice([-1, 1]), rng.uniform(-0.15, 0.15), 0.0])  # behind/in front along the depth axis
            v0 = prev["v0"] + rng.normal(0, 0.15, 3) * np.array([1, 1, 0.1])
        else:
            t0 = frames[0] + rng.uniform(0, args.duration - args.ep_len - 1)
            p0 = np.array([rng.uniform(1.8, 5.5), rng.uniform(-1.2, 1.2), rng.uniform(-0.1, 0.1)])
            v0 = rng.normal(0, 0.5, 3) * np.array([1, 1, 0.05])
        eps.append(dict(id=i + 1, t0=t0, t1=t0 + args.ep_len, p0=p0, v0=v0))
    for e in eps:
        kk = np.where((frames >= e["t0"]) & (frames <= e["t1"]))[0]
        e["k"] = kk
        x = np.concatenate([e["p0"], e["v0"]])
        traj = [x.copy()]
        Q = qmat(dt_f, qa); L = np.linalg.cholesky(Q + 1e-15 * np.eye(6)); F = Fmat(dt_f)
        for _ in range(len(kk) - 1):
            x = F @ x + L @ rng.normal(size=6)
            traj.append(x.copy())
        e["traj"] = np.array(traj)  # legacy-camera coords
        e["pos_odom"] = to_odom(e["traj"][:, :3])
        # occlusion window
        oc0 = e["t0"] + rng.uniform(2.0, args.ep_len - 2.5)
        e["occ"] = (oc0, oc0 + rng.uniform(0.4, 1.0))
    # ---- GT file: 50 Hz, head marker offset, tiny noise (true positions are at frame times; interpolate to 50 Hz) ----
    gt_rows = []
    for e in eps:
        tk = frames[e["k"]]
        tg = np.arange(tk[0], tk[-1], 0.02)
        for tt in tg:
            pass
        pos = np.stack([np.interp(tg, tk, e["pos_odom"][:, c]) for c in range(3)], axis=1)
        pos = pos + np.array([args.gt_off_xy[0], args.gt_off_xy[1], args.gt_dz]) + rng.normal(0, 0.002, pos.shape)
        gt_rows.append(pd.DataFrame({"t": tg, "gt_id": e["id"], "x": pos[:, 0], "y": pos[:, 1], "z": pos[:, 2]}))
    gt = pd.concat(gt_rows).sort_values("t")
    gt.to_csv(os.path.join(args.out, "gt.csv"), index=False, float_format="%.6f")
    pd.DataFrame({"t": [frames[0] - 1, frames[-1] + 1], "x": cpos[0], "y": cpos[1], "z": cpos[2], "qx": quat[0], "qy": quat[1], "qz": quat[2], "qw": quat[3]}
                 ).to_csv(os.path.join(args.out, "cam_pose.csv"), index=False, float_format="%.8f")

    # ---- appearance model (analytic, used for the cost and as the ground truth for the LLR check) ----
    mu_s, sd_s, mu_d, sd_d = 0.75, 0.12, 0.25, 0.20

    def llr_true(s):
        return (-0.5 * ((s - mu_s) / sd_s) ** 2 - math.log(sd_s)) - (-0.5 * ((s - mu_d) / sd_d) ** 2 - math.log(sd_d))

    # ---- simulate frames ----
    L = {k: [] for k in ["coarse_dets", "coarse_nis", "fine_assoc", "fine_cands", "fine_tracks", "fine_nis"]}
    coarse = {}  # episode id -> KF
    fine = {}  # track id -> dict(kf, src (descriptor source gt id))
    next_trk = 1000
    ep_of_trk = {}
    for k, t in enumerate(frames):
        active = [e for e in eps if e["t0"] <= t <= e["t1"]]
        dets = []  # (gt_id or 0 for clutter, z_odom, R, depth)
        for e in active:
            j = k - e["k"][0]
            if e["occ"][0] <= t <= e["occ"][1] or rng.random() > args.p_det:
                continue
            p = e["pos_odom"][j]
            Rtrue = Rodom(depth_of(p))
            z = p + rng.multivariate_normal(np.zeros(3), Rtrue)
            if args.jump_prob > 0 and rng.random() < args.jump_prob:
                z = z + C @ rng.normal(0, args.jump_sigma, 3)
            dep = depth_of(z)
            dets.append((e["id"], z, Rtrue if args.r_true_depth else Rodom(dep), dep))
        for _ in range(rng.poisson(args.clutter)):
            pl = np.array([rng.uniform(1.5, 6), rng.uniform(-2, 2), rng.uniform(-0.1, 0.1)])
            z = to_odom(pl[None])[0]
            dep = depth_of(z)
            dets.append((0, z, Rodom(dep), dep))
        order = rng.permutation(len(dets))
        dets = [dets[i] for i in order]
        for bi, (gid, z, R, dep) in enumerate(dets):
            L["coarse_dets"].append([t, bi, *z, dep, R[0, 0], R[0, 1], R[0, 2], R[1, 1], R[1, 2], R[2, 2]])
        # coarse stage (oracle association, no gate)
        for bi, (gid, z, R, dep) in enumerate(dets):
            if gid == 0:
                continue
            if gid not in coarse:
                coarse[gid] = KF(t, z, R, qa)
                continue
            kf = coarse[gid]
            tsu = t - kf.last_upd
            kf.predict(t)
            nu, S = kf.innov(z, R)
            L["coarse_nis"].append([t, gid, tsu, float(nu @ np.linalg.solve(S, nu)), float(np.linalg.slogdet(S)[1]), *nu])
            kf.update(z, R)
        # fine stage
        # observed=0 rows: coarse track alive but no detection (occlusion / miss)
        cand_rows = []
        detgids = {d[0] for d in dets if d[0]}
        ci = 0
        cands = []
        for bi, (gid, z, R, dep) in enumerate(dets):
            cands.append(dict(idx=ci, box=bi, obs=1, z=z, R=R, dep=dep, gid=gid))
            ci += 1
        for gid in coarse:
            if gid not in detgids and any(e["id"] == gid for e in active):
                cands.append(dict(idx=ci, box=-1, obs=0, z=None, R=None, dep=np.nan, gid=gid))
                ci += 1
        for c in cands:
            L.setdefault("truth_cands", []).append([t, c["idx"], c["gid"]])
            if c["obs"]:
                R = c["R"]
                L["fine_cands"].append([t, c["idx"], c["box"], 1, *c["z"], c["dep"], R[0, 0], R[0, 1], R[0, 2], R[1, 1], R[1, 2], R[2, 2]])
            else:
                L["fine_cands"].append([t, c["idx"], c["box"], 0] + [np.nan] * 10)
        obs = [c for c in cands if c["obs"]]
        # tracks: birth at first detection of an episode id (oracle birth); dead if no update for 3 s
        for tid in list(fine):
            if t - fine[tid]["kf"].last_upd > 3.0:
                del fine[tid]
        born_ids = {v["src0"] for v in fine.values()}
        newborn = set()
        for c in obs:
            if c["gid"] and c["gid"] not in born_ids and c["gid"] in {e["id"] for e in active}:
                # birth only if no existing track gates it (cheap approximation: birth when the episode has no track at all)
                kf = KF(t, c["z"], c["R"], qa)
                fine[next_trk] = dict(kf=kf, src=c["gid"], src0=c["gid"])
                newborn.add(next_trk); born_ids.add(c["gid"])
                L["fine_tracks"].append([t, next_trk, *kf.x, *np.diag(kf.P), 0.0, 1])
                c["used_birth"] = True
                next_trk += 1
        tids = [i for i in fine if i not in newborn]
        obs2 = [c for c in obs if not c.get("used_birth")]
        for tid in tids:
            fine[tid]["kf"].predict(t)
        pairs = {}
        for tid in tids:
            kf = fine[tid]["kf"]
            for c in obs2:
                nu, S = kf.innov(c["z"], c["R"])
                d2 = float(nu @ np.linalg.solve(S, nu))
                if d2 > args.gate:
                    continue
                ld = float(np.linalg.slogdet(S)[1])
                llr_kin = -0.5 * d2 - 0.5 * (ld + 3 * math.log(2 * math.pi)) - math.log(args.beta)
                same = (c["gid"] == fine[tid]["src"])
                s = rng.normal(mu_s, sd_s) if same else rng.normal(mu_d, sd_d)
                s = float(np.clip(s, -1, 1))
                la = float(np.clip(llr_true(s), -args.l_clip, args.l_clip))
                pairs[(tid, c["idx"])] = dict(d2=d2, ld=ld, kin=llr_kin, s=s, app=la, tot=llr_kin + la, tsu=t - kf.last_upd)
        assigned = set()
        if tids and obs2:
            n, m = len(tids), len(obs2)
            BIG = 1e6
            Cm = np.full((n + m, n + m), BIG)
            for a, tid in enumerate(tids):
                for b, c in enumerate(obs2):
                    p = pairs.get((tid, c["idx"]))
                    if p and p["tot"] > 0:
                        Cm[a, b] = -p["tot"]
            for a in range(n):
                Cm[a, m + a] = 0.0
            for b in range(m):
                Cm[n + b, b] = 0.0
            Cm[n:, m:] = 0.0
            Cm = Cm - Cm.min()
            r, cc = linear_sum_assignment(Cm)
            for a, b in zip(r, cc):
                if a < n and b < m and (tids[a], obs2[b]["idx"]) in pairs and pairs[(tids[a], obs2[b]["idx"])]["tot"] > 0:
                    assigned.add((tids[a], obs2[b]["idx"]))
        cby = {c["idx"]: c for c in obs2}
        for (tid, ci_), p in pairs.items():
            c = cby[ci_]
            L["fine_assoc"].append([t, tid, ci_, c["box"], p["tsu"], p["d2"], p["ld"], p["kin"], p["s"], p["app"], int((tid, ci_) in assigned)])
        for (tid, ci_) in assigned:
            kf = fine[tid]["kf"]; c = cby[ci_]; p = pairs[(tid, ci_)]
            L["fine_nis"].append([t, tid, p["tsu"], p["d2"], p["ld"]])
            kf.update(c["z"], c["R"])
            fine[tid]["src"] = c["gid"]
        for tid in tids:
            kf = fine[tid]["kf"]
            upd = int(any(a[0] == tid for a in assigned))
            L["fine_tracks"].append([t, tid, *kf.x, *np.diag(kf.P), t - kf.last_upd, upd])
    cols = {
        "coarse_dets": ["stamp", "box_idx", "meas_x", "meas_y", "meas_z", "depth", "R00", "R01", "R02", "R11", "R12", "R22"],
        "coarse_nis": ["stamp", "track_id", "t_since_update", "d2", "logdetS", "nu_x", "nu_y", "nu_z"],
        "fine_assoc": ["stamp", "track_id", "cand_idx", "cand_box_id", "t_since_update", "d2", "logdetS", "llr_kin", "s", "llr_app", "assigned"],
        "fine_cands": ["stamp", "cand_idx", "cand_box_id", "observed", "meas_x", "meas_y", "meas_z", "depth", "R00", "R01", "R02", "R11", "R12", "R22"],
        "fine_tracks": ["stamp", "track_id", "x", "y", "z", "vx", "vy", "vz", "P00", "P11", "P22", "P33", "P44", "P55", "t_since_update", "updated"],
        "fine_nis": ["stamp", "track_id", "t_since_update", "d2", "logdetS"],
    }
    pd.DataFrame(L.pop("truth_cands"), columns=["stamp", "cand_idx", "true_gid"]).to_csv(os.path.join(args.out, "truth_cands.csv"), index=False, float_format="%.6f")
    for nme, rows in L.items():
        df = pd.DataFrame(rows, columns=cols[nme])
        with gzip.open(os.path.join(args.out, nme + ".csv.gz"), "wt") as f:
            df.to_csv(f, index=False, float_format="%.6f")
        print(nme, len(df))
    truth = dict(q_xy=args.q_xy, q_z=args.q_z, a_d=args.a_d, b_d=args.b_d, a_l=args.a_l, b_l=args.b_l,
                 gt_offset_odom=[args.gt_off_xy[0], args.gt_off_xy[1], args.gt_dz], appearance=dict(mu_same=mu_s, sd_same=sd_s, mu_diff=mu_d, sd_diff=sd_d),
                 camera_pos=cpos.tolist(), camera_yaw=yaw, seed=args.seed)
    json.dump(truth, open(os.path.join(args.out, "truth.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
