#!/usr/bin/env python3
"""rb_score.py <bag> <tracker.csv> <frame world|legacy> [--manual] [--gt-dir D] [--calib F]: world-frame IDF1 / CLEAR-MOT of one
tracker on one real bag. One scorer for every arm (SCOT: frame legacy; DODT, DODT-L, FAPP: frame world). Prints one json line.

Moved from the laptop analysis script rb_score2.py (real-bag fix round, 2026-11-30, corrected protocol) on 2026-12-03; the scoring
code is unchanged, only where it reads its inputs changed (the GT directory and the calibration file are arguments, the GT files are
checked against gt.sha256 next to this script). Protocol, as written by its author:
  - frames = every depth image (record time); GT person = mocap /human_pose_k in WORLD (no camera-frame GT, whose per-frame mocap
    camera orientation jitters 1-2 deg and glitches up to 36 deg), nearest sample within 0.1 s;
  - visibility = the person's mocap position projects into the 640 px colour image (0.25 m edge margin) at depth 0.2-5 m under the
    STATIC camera pose (realbag_floor_calib.yaml); --manual also requires the manual appear windows (test bags only);
  - legacy-frame trackers (SCOT) are mapped to world with the same static pose (legacy -> optical (-y, -z, x) -> R rotx p + t).
Association: gate 1.0 m in xy, tracker rows within +-0.03 s of the frame (as the frozen scorer), IDF1 by global Hungarian on
co-occurrence counts, CLEAR recall by per-frame Hungarian.

Inputs:
  --gt-dir (default $REALBAG_GT, else $REALBAG_DIR/gt, else /bags/gt = the container mount): <bag>_h.csv (mocap poses of the bag,
      columns topic,rec_t,stamp,x,y,z,qx,qy,qz,qw), <bag>_depth_rec_t.csv (record time of every depth image) and, for --manual, the
      manual appear windows occlusion_obstacles.json, multi_2_obstacle_{1_hx,2_gy,3_zpy}.json. Every file it reads must match gt.sha256.
  --calib (default src/bf_baselines/config/realbag_floor_calib.yaml of this tree): the static camera pose per bag, the same file the
      baselines' pose_fix.py reads."""
import argparse, hashlib, json, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_DEFAULT = os.path.normpath(os.path.join(HERE, '..', '..', 'src', 'bf_baselines', 'config', 'realbag_floor_calib.yaml'))
SHA_FILE = os.path.join(HERE, 'gt.sha256')
# manual appear windows per bag: GT topic -> file in the GT dir (flat names; originally intermediate_statistics/<exp>/...)
MANUAL = {'occlusion': {'/human_pose_1': 'occlusion_obstacles.json'},
          'multi_2': {f'/human_pose_{i}': f'multi_2_obstacle_{i}_{n}.json' for i, n in ((1, 'hx'), (2, 'gy'), (3, 'zpy'))}}


def gt_dir_default():
    if os.environ.get('REALBAG_GT'):
        return os.environ['REALBAG_GT']
    if os.environ.get('REALBAG_DIR'):
        return os.path.join(os.environ['REALBAG_DIR'], 'gt')
    return '/bags/gt'


def load_sha(path=SHA_FILE):
    out = {}
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            h, name = line.split(None, 1)
            out[name.lstrip('*')] = h
    return out


def check_gt(gt_dir, names, sha=None):
    """Every GT file the scorer reads must be listed in gt.sha256 with the same hash (a different GT changes every number)."""
    sha = load_sha() if sha is None else sha
    for n in names:
        p = os.path.join(gt_dir, n)
        if not os.path.exists(p):
            raise SystemExit(f'rb_score: missing GT file {p}')
        if n not in sha:
            raise SystemExit(f'rb_score: {n} is not listed in {SHA_FILE}')
        h = hashlib.sha256(open(p, 'rb').read()).hexdigest()
        if h != sha[n]:
            raise SystemExit(f'rb_score: {p} sha256 {h} != {sha[n]} ({SHA_FILE})')


def score(bag, trk, frame, manual=False, gt_dir=None, calib=CALIB_DEFAULT, sha=None):
    import numpy as np, pandas as pd, yaml
    from scipy.optimize import linear_sum_assignment
    from scipy.spatial.transform import Rotation as Rot
    gt_dir = gt_dir or gt_dir_default()
    win_files = MANUAL.get(bag, {}) if manual else {}
    check_gt(gt_dir, [f'{bag}_h.csv', f'{bag}_depth_rec_t.csv'] + sorted(win_files.values()), sha)
    # ---- from here on the code of rb_score2.py (inputs by argument instead of fixed paths) ----
    GATE, TT, FX, CX = 1.0, 0.03, 605.3289184570312, 325.57720947265625
    RX = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)
    c = yaml.safe_load(open(calib))[bag]; Rs = Rot.from_quat(c['q_static']).as_matrix() @ RX; ts = np.array(c['t_static'])
    P = pd.read_csv(f'{gt_dir}/{bag}_h.csv')
    fr_t = pd.read_csv(f'{gt_dir}/{bag}_depth_rec_t.csv').rec_t.values
    WIN = {}
    for k, f in win_files.items():
        WIN[k] = [tuple(float(x) for x in s.replace(' ', '').split('-')) for s in json.load(open(f'{gt_dir}/{f}'))['appear_timezone']]
    gt = {}
    for k, g in P[P.topic.str.startswith('/human_pose')].groupby('topic'):
        g = g.sort_values('rec_t'); j = np.clip(np.searchsorted(g.rec_t.values, fr_t), 1, len(g) - 1)
        j = np.where(abs(g.rec_t.values[j - 1] - fr_t) < abs(g.rec_t.values[j] - fr_t), j - 1, j)
        xyz = g[['x', 'y', 'z']].values[j]; ok = abs(g.rec_t.values[j] - fr_t) < 0.1
        po = (xyz - ts) @ Rs                      # optical coordinates (R^T (p - t))
        z = po[:, 2]; u = CX + FX * po[:, 0] / np.maximum(z, 1e-3)
        marg = np.minimum(abs(u), abs(u - 640)) * z / FX
        ok &= (z > 0.2) & (z < 5.0) & (((u >= 0) & (u <= 640)) | (marg <= 0.25))
        if k in WIN:
            inm = np.zeros(len(fr_t), bool)
            for lo, hi in WIN[k]: inm |= (fr_t >= lo) & (fr_t <= hi)
            ok &= inm
        elif manual and bag in ('occlusion', 'multi_2'): ok[:] = False
        gt[k] = (ok, xyz[:, :2])
    T = pd.read_csv(trk); T = T[np.isfinite(T.time) & np.isfinite(T.pos_x) & np.isfinite(T.pos_y)].sort_values('time')
    if frame == 'legacy':
        po = np.stack([-T.pos_y, -T.pos_z, T.pos_x], 1); W = po @ Rs.T + ts; T = T.assign(pos_x=W[:, 0], pos_y=W[:, 1])
    tt = T.time.values; frames = []
    for fi, t in enumerate(fr_t):
        g = {k: v[1][fi] for k, v in gt.items() if v[0][fi]}
        if not g: continue
        a, b = np.searchsorted(tt, t - TT), np.searchsorted(tt, t + TT, 'right'); w = T.iloc[a:b]
        h = {tid: grp.loc[(grp.time - t).abs().idxmin(), ['pos_x', 'pos_y']].values.astype(float) for tid, grp in w.groupby('tracker_id')}
        frames.append((g, h))
    gids = sorted({k for f, _ in frames for k in f}); tids = sorted({k for _, h in frames for k in h})
    gi = {g: i for i, g in enumerate(gids)}; ti = {t: i for i, t in enumerate(tids)}; cnt = np.zeros((len(gids), max(len(tids), 1)))
    ng = nh = tp = 0; idsw = 0; last = {}
    for f, h in frames:
        ng += len(f); nh += len(h)
        for g, gp in f.items():
            for t, hp in h.items():
                if np.hypot(*(gp - hp)) <= GATE: cnt[gi[g], ti[t]] += 1
        if f and h:
            ks, ls = list(f), list(h); C = np.array([[np.hypot(*(f[a] - h[b])) for b in ls] for a in ks]); r, cc = linear_sum_assignment(C)
            for i, j in zip(r, cc):
                if C[i, j] <= GATE:
                    tp += 1
                    if ks[i] in last and last[ks[i]] != ls[j]: idsw += 1
                    last[ks[i]] = ls[j]
    r, cc = linear_sum_assignment(-cnt); idtp = cnt[r, cc].sum()
    return dict(bag=bag, tracker=trk, frame=frame, manual=manual, n_gt=ng, n_hyp=nh, ids=len(tids), idf1=round(2 * idtp / max(ng + nh, 1), 4),
                idp=round(idtp / max(nh, 1), 4), idr=round(idtp / max(ng, 1), 4), recall=round(tp / max(ng, 1), 4), prec=round(tp / max(nh, 1), 4),
                idsw=idsw, mota=round(1 - (ng - tp + nh - tp + idsw) / max(ng, 1), 4))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag'); ap.add_argument('tracker'); ap.add_argument('frame', choices=('world', 'legacy'))
    ap.add_argument('--manual', action='store_true')
    ap.add_argument('--gt-dir', default=None)
    ap.add_argument('--calib', default=CALIB_DEFAULT)
    a = ap.parse_args(argv)
    print(json.dumps(score(a.bag, a.tracker, a.frame, a.manual, a.gt_dir, a.calib)))


if __name__ == '__main__':
    sys.exit(main())
