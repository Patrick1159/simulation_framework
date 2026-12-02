#!/usr/bin/env python3
"""Shared code of the offline export-level pilot analysis (spec_pilot_prep.md, 2026-11-08).

Nothing here re-implements the adapter: the export (modes -> planner steps, merge, risk allocation) is
scot_bridge.py imported read-only; the scoring helpers are scot_bench.predictive imported read-only.

DEFINITIONS (one place, used by every script of this folder)
------------------------------------------------------------
frame            one tracker frame of the replay (sensor stamp t); the adapter state time is t and "now" = t, so the
                 planner step k (k = 0..29) is the CV prediction at tau_k = (k+1)*dt, dt = 0.2 s (horizon 6 s).
exported track   a track with mover = 1 and existence > 0 (adapter export_variant 'existence', tracker publish rule).
level            0a 1a 1b 2a 2b 2c as in scot_bridge.export_modes; kappa only for 1b.
kept mode        an exported mode with eps_h < 1, eps_h = eps/(M_kept p_h), p_h = w_h r (scot_bridge.allocate_risk); chi_h = -2 ln eps_h.
chi ellipse      step k of a kept mode: centre mu_k, semi-axes sqrt(chi_h)*(major_k, minor_k) (major/minor = 1-sigma std of the
                 2x2 position covariance at tau_k), yaw = major-axis direction.  This is the planner's ellipse WITHOUT the radii.
planner ellipse  the same with (r_obs + r_robot) = 0.3 + 0.25 m added to both semi-axes (exactly the constraint of
                 ellipsoid_constraints.py; the planner adds the radii to the semi-axes, not as a Minkowski sum).
forbidden area   area [m^2] of the UNION, over all exported tracks, kept modes and steps k = 0..29, of the chi ellipses in the plane
                 of one frame (raster, 0.1 m cells).  'A_chi' = chi ellipses (primary, used for the kappa alignment);
                 'A_plan' = planner ellipses (secondary, robustness).  Per-track variant A_trk(tau) = union area of one track's kept
                 modes at ONE step k (used for the coverage-vs-area trade-off).
coverage         the GT position of the track's pedestrian at t + tau lies inside the union of the track's chi ellipses at step
                 k = tau/dt - 1 (Mahalanobis <= chi_h in some kept mode).  Nominal (single mode, r = 1): 1 - eps = 0.95.
pseudo-obstacles sum over exported tracks of the number of kept modes (what the planner turns into ellipsoid slots; limit 12).
GT identity      a track is a pedestrian track if >= 50 % of its GT-covered frames lie within 1 m of one GT pedestrian
                 (exist_eval/analyze_existence.py rule), else 'other' (wall piece, box, ghost).
ambiguity window GT-defined, from scot_bench.labeler.find_crossing_events (pair distance has a local minimum < 1.5 m):
                 [t_event - 1 s, t_separate] (t_separate = first time after the event with distance >= 1.5 m, else t + 2 s);
                 'near event' = prediction ISSUE time in [t_event - 1 s, t_separate + 3 s] of an event the pedestrian takes part in
                 (scot_bench.evaluation.event_mask: pre 1, post 3); 'post-separation' = (t_separate, t_separate + 3 s].
                 'non-ambiguous' = issue time outside every such window of that pedestrian.
decision relevant event: labeler.label_run flag (min over the window of robot distance to the crossing point / max(robot speed,
                 0.05) <= 4 s), robot pose = camera pose.
"""
import csv
import math
import os
import sys
from collections import defaultdict

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
# Layout: <sf>/harness/arena/scot/analysis/pilot/ (this file); SCOT_SF overrides the simulation_framework root.
SF = os.environ.get("SCOT_SF") or os.path.abspath(os.path.join(HERE, "..", "..", "..", "..", ".."))
if not os.path.isdir(os.path.join(SF, "src", "mpc_nav", "scripts")):  # laptop development layout (.planning/.../pilot)
    SF = os.path.abspath(os.path.join(HERE, "..", "..", "..", "code", "simulation_framework"))
DATA = os.environ.get("PILOT_DATA", HERE)        # replay/, csv/<run>/{gt,camera}.csv, runs_all.txt
OUTDIR = os.environ.get("PILOT_OUT", HERE)       # out/ and report_*.txt go here
BRIDGE_DIR = os.path.join(SF, "src", "mpc_nav", "scripts")
BENCH_SRC = os.path.join(SF, "src", "scot_bench", "src")
try:  # scipy is absent on omen's python3; only predictive.hdr_threshold_area (not used here) needs chi2
    import scipy.stats  # noqa: F401
except ImportError:
    import types
    _m = types.ModuleType("scipy"); _s = types.ModuleType("scipy.stats"); _s.chi2 = None; _m.stats = _s
    sys.modules["scipy"] = _m; sys.modules["scipy.stats"] = _s
sys.path.insert(0, BRIDGE_DIR)
sys.path.insert(0, BENCH_SRC)
import scot_bridge as sb  # noqa: E402
from scot_bench import labeler as lab  # noqa: E402
from scot_bench import predictive as pr  # noqa: E402
from scot_bench.io_csv import load_gt_csv  # noqa: E402

EPS = 0.05
DT = 0.2
N = 30
SIGMA_A = float(os.environ.get("PILOT_SIGMA_A", "0.15"))   # G1 (2026-11-08): recalibrated value is evaluated offline only; must equal the replay's --set sigma_a
R_ROBOT = 0.25
R_OBS = 0.3
MAX_OBST = 12
LEVELS = ("0a", "1a", "1b", "2a", "2b", "2c")
LEVELS_X = LEVELS + ("2h",)  # 2h: hand-built hypotheses (see hand_modes)
TAUS = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
REPLAY = os.path.join(DATA, "replay")

CFG = dict(N=N, dt=DT, sigma_a=SIGMA_A, kappa=2.0, r_robot=R_ROBOT, min_axis=0.01)


def read_runs(path=None):
    """[(name, csvdir)]; with PILOT_DATA set the csv dir is DATA/csv/<name> (gt.csv, camera.csv copied there)."""
    rows = [l.split(None, 1) for l in open(path or os.path.join(DATA, "runs_all.txt")) if l.strip()]
    if os.environ.get("PILOT_DATA"):
        return [(n, os.path.join(DATA, "csv", n)) for n, _ in rows]
    return rows


# ----------------------------------------------------------------------------- loading
def load_replay(name):
    """-> frames (list of dict t, tracks=[dict]), base rows (top-branch state per track and frame), frame stats."""
    base = np.atleast_1d(np.genfromtxt(os.path.join(REPLAY, name + ".csv"), delimiter=",", names=True))
    modes = np.atleast_1d(np.genfromtxt(os.path.join(REPLAY, name + ".csv.modes.csv"), delimiter=",", names=True))
    keys = np.round(modes["t"] * 1000).astype(np.int64) * 100000 + modes["track_id"].astype(np.int64)
    order = np.argsort(keys, kind="stable")
    modes = modes[order]
    keys = keys[order]
    bounds = np.nonzero(np.diff(keys))[0] + 1
    starts = np.concatenate([[0], bounds])
    ends = np.concatenate([bounds, [len(keys)]])
    frames = {}
    names = modes.dtype.names
    for s, e in zip(starts, ends):
        g = modes[s:e]
        t = float(g["t"][0])
        ms = []
        for row in g:
            P = np.array([row["P%d" % i] for i in range(16)]).reshape(4, 4)
            ms.append(sb.Mode(float(row["weight"]), np.array([row["x0"], row["x1"], row["x2"], row["x3"]]), P))
        tr = dict(id=int(g["track_id"][0]), status=int(g["status"][0]), mover=int(g["mover"][0]), r=float(g["existence"][0]),
                  radius=float(g["radius"][0]), z=float(g["z"][0]), episode=int(g["episode_id"][0]),
                  amb=float(g["ambiguity_mass"][0]), ncand=int(g["n_candidates"][0]), modes=ms)
        frames.setdefault(round(t * 1000), dict(t=t, tracks=[]))["tracks"].append(tr)
    fl = [frames[k] for k in sorted(frames)]
    fr = np.atleast_1d(np.genfromtxt(os.path.join(REPLAY, name + ".csv.frames.csv"), delimiter=",", names=True))
    return fl, base, fr


def load_gt_arrays(csvdir):
    by = defaultdict(list)
    with open(os.path.join(csvdir, "gt.csv")) as f:
        for r in csv.DictReader(f):
            by[int(float(r["id"]))].append((float(r["t"]), float(r["x"]), float(r["y"])))
    return {k: np.array(sorted(set(v))) for k, v in by.items()}


def gt_pos(gt, pid, t, tol=0.12):
    a = gt[pid]
    i = np.searchsorted(a[:, 0], t)
    cand = [j for j in (i - 1, i) if 0 <= j < len(a)]
    if not cand:
        return None
    j = min(cand, key=lambda j: abs(a[j, 0] - t))
    if abs(a[j, 0] - t) > tol:
        return None
    return a[j, 1:3]


def label_tracks(base, gt):
    """track id -> GT pedestrian id or None (>= 50 % of the GT-covered frames within 1 m of one pedestrian)."""
    out = {}
    tid_all = base["track_id"].astype(int)
    for tid in np.unique(tid_all):
        m = tid_all == tid
        votes, n_gt = defaultdict(int), 0
        for t, x, y in zip(base["t"][m], base["x"][m], base["y"][m]):
            g = {pid: gt_pos(gt, pid, t) for pid in gt}
            g = {k: v for k, v in g.items() if v is not None}
            if not g:
                continue
            n_gt += 1
            p = np.array([x, y])
            pid = min(g, key=lambda k: np.linalg.norm(g[k] - p))
            if np.linalg.norm(g[pid] - p) <= 1.0:
                votes[pid] += 1
        out[int(tid)] = max(votes, key=votes.get) if (n_gt and votes and max(votes.values()) >= 0.5 * n_gt) else None
    return out


def run_events(csvdir):
    """labeler events of a run (robot pose = camera pose); static occluder polygons are not available per run -> none."""
    gtl = load_gt_csv(os.path.join(csvdir, "gt.csv"))
    cam = np.genfromtxt(os.path.join(csvdir, "camera.csv"), delimiter=",", names=True)
    _, ui = np.unique(cam["t"], return_index=True)  # a few runs have one duplicated stamp (np.gradient divides by 0)
    cam = cam[ui]
    cam_t, cam_xy, cam_yaw = cam["t"], np.stack([cam["x"], cam["y"]], 1), cam["yaw"]
    fov = lab.FovParams(87.0, 0.3, 7.0)
    L = lab.label_run(gtl, cam_t, cam_xy, cam_yaw, [], fov, ped_radius=0.25)
    return L.events


def event_windows(events):
    """pid -> list of (t0, t_sep_or_default, t_post_end, event)."""
    w = defaultdict(list)
    for e in events:
        ts = e.t_separate if e.t_separate is not None else e.t + 2.0
        for pid in (e.ped_a, e.ped_b):
            w[pid].append((e.t - 1.0, ts, ts + 3.0, e))
    return w


def phase_of(wins, pid, t):
    """'amb' (t_event-1 .. t_sep), 'post' (t_sep .. t_sep+3) or 'non' for a prediction issued at t for pedestrian pid."""
    ph = "non"
    for (t0, ts, t1, _e) in wins.get(pid, []):
        if t0 <= t <= ts:
            return "amb"
        if ts < t <= t1:
            ph = "post"
    return ph


# ----------------------------------------------------------------------------- export
HAND_RANGE = 2.5   # [m] 2h: a track whose nearest other exported track is closer than this gets the swap hypothesis
HAND_W = 0.5       # [-] 2h: weight of the swap hypothesis (maximal identity ambiguity)


def hand_modes(tr, others):
    """HAND-BUILT two-hypothesis set of the pilot (n1_method_design 6: 'continue' and 'swap'), NOT tracker output.
    continue = the tracker's best mode; swap = the same position with the velocity of the nearest other exported track
    (identity exchange; for the head-on crossing of scenes A/B this is the turn-back), covariance of the track itself.
    Applied only if another exported track lies within HAND_RANGE of the best mode."""
    best = max(sb.normalise_weights(tr["modes"]), key=lambda m: m.w)
    near, dmin = None, HAND_RANGE
    for o in others:
        ob = max(sb.normalise_weights(o["modes"]), key=lambda m: m.w)
        d = float(np.linalg.norm(ob.x[:2] - best.x[:2]))
        if d < dmin:
            near, dmin = ob, d
    if near is None:
        return [sb.Mode(1.0, best.x, best.P)]
    xs = best.x.copy()
    xs[2:] = near.x[2:]
    return [sb.Mode(1.0 - HAND_W, best.x, best.P), sb.Mode(HAND_W, xs, best.P)]


def export_frame(tracks, t, level, kappa=2.0, r_robot=R_ROBOT, variant="existence"):
    """-> list of (track dict, spec) of the tracks the adapter publishes at this frame (scot_to_tmpc.on_timer logic).
    level '2h' = hand-built continue/swap hypotheses exported with the adapter's 2a rule."""
    lv = "2a" if level == "2h" else level
    cfg = dict(CFG, export_level=lv, kappa=kappa, r_robot=r_robot)
    cand = []
    for tr in tracks:
        if not tr["mover"]:
            continue  # tracker publish rule (publish_static false)
        r = sb.export_existence(variant, tr["status"], tr["r"])
        if r is None:
            continue
        cand.append((tr, r))
    out = []
    for tr, r in cand:
        modes = tr["modes"] if level != "2h" else hand_modes(tr, [o for o, _ in cand if o is not tr])
        spec = sb.track_to_spec(sb.TrackIn(id=tr["id"], existence=float(r), radius=tr["radius"], z=tr["z"], t_state=t,
                                           modes=modes), t, cfg)
        if spec is not None:
            out.append((tr, spec))
    return out


def spec_kept(spec):
    """[(h, eps_h, chi_h)] of the modes that become pseudo-obstacles, and the number of modes received."""
    probs = [m["prob"] for m in spec["modes"]]
    return [(h, e, sb.chi_from_risk(e)) for h, e in sb.kept_modes(probs, EPS)], len(probs)


def kept_ellipses(spec, radii=0.0, steps=None):
    """array (n, 5): cx, cy, yaw, a, b for every kept mode and every step (or the given steps)."""
    kept, _ = spec_kept(spec)
    E = []
    for h, _e, chi in kept:
        s = math.sqrt(chi)
        for k, (px, py, yaw, major, minor) in enumerate(spec["modes"][h]["steps"]):
            if steps is None or k in steps:
                E.append((px, py, yaw, s * major + radii, s * minor + radii))
    return np.array(E).reshape(-1, 5)


# ----------------------------------------------------------------------------- area (raster)
def union_area(ell, res=0.1):
    """area of the union of ellipses (n,5: cx, cy, yaw, a, b) on a res-m grid."""
    if len(ell) == 0:
        return 0.0
    rad = np.maximum(ell[:, 3], ell[:, 4])
    x0, x1 = (ell[:, 0] - rad).min(), (ell[:, 0] + rad).max()
    y0, y1 = (ell[:, 1] - rad).min(), (ell[:, 1] + rad).max()
    nx, ny = int(math.ceil((x1 - x0) / res)) + 1, int(math.ceil((y1 - y0) / res)) + 1
    if nx * ny > 4_000_000:  # absurd (diffuse) mode: coarser grid
        return union_area(ell, res * 2.0)
    grid = np.zeros((ny, nx), bool)
    for cx, cy, yaw, a, b in ell:
        if a <= 0 or b <= 0:
            continue
        r = max(a, b)
        i0, i1 = max(int((cx - r - x0) / res), 0), min(int((cx + r - x0) / res) + 2, nx)
        j0, j1 = max(int((cy - r - y0) / res), 0), min(int((cy + r - y0) / res) + 2, ny)
        xs = x0 + (np.arange(i0, i1) + 0.5) * res - cx
        ys = y0 + (np.arange(j0, j1) + 0.5) * res - cy
        X, Y = np.meshgrid(xs, ys)
        c, s = math.cos(yaw), math.sin(yaw)
        u = (X * c + Y * s) / a
        v = (-X * s + Y * c) / b
        grid[j0:j1, i0:i1] |= (u * u + v * v) <= 1.0
    return float(grid.sum()) * res * res


# ----------------------------------------------------------------------------- scoring of one exported track
def spec_covers(spec, k, pt):
    """True if pt lies in the union of the chi ellipses of the kept modes of this track at step k."""
    kept, _ = spec_kept(spec)
    for h, _e, chi in kept:
        px, py, yaw, major, minor = spec["modes"][h]["steps"][k]
        dx, dy = pt[0] - px, pt[1] - py
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = dx * c + dy * s, -dx * s + dy * c
        if major > 0 and minor > 0 and (u / major) ** 2 + (v / minor) ** 2 <= chi:
            return True
    return False


def spec_step_area(spec, k, res=0.05):
    """union area of the chi ellipses of the kept modes of this track at step k."""
    ell = kept_ellipses(spec, steps={k})
    if len(ell) == 0:
        return 0.0
    if len(ell) == 1:
        return math.pi * ell[0, 3] * ell[0, 4]
    return union_area(ell, res)


def exported_gaussians(track, level, kappa, t, modes=None):
    """modes the adapter hands over BEFORE propagation (weights = w_h r), for NEES / NLL."""
    taus = sb.horizon_times(t, t, N, DT)
    thr = 2.0 * (track["radius"] + R_ROBOT)
    return sb.export_modes(track["modes"] if modes is None else modes, "2a" if level == "2h" else level, track["r"], taus, thr, kappa)


def frame_areas(ex):
    """(A_chi swept, A_plan swept, A_step mean over the 30 steps) of one frame's exported specs [m^2]; see module docstring."""
    if not ex:
        return 0.0, 0.0, 0.0
    ell = [kept_ellipses(s) for _, s in ex]
    ellp = [kept_ellipses(s, radii=R_OBS + R_ROBOT) for _, s in ex]
    E, Ep = np.vstack(ell), np.vstack(ellp)
    # per step: ellipses were stacked track by track, mode by mode, step 0..N-1 -> reshape through an index
    idx = []
    for e in ell:
        idx.append(np.arange(len(e)) % N)
    idx = np.concatenate(idx)
    a_step = float(np.mean([union_area(E[idx == k], 0.2) for k in range(N)]))
    return union_area(E), union_area(Ep), a_step


def nees_nll(modes, tau, truth):
    """NEES of the highest-weight mode and mixture NLL (weights renormalised) of the true position at horizon tau."""
    ws = np.array([m.w for m in modes], float)
    ws = ws / ws.sum()
    mus, Ss = [], []
    for m in modes:
        x, P = pr.propagate(m.x, m.P, tau, SIGMA_A)
        mu, S = pr.position_marginal(x, P)
        mus.append(mu)
        Ss.append(S)
    b = int(np.argmax(ws))
    return pr.nees(truth, mus[b], Ss[b]), -float(pr.mixture_logpdf(truth, mus, Ss, ws))


def wilson(k, n, z=1.96):
    if n == 0:
        return (float("nan"), float("nan"))
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (c - h, c + h)
