"""Scene-validity check of the pilot scenes: a scripted encounter is valid only if the pedestrian is visible early enough to yield.

  check_scene(path) -> {valid, rows, post_violations, ...}    (library; used by harness/debug/scot_debug_gen.py, debug launcher `gen` mode)
The pilot-set driver (CLI, seed selection, validity tables, the gtcoll validation) was deleted in round 3 (2026-12-02); scenes/pilot_v1 keeps its tables.

RULE (coordinator, 2026-11-24). For every interacting pedestrian of a scene:
    lead = t_mind - t_entry          t_mind  time of the minimum robot-pedestrian centre distance of the NOMINAL episode
                                     t_entry start of the continuous visibility interval that carries the decision time t_dec = t_mind - t_min
    t_min  = the time needed to yield: the smallest L for which a collision-free trajectory exists from the nominal robot state at t_mind - L (reachable-set search below)
    valid  = a visibility interval starts at or before t_dec = t_mind - t_min (equivalently lead >= t_min). Invalid: first visible only after t_dec (overtake from behind), never visible,
             or no yield trajectory exists (t_min = inf). Reported besides: seen_at_decision (that interval still carries t_dec, within the 0.5 s coast) and strict_valid (all interacting peds seen at decision).
    scene valid = every interacting pedestrian valid. Interacting = ids in study.interactions[*].ids  UNION  every pedestrian with nominal min distance < D_ENC (2.0 m).

RULE 2 (post-encounter re-approach, 2026-11-24). After a pedestrian's scripted encounter its remaining script must not bring it back to the robot from outside the FOV:
  (a) the robot may be late: for every robot lateness Delta in {0, 0.5, ..., ALLOWANCE_S} (the nominal robot stands still for Delta after the last pedestrian trigger, as in --delays;
      the pedestrian clocks are latched at their triggers and do not move) take the episode of that robot. The first encounter of a pedestrian is its first interval with centre
      distance < D_ENC = 2.0 m; it ends at the first later sample with distance >= D_ENC. After that, the pedestrian must not be < D_ENC from the robot at any sample at which it is
      not visible (VISIBLE below, a gap of up to the 0.5 s coast counts as visible). Evaluated over the whole scene, the nominal robot parked at its goal after arrival.
  (A goal-zone clause (b) -- no pedestrian within 2.0 m of the goal between its closest approach and t_goal_nominal + allowance -- was part of this rule until 2026-11-24 and was
  DROPPED by coordinator/user decision: it was never approved and also rejects visible same-direction flow. It is no longer computed.)
  ALLOWANCE_S = 4.0 s: the largest measured lateness of the robot behind the nominal arrival time (t_lag + route/vref) on the ten final-code oracle runs of seed 1001 (r-* runs on omen,
  /data/scot_pilot/runs: P1 2.81 2.96 3.79 2.82 s, P2 2.92 2.76 s, P5 1.60 3.25 3.59 2.48 s; max 3.79 s, rounded up to the 0.5 s grid); front ends that brake on false tracks are later
  (SCOT v1.1 on P5 s1001: 6.70 and 8.08 s) and are not covered, the allowance is the GT/oracle robot's. scene valid = rule 1 AND rule 2 (= clause (a)).

VISIBLE = the camera-limited oracle's definition: some part of the body disc (radius = the scene's pedestrian radius) lies inside the depth camera's horizontal FOV
(scene `camera.h_fov_deg`, 87 deg) and the axial depth range [min_depth, max_depth] = [0.3, 7.0] m, with a line of sight not blocked by the KNOWN static world (walls and racks of the
Arena map + the footprints of the episode's static clutter = known_static.KnownStatic semantics, free rule of map_check.OccMap) and not blocked by another pedestrian's disc.
The disc is sampled at its centre + 8 points at r/2 + 16 points on the rim; a sample counts if it is inside the FOV wedge and its ray (camera -> sample) is free. The camera is the
base_link position + 0.18 m along the heading (camera_extrinsic.json), level, looking along the heading. Gaps shorter than GOAL_SETTLE_S = 1.0              # harness goal settle time (planning_metrics goal_settle_s)
GAP_S = 0.5 s (the oracle's coast time) do not end a visibility interval.

NOMINAL robot = along the episode's A* reference path (arena_astar_path.plan on the known static map, robot radius from the scene, same call as the harness) from rest at t_lag
(scene study.t_lag), at the reference speed vref (scene study.vref), constant speed (option --ramp: acceleration A_ACC to vref), heading = path tangent, stopped at the goal.
t = 0 is GO. Pedestrian script time: `time` mode tau = t; `progress` mode (scene study.start_mode, as arena_scene_node.StartClocks) tau = tau* + t - T_f from the first time T_f
the nominal robot's progress (projection on the straight start->goal segment) reaches s*, held at the first sample before.

t_min (reachable set, ported from gtcoll/scripts/feas.py): unicycle (x, y, psi, v), controls a in {-2, -1, 0, 1} m/s^2 x w in {-1.2, -0.5, 0, 0.5, 1.2} rad/s, v in [0, 1.5] m/s,
step 0.2 s (4 substeps), the first DELAY = 0.3 s the previous command is held (a = 0, w = 0). Collision-free = static: distance to the nearest occupied cell of the known static map
>= robot radius (0.25 m); pedestrians: centre distance >= C_PED = 0.50 m + DELTA at every substep. State hashing (x, y, psi, v) at (0.12 m, 0.12 m, 0.2 rad, 0.25 m/s), at most 6000
states per layer (random subsample, fixed seed). Horizon t_mind + T_AFTER (1.5 s). The start time is scanned downwards in lead: L = 0, 0.5, 1.0, ... (first feasible L), then refined in
0.1 s steps inside the last 0.5 s. t_min = that L (inf if nothing up to L_MAX = 8 s is feasible).
DELTA = 0.5 - sqrt(0.25 - (2.9 * 0.1)^2) = 0.0927 m (STATUS_kfllr_pilot.md: "delta = 0.5-sqrt(0.25-(2.9*0.1)^2) ~0.09 m on exported radius"): the planner's exported obstacle radius
carries this margin so that a pass at the 0.50 m collision criterion survives a 0.1 s sampling step at a closing speed of 2.9 m/s; computed here from those numbers, not re-derived physically.

"""
import os
for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_k, "1")
import math
import sys

import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt

HERE = os.path.dirname(os.path.abspath(__file__))
SCOT = os.path.dirname(HERE)
SF = os.path.abspath(os.path.join(SCOT, "..", "..", ".."))
for _p in (os.path.join(SF, "src", "scot_bench", "src"), SCOT):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import map_check                                                    # noqa: E402
from arena_astar_path import plan as astar_plan, clutter_polys      # noqa: E402
from known_static import KnownStatic, rasterise_polygons            # noqa: E402

WORLDS = os.path.join(SCOT, "worlds")

# ---- constants of the rule ------------------------------------------------------------------------------------------------------------------------------------------------
D_ENC = 2.0                      # interacting if nominal min distance < D_ENC [m] (the harness encounter threshold)
DELTA = 0.5 - math.sqrt(0.25 - (2.9 * 0.1) ** 2)
R_COLL = 0.50                    # collision criterion: robot disc 0.25 + pedestrian disc 0.25 [m]
C_PED = R_COLL + DELTA           # pedestrian centre distance the yield trajectory must keep
CAM_FWD = 0.18                   # camera x offset on base_link [m]
GOAL_SETTLE_S = 1.0              # harness goal settle time (planning_metrics goal_settle_s)
GAP_S = 0.5                      # visibility gap bridged (oracle coast time) [s]
A_BRAKE, A_ACC, W_MAX, V_MAX = 2.0, 1.0, 1.2, 1.5        # planner limits (gtcoll lib.py: solver_model bounds)
STEP, SUB, T_AFTER, DELAY = 0.2, 4, 1.5, 0.3
L_MAX, L_COARSE, L_FINE = 8.0, 0.5, 0.1
MAX_STATES = 6000
A_SET = np.array([-A_BRAKE, -A_BRAKE / 2, 0.0, A_ACC])
W_SET = np.array([-W_MAX, -0.5, 0.0, 0.5, W_MAX])
DT = 0.05                        # evaluation grid [s] (= scene dt, = the substep h)
N_RING, N_HALF = 16, 8
ALLOWANCE_S = 4.0                # robot lateness behind the nominal arrival that rule 2 must survive [s] (see the docstring for the measurement)
ALLOW_STEP_S = 0.5


# ---- scene loading ------------------------------------------------------------------------------------------------------------------------------------------------------
class Scene(object):
    def __init__(self, path_or_dict, path=None):
        raw = path_or_dict if isinstance(path_or_dict, dict) else yaml.safe_load(open(path_or_dict))
        self.raw, self.path = raw, path or (path_or_dict if isinstance(path_or_dict, str) else "")
        self.id = raw["scenario_id"]
        st = raw.get("study") or {}
        self.study = st
        self.world = raw["arena"]["world"] if (raw.get("arena") or {}).get("world") else raw["world"]
        self.off = np.array((raw.get("arena") or {}).get("offset", [0.0, 0.0]), float)
        rb = raw["robot"]
        self.start = np.array(rb["start"][:2], float) + self.off
        self.goal = np.array(rb["goal"][:2], float) + self.off
        self.r_rob = float(rb.get("radius", 0.25))
        cam = raw.get("camera") or {}
        self.half_fov = math.radians(float(cam.get("h_fov_deg", 87.0))) / 2.0
        self.zmin = float(cam.get("min_depth", cam.get("min_range", 0.3)))
        self.zmax = float(cam.get("max_depth", cam.get("max_range", 7.0)))
        self.vref = float(st.get("vref", (raw.get("design") or {}).get("vref", 1.2)))
        self.t_lag = float(st.get("t_lag", (raw.get("design") or {}).get("t_lag", 0.75)))
        self.mode = str(st.get("start_mode", "time"))
        self.duration = float(raw["duration"])
        self.peds = []
        for p in raw["pedestrians"]:
            if "kind" in p:
                continue
            tr = p["trajectory"]
            xy = np.array(tr["xy"], float) + self.off
            t = float(tr.get("t0", 0.0)) + np.arange(len(xy)) * float(tr.get("dt", raw.get("dt", DT)))
            self.peds.append({"id": int(p["id"]), "r": float(p.get("radius", 0.25)), "t": t, "xy": xy, "start": p.get("start")})
        self.interaction_ids = sorted({int(i) for it in (st.get("interactions") or []) for i in it.get("ids", [])})
        self._static = None
        self._path = None

    # known static world --------------------------------------------------------------------------------------------------------------------------------------------
    def static(self, occluding_only=False):
        """(KnownStatic occupancy for the robot (all footprints), occupancy for the line of sight). occluding_only: clutter with occludes False (low objects) does not block the view."""
        if self._static is None:
            mdir = os.path.join(WORLDS, self.world, "map")
            polys, _ = clutter_polys(self.raw)
            ks = KnownStatic(mdir, None)
            ks.occ = ks.occ | rasterise_polygons(ks.occ.shape, ks.to_px, polys) if polys else ks.occ
            los = ks
            ents = (self.raw.get("arena") or {}).get("clutter") or []
            if occluding_only and any(isinstance(e, dict) and e.get("occludes") is False for e in ents):
                keep = [pl for pl, e in zip(polys, ents) if not (isinstance(e, dict) and e.get("occludes") is False)]
                los = KnownStatic(mdir, None)
                los.occ = los.occ | rasterise_polygons(los.occ.shape, los.to_px, keep) if keep else los.occ
            self._static = (ks, los)
        return self._static

    def ref_path(self):
        """A* path (dense 0.1 m, s) exactly as the harness computes it (scene clutter, robot radius)."""
        if self._path is None:
            m = map_check.load(self.world, WORLDS)
            polys, _ = clutter_polys(self.raw)
            res = astar_plan(m, polys, tuple(self.start), tuple(self.goal), self.r_rob)
            d = res["dense"]
            s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(d, axis=0).T))])
            self._path = (d, s)
        return self._path


# ---- nominal robot and pedestrian clocks ------------------------------------------------------------------------------------------------------------------------------
def hold_progress(sc):
    """arc length at which the delay diagnostic stops the robot: 1 m after the last pedestrian trigger (the clocks are already latched)."""
    return 1.0 + max([float(p["start"]["s_trigger_m"]) for p in sc.peds if p.get("start")] + [0.0])


def nominal_robot(sc, t, ramp=False, delay=0.0):
    """(xy (T,2), yaw (T,), v (T,)) of the nominal robot at times t (since GO). delay > 0 (robustness diagnostic only, not part of the rule): the robot stands still for `delay` seconds
    at the arc length hold_progress(sc), as if it had yielded to an earlier pedestrian; the pedestrian clocks (latched at their triggers) are unaffected."""
    d, s = sc.ref_path()
    L = s[-1]
    tt = np.maximum(t - sc.t_lag, 0.0)
    held = np.zeros(len(tt), bool)
    if delay > 0:
        t_h = hold_progress(sc) / sc.vref
        held = (tt > t_h) & (tt <= t_h + delay)
        tt = np.where(tt > t_h + delay, tt - delay, np.minimum(tt, t_h))
    if ramp:
        ta = sc.vref / A_ACC
        sa = 0.5 * A_ACC * ta * ta
        sp = np.where(tt < ta, 0.5 * A_ACC * tt * tt, sa + sc.vref * (tt - ta))
        v = np.where(tt < ta, A_ACC * tt, sc.vref)
    else:
        sp, v = sc.vref * tt, np.full_like(tt, sc.vref)
    v = np.where((sp >= L) | (t < sc.t_lag) | held, 0.0, v)
    sp = np.minimum(sp, L)
    xy = np.stack([np.interp(sp, s, d[:, 0]), np.interp(sp, s, d[:, 1])], -1)
    tg = np.gradient(d, axis=0)
    yaw_d = np.unwrap(np.arctan2(tg[:, 1], tg[:, 0]))
    k = 5                                                           # 0.5 m moving average of the heading
    pad = np.concatenate([np.repeat(yaw_d[:1], k), yaw_d, np.repeat(yaw_d[-1:], k)])
    yaw_d = np.convolve(pad, np.ones(2 * k + 1) / (2 * k + 1), mode="valid")
    yaw = np.interp(sp, s, yaw_d)
    return xy, yaw, v


def route_progress(xy, a, b):
    ab = b - a
    L = float(np.linalg.norm(ab))
    return np.clip(((xy - a) @ ab) / L, 0.0, L)


def ped_clock(sc, ped, t, rob_xy):
    """script time tau(t) of one pedestrian; HELD (-inf) before its group fires (progress mode)."""
    if sc.mode != "progress" or not ped.get("start"):
        return t
    st = ped["start"]
    s_star, tau_star = float(st["s_trigger_m"]), float(st["tau_trigger_s"])
    prog = np.maximum.accumulate(route_progress(rob_xy, sc.start, sc.goal))
    k = int(np.argmax(prog >= s_star)) if (prog >= s_star).any() else None
    if k is None:
        return np.full_like(t, -1e9)
    if k == 0:
        T_f = t[0]
    else:
        fr = (s_star - prog[k - 1]) / max(prog[k] - prog[k - 1], 1e-12)
        T_f = t[k - 1] + fr * (t[k] - t[k - 1])
    ped["T_f"] = float(T_f)
    return np.where(t >= T_f, tau_star + (t - T_f), -1e9)


def ped_positions(sc, t, rob_xy):
    """(n_ped, T, 2) world positions at nominal times t (held at the first sample before the onset, at the last after the end)."""
    out = []
    for p in sc.peds:
        tau = ped_clock(sc, p, t, rob_xy)
        out.append(np.stack([np.interp(tau, p["t"], p["xy"][:, 0]), np.interp(tau, p["t"], p["xy"][:, 1])], -1))
    return np.array(out)


# ---- visibility (camera-limited oracle) ------------------------------------------------------------------------------------------------------------------------------
def disc_samples(r):
    a = np.linspace(0, 2 * np.pi, N_RING, endpoint=False)
    b = np.linspace(0, 2 * np.pi, N_HALF, endpoint=False) + np.pi / N_HALF
    return np.vstack([[0.0, 0.0], np.stack([0.5 * r * np.cos(b), 0.5 * r * np.sin(b)], 1), np.stack([r * np.cos(a), r * np.sin(a)], 1)])


def visible_mask(cam_xy, cam_yaw, ped_xy, r, others, los, half_fov, zmin, zmax):
    """bool (T,): some sample of the disc (centre ped_xy (T,2), radius r) is in the FOV wedge + depth range with a free line of sight.
    others = [(xy (T,2), r_j)] other pedestrians' discs that occlude; los = KnownStatic (lookup)."""
    T = len(cam_xy)
    S = disc_samples(r)                                                              # (n, 2)
    P = ped_xy[:, None, :] + S[None, :, :]                                           # (T, n, 2)
    rel = P - cam_xy[:, None, :]
    c, s_ = np.cos(cam_yaw)[:, None], np.sin(cam_yaw)[:, None]
    fwd = rel[..., 0] * c + rel[..., 1] * s_
    left = -rel[..., 0] * s_ + rel[..., 1] * c
    ok = (fwd >= zmin) & (fwd <= zmax) & (np.abs(np.arctan2(left, np.maximum(fwd, 1e-9))) <= half_fov + 1e-12)
    vis = np.zeros(T, bool)
    ti, si = np.nonzero(ok)
    if len(ti) == 0:
        return vis
    tgt = P[ti, si]                                                                  # (m, 2)
    org = cam_xy[ti]
    dist = np.linalg.norm(tgt - org, axis=1)
    free = np.ones(len(ti), bool)
    nstep = int(math.ceil(zmax / 0.05)) + 2
    for k in range(1, nstep):                                                        # march at 0.05 m, stop 0.05 m short of the target (the sample may sit in a wall-adjacent cell)
        d = k * 0.05
        act = free & (d < dist - 0.05)
        if not act.any():
            break
        f = d / np.maximum(dist[act], 1e-9)
        q = org[act] + (tgt[act] - org[act]) * f[:, None]
        hit = los.lookup(q[:, 0], q[:, 1])
        idx = np.nonzero(act)[0]
        free[idx[hit]] = False
    for oxy, orad in others:                                                         # other pedestrians: segment-disc intersection
        c_o = oxy[ti]
        dvec = tgt - org
        L2 = np.maximum((dvec ** 2).sum(1), 1e-12)
        u = np.clip(((c_o - org) * dvec).sum(1) / L2, 0.0, 1.0)
        near = np.linalg.norm(org + u[:, None] * dvec - c_o, axis=1)
        inside_cam = np.linalg.norm(org - c_o, axis=1) < orad
        free &= ~((near < orad) & ~inside_cam)
    vis[np.unique(ti[free])] = True
    return vis


def intervals(vis, t, gap):
    """continuous visibility intervals [start, end] (gaps < gap bridged, gap in seconds)."""
    idx = np.nonzero(vis)[0]
    out = []
    for i in idx:
        if out and t[i] - out[-1][1] <= gap + 1e-9:
            out[-1][1] = t[i]
        else:
            out.append([t[i], t[i]])
    return out


def entry_time(vis, t, t_dec, gap=GAP_S):
    """(t_entry, status, seen_at_decision) for the decision time t_dec = t_mind - t_min (t_mind for a plain entry time). t_entry = start of the last visibility interval (gaps < gap bridged) that
    starts at or before t_dec. Status 'ok' (such an interval exists), 'after' (first visible only after t_dec, e.g. an overtake from behind), 'never'. seen_at_decision: that interval still carries
    t_dec (t_dec <= end + gap), i.e. the pedestrian is not out of view / occluded when the yield has to start (stricter than the rule; reported, not part of `valid`)."""
    iv = intervals(vis, t, gap)
    if not iv:
        return None, "never", False
    cand = [i for i in iv if i[0] <= t_dec + 1e-9]
    if not cand:
        return None, "after", False
    a = cand[-1]
    return float(a[0]), "ok", bool(t_dec <= a[1] + gap + 1e-9)


# ---- reachable-set feasibility (port of gtcoll/scripts/feas.py) ------------------------------------------------------------------------------------------------------------
class Feas(object):
    def __init__(self, ks, ped_pos, t_grid0, r_rob):
        occ = ks.occ.copy()
        occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True                      # map border = obstacle (gtcoll)
        self.edt = distance_transform_edt(~occ) * ks.res
        self.ks, self.res = ks, ks.res
        self.P, self.t0 = ped_pos, t_grid0                                           # (n, K, 2) on the grid t0 + k*DT
        self.r_rob = r_rob

    def ok(self, x, y, t):
        ks = self.ks
        col = np.clip(np.floor((x - ks.origin[0]) / ks.res + 0.5).astype(int), 0, ks.w - 1)
        row = np.clip(np.floor(ks.h - 1 - (y - ks.origin[1]) / ks.res + 0.5).astype(int), 0, ks.h - 1)
        good = self.edt[row, col] >= self.r_rob
        k = int(round((t - self.t0) / DT))
        k = min(max(k, 0), self.P.shape[1] - 1)
        for i in range(self.P.shape[0]):
            good &= np.hypot(x - self.P[i, k, 0], y - self.P[i, k, 1]) >= C_PED
        return good

    def feasible(self, t_s, t_end, state0, delay=DELAY):
        S = np.array([state0], float)
        t = t_s
        n_steps = int(math.ceil((t_end - t_s) / STEP - 1e-9))
        ctrl = np.array([(a, w) for a in A_SET for w in W_SET])
        h = STEP / SUB
        for _ in range(n_steps):
            cs = np.array([(0.0, 0.0)]) if (t - t_s) < delay - 1e-9 else ctrl
            m = len(cs)
            X = np.repeat(S, m, axis=0)
            C = np.tile(cs, (len(S), 1))
            alive = np.ones(len(X), bool)
            for s in range(SUB):
                v0 = X[:, 3]
                v1 = np.clip(v0 + C[:, 0] * h, 0.0, V_MAX)
                vm = 0.5 * (v0 + v1)
                X[:, 0] += vm * np.cos(X[:, 2]) * h
                X[:, 1] += vm * np.sin(X[:, 2]) * h
                X[:, 2] += C[:, 1] * h
                X[:, 3] = v1
                alive &= self.ok(X[:, 0], X[:, 1], t + (s + 1) * h)
            X = X[alive]
            if len(X) == 0:
                return False
            kx = np.round(X[:, 0] / 0.12).astype(np.int64)
            ky = np.round(X[:, 1] / 0.12).astype(np.int64)
            kp = np.round(X[:, 2] / 0.2).astype(np.int64) + 100
            kv = np.round(X[:, 3] / 0.25).astype(np.int64)
            _, idx = np.unique(((kx * 4096 + ky) * 512 + kp) * 16 + kv, return_index=True)
            S = X[idx]
            if len(S) > MAX_STATES:
                S = S[np.random.default_rng(0).choice(len(S), MAX_STATES, replace=False)]
            t += STEP
        return True


def t_min_search(fe, state_at, t_mind, t_floor=0.0):
    """smallest lead L (s) with a feasible yield from the nominal state at t_mind - L; inf if none up to L_MAX; 0.0 if no yield is needed. state_at(t) -> [x, y, psi, v]."""
    t_end = t_mind + T_AFTER
    Ls = [x for x in np.arange(0.0, L_MAX + 1e-9, L_COARSE) if t_mind - x >= t_floor - 1e-9]
    prev = None
    for L in Ls:
        if fe.feasible(t_mind - L, t_end, state_at(t_mind - L)):
            if prev is None or L == 0.0:
                return float(L)
            for Lf in np.arange(prev + L_FINE, L - 1e-9, L_FINE):
                if fe.feasible(t_mind - Lf, t_end, state_at(t_mind - Lf)):
                    return float(round(Lf, 3))
            return float(L)
        prev = L
    return float("inf")


# ---- rule 2: post-encounter re-approach ---------------------------------------------------------------------------------------------------------------------------------
def coast(vis, n):
    """vis OR visible within the last n samples (the oracle coasts a lost track for GAP_S)."""
    c = np.concatenate([[0], np.cumsum(vis.astype(int))])
    k = np.arange(len(vis))
    return (c[k + 1] - c[np.maximum(k - n, 0)]) > 0


def post_encounter_check(sc, t, dmin, t_goal, los, ramp=False, allowance=ALLOWANCE_S, step=ALLOW_STEP_S):
    """Rule 2 (docstring). Returns a list of violations (dict: ped, kind 'reapproach', t, d, delay, t_left (end of the first encounter), reason), at most one per
    (ped, kind) (the smallest robot delay at which it occurs)."""
    out = {}
    n_coast = int(round(GAP_S / DT))
    for dl in np.arange(0.0, allowance + 1e-9, step):
        rob, yaw, _ = nominal_robot(sc, t, ramp, float(dl))
        PP = ped_positions(sc, t, rob)
        cam = rob + CAM_FWD * np.stack([np.cos(yaw), np.sin(yaw)], -1)
        for i, p in enumerate(sc.peds):
            if (p["id"], "reapproach") in out:
                continue
            d = np.linalg.norm(PP[i] - rob, axis=1)
            near = d < D_ENC
            if not near.any():
                continue
            i0 = int(np.argmax(near))
            left = np.nonzero(~near[i0:])[0]
            if len(left) == 0:
                continue
            i1 = i0 + int(left[0])
            if not near[i1:].any():
                continue
            others = [(PP[j], sc.peds[j]["r"]) for j in range(len(sc.peds)) if j != i]
            vis = coast(visible_mask(cam, yaw, PP[i], p["r"], others, los, sc.half_fov, sc.zmin, sc.zmax), n_coast)
            bad = near & ~vis
            bad[:i1] = False
            if bad.any():
                k = int(np.argmax(bad))
                out[(p["id"], "reapproach")] = {"ped": p["id"], "kind": "reapproach", "t": float(t[k]), "d": float(d[k]), "delay": float(dl), "t_left": float(t[i1]),
                                                "reason": "ped %d returns to %.2f m of the robot at t=%.2f s outside the FOV after its encounter ended at t=%.2f s (robot late by %.1f s)" % (
                                                    p["id"], d[k], t[k], t[i1], dl)}
    return sorted(out.values(), key=lambda v: (v["ped"], v["kind"]))


# ---- one scene ----------------------------------------------------------------------------------------------------------------------------------------------------------------
def check_scene(path, ramp=False, occluding_only=False, horizon="goal", delay=0.0, delays=(), allowance=ALLOWANCE_S, post=True):
    sc = Scene(path)
    t = np.arange(0.0, sc.duration + 1e-9, DT)
    rob_xy, rob_yaw, rob_v = nominal_robot(sc, t, ramp, delay)
    t_goal = sc.t_lag + delay + sc.ref_path()[1][-1] / sc.vref
    cam_xy = rob_xy + CAM_FWD * np.stack([np.cos(rob_yaw), np.sin(rob_yaw)], -1)
    PP = ped_positions(sc, t, rob_xy)
    ks, los = sc.static(occluding_only)
    # horizon 'goal': the nominal episode (t <= t_goal + GOAL_SETTLE_S); 'full': the whole scene duration with the nominal robot parked at the goal after its arrival (a real robot is delayed by earlier
    # encounters, so a pedestrian scripted to pass the goal region later still meets it; the progress-mode clock fixes the script after T_f)
    win = (t <= t_goal + GOAL_SETTLE_S + 1e-9) if horizon == "goal" else np.ones(len(t), bool)
    dmin = {}
    for i, p in enumerate(sc.peds):
        d = np.linalg.norm(PP[i] - rob_xy, axis=1)
        d_w = np.where(win, d, np.inf)
        k = int(np.argmin(d_w))
        dmin[p["id"]] = (float(d_w[k]), float(t[k]))
    inter = sorted(set(sc.interaction_ids) | {i for i, (d, _) in dmin.items() if d < D_ENC})
    fe = Feas(ks, PP, 0.0, sc.r_rob)

    def state_at(tq):
        xy, yaw, v = nominal_robot(sc, np.array([tq]), ramp, delay)
        return [float(xy[0, 0]), float(xy[0, 1]), float(yaw[0]), float(v[0])]
    rows = []
    for i, p in enumerate(sc.peds):
        if p["id"] not in inter:
            continue
        others = [(PP[j], sc.peds[j]["r"]) for j in range(len(sc.peds)) if j != i]
        vis = visible_mask(cam_xy, rob_yaw, PP[i], p["r"], others, los, sc.half_fov, sc.zmin, sc.zmax)
        d_m, t_m = dmin[p["id"]]
        first_vis = float(t[np.argmax(vis)]) if vis.any() else None
        tmin = t_min_search(fe, state_at, t_m)
        t_dec = t_m - (tmin if math.isfinite(tmin) else 0.0)                          # the latest yield start
        t_en, status, seen = entry_time(vis, t, t_dec)
        row = {"scenario_id": sc.id, "ped": p["id"], "in_interactions_block": p["id"] in sc.interaction_ids, "d_min_m": d_m, "t_mind_s": t_m,
               "T_f_s": p.get("T_f"), "first_visible_s": first_vis, "fov_entry_s": t_en, "vis_status": status, "lead_s": (t_m - t_en) if t_en is not None else None, "t_min_s": tmin, "t_decision_s": t_dec, "seen_at_decision": seen}
        if t_en is not None:
            k = int(round(t_en / DT))
            rel = PP[i][k] - cam_xy[k]
            row["range_at_entry_m"] = float(np.hypot(*rel))
            row["bearing_at_entry_deg"] = float(np.degrees(np.arctan2(-(-rel[0] * math.sin(rob_yaw[k]) + rel[1] * math.cos(rob_yaw[k])), rel[0] * math.cos(rob_yaw[k]) + rel[1] * math.sin(rob_yaw[k]))))
            row["margin_s"] = row["lead_s"] - tmin
        reason = ""
        if t_en is None:
            reason = "never visible" if status == "never" else "first visible %.2f s after the latest yield start t_mind - t_min = %.2f s" % (first_vis - t_dec, t_dec)
        elif not math.isfinite(tmin):
            reason = "no collision-free trajectory from any start within %.0f s before the min-distance time (unavoidable)" % L_MAX
        elif row["lead_s"] < tmin - 1e-9:
            reason = "lead %.2f s < t_min %.2f s" % (row["lead_s"], tmin)         # cannot happen when t_en <= t_dec, kept as a guard
        row["valid"] = reason == ""
        row["strict"] = row["valid"] and seen
        row["reason"] = reason
        rows.append(row)
    fov_valid = all(r["valid"] for r in rows) and bool(rows)
    post_v = post_encounter_check(sc, t, dmin, t_goal, los, ramp, allowance) if (post and delay == 0.0) else []
    out = {"scenario_id": sc.id, "rows": rows, "valid": fov_valid and not post_v, "valid_fov": fov_valid, "post_violations": post_v, "strict_valid": all(r["strict"] for r in rows) and bool(rows),
           "n_interacting": len(rows), "start_mode": sc.mode, "nominal_t_goal_s": float(t_goal), "path_len_m": float(sc.ref_path()[1][-1])}
    if delays:                                                                      # diagnostic: the same check with the robot delayed (stopped) before the encounters
        out["delay_valid"] = {}
        for dl in delays:
            r2 = check_scene(path, ramp, occluding_only, horizon, delay=float(dl), post=False)
            out["delay_valid"][float(dl)] = {"valid": r2["strict_valid"], "bad": ["ped %d: %s" % (x["ped"], x["reason"] or "not in view at the latest yield start") for x in r2["rows"] if not x["strict"]]}
    return out
