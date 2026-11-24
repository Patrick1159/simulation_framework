"""Pure (ROS-free) functions of the SCOT v2 -> T-MPC adapter.

Only numpy and math are imported, so this module is unit-tested on machines
without ROS (see test/test_scot_bridge.py).  The ROS wiring lives in
scot_to_tmpc.py and safety_gate.py.

Conventions (spec_d1.md section 0):
  * state x = [px, py, vx, vy] (m, m/s) in odom, covariance P 4x4,
  * every state refers to a sensor stamp t_state; the adapter moves it to
    "now" with the exact constant-velocity (CV) propagation used by the
    tracker (white-noise acceleration, spectral density sigma_a^2),
  * the planner receives N poses k = 0..N-1 at now + (k+1)*dt (the ellipsoid
    module reads mode[k-1] at solver stage k, i.e. at time k*dt), each with the
    1-sigma semi-axes of the 2x2 position covariance (absolute, no further
    accumulation in the planner: settings.yaml propagate_uncertainty=false).

The risk allocation (allocate_risk) is the Python reference of the rule
implemented in mpc_planner_jackalsimulator/src/ros1_jackalsimulator.cpp.
"""

import math
from dataclasses import dataclass

import numpy as np

EXPORT_LEVELS = ("0a", "1a", "1b", "2a", "2b", "2c", "det")

# Which tracks reach the planner, and with which existence probability (existence-export evaluation, 2026-11-08).
#   existence  every track that arrives on /scot/tracks (the tracker already applies its mover gate), TENTATIVE
#              included, with p = w_h * r.
#   confirmed  classic interface: only CONFIRMED / COASTING tracks (the tracker's own confirmation rule), r treated as 1.
EXPORT_VARIANTS = ("existence", "confirmed")
STATUS_TENTATIVE = 0  # umap/ScotTrack.msg


def export_existence(variant, status, existence):
    """Existence probability the adapter passes on for one track, or None if the variant does not export the track.
    NaN / non-positive existence never carries probability mass (the planner would skip every mode)."""
    if variant == "confirmed":
        return None if int(status) == STATUS_TENTATIVE else 1.0
    if variant != "existence":
        raise ValueError("export_variant must be one of %s" % (EXPORT_VARIANTS,))
    return float(existence) if float(existence) > 0.0 else None


# --------------------------------------------------------------------------
# CV propagation
# --------------------------------------------------------------------------

def cv_transition(dt):
    F = np.eye(4)
    F[0, 2] = dt
    F[1, 3] = dt
    return F


def process_noise(dt, sigma_a):
    """Discrete white-noise-acceleration Q(dt); same as scot::processNoise."""
    q = sigma_a * sigma_a
    q11 = q * dt ** 3 / 3.0
    q12 = q * dt ** 2 / 2.0
    q22 = q * dt
    Q = np.zeros((4, 4))
    Q[0, 0] = Q[1, 1] = q11
    Q[0, 2] = Q[2, 0] = Q[1, 3] = Q[3, 1] = q12
    Q[2, 2] = Q[3, 3] = q22
    return Q


def propagate(x, P, dt, sigma_a):
    """Exact CV propagation of mean and covariance over dt >= 0 seconds.
    dt <= 0 (or NaN) returns copies: the state never moves backwards."""
    x = np.asarray(x, dtype=float)
    P = np.asarray(P, dtype=float)
    if not dt > 0.0:
        return x.copy(), P.copy()
    F = cv_transition(dt)
    Pn = F @ P @ F.T + process_noise(dt, sigma_a)
    return F @ x, 0.5 * (Pn + Pn.T)


def horizon_times(t_state, now, n_steps, dt):
    """Propagation intervals tau_k = max(0, now + (k+1)*dt - t_state), k = 0..N-1.

    Pose k is consumed at solver stage k+1 (ellipsoid module: mode[k-1] at
    stage k), so it must be the prediction at now + (k+1)*dt."""
    return [max(0.0, now + (k + 1) * dt - t_state) for k in range(n_steps)]


# --------------------------------------------------------------------------
# Ellipse of a 2x2 position covariance
# --------------------------------------------------------------------------

def position_ellipse(P, min_axis=0.0):
    """(major, minor, yaw) of the 1-sigma ellipse of the position block of P.

    major/minor are standard deviations along the principal axes (sqrt of the
    eigenvalues, floored at min_axis); yaw in (-pi/2, pi/2] is the direction
    of the major axis."""
    a, b, c = float(P[0, 0]), float(P[0, 1]), float(P[1, 1])
    mean = 0.5 * (a + c)
    rad = math.hypot(0.5 * (a - c), b)
    lam_max = max(mean + rad, 0.0)
    lam_min = max(mean - rad, 0.0)
    yaw = 0.5 * math.atan2(2.0 * b, a - c)
    if yaw <= -math.pi / 2.0 + 1e-12:
        yaw += math.pi
    return (max(math.sqrt(lam_max), min_axis),
            max(math.sqrt(lam_min), min_axis),
            yaw)


# --------------------------------------------------------------------------
# Modes: moment matching, decision-relevant merge, export levels
# --------------------------------------------------------------------------

@dataclass
class Mode:
    w: float
    x: np.ndarray  # [px, py, vx, vy]
    P: np.ndarray  # 4x4


def mode_is_finite(m):
    return (math.isfinite(m.w) and np.all(np.isfinite(m.x))
            and np.all(np.isfinite(m.P)))


def normalise_weights(modes):
    """Weights summing to 1; falls back to equal weights if all are <= 0."""
    w = np.array([max(m.w, 0.0) for m in modes], dtype=float)
    s = w.sum()
    if not s > 0.0:
        w = np.ones(len(modes))
        s = w.sum()
    return [Mode(float(wi / s), m.x, m.P) for wi, m in zip(w, modes)]


def moment_match(modes):
    """Single Gaussian with the mean and total covariance of the mixture:
    mu = sum w mu_h,  P = sum w (P_h + (mu_h - mu)(mu_h - mu)^T), w = sum w_h.
    The weights are normalised inside, the returned weight is the plain sum."""
    w_tot = float(sum(m.w for m in modes))
    n = normalise_weights(modes)
    mu = sum(m.w * m.x for m in n)
    P = np.zeros((4, 4))
    for m in n:
        d = (m.x - mu).reshape(4, 1)
        P += m.w * (m.P + d @ d.T)
    return Mode(w_tot, mu, 0.5 * (P + P.T))


def max_center_distance(a, b, taus):
    """max over the horizon of |centre_a(t) - centre_b(t)| for two modes that
    share the same state time (CV means; taus = intervals from the state time)."""
    d0 = a.x[:2] - b.x[:2]
    dv = a.x[2:] - b.x[2:]
    return max(float(np.linalg.norm(d0 + dv * t)) for t in taus)


def merge_decision_relevant(modes, taus, threshold):
    """Repeatedly moment-match the pair of modes with the smallest max centre
    distance over the horizon while that distance is below `threshold`
    (= 2 (r_obs + r_robot): the robot cannot pass between them).  Weights add."""
    modes = list(modes)
    while len(modes) > 1:
        best = None
        for i in range(len(modes)):
            for j in range(i + 1, len(modes)):
                d = max_center_distance(modes[i], modes[j], taus)
                if d < threshold and (best is None or d < best[0]):
                    best = (d, i, j)
        if best is None:
            break
        _, i, j = best
        merged = moment_match([modes[i], modes[j]])
        modes = [m for k, m in enumerate(modes) if k not in (i, j)] + [merged]
    return modes


def export_modes(modes, level, existence, taus, threshold, kappa=1.0):
    """Modes sent to the planner for one track, as Mode objects whose `w` is
    the probability sent = w_h * existence (weights normalised per track
    first, existence multiplies afterwards).

      0a  best mode, weight 1
      1a  moment-matched single Gaussian of all modes, weight 1
      1b  best mode with P scaled by kappa, weight 1
      2a  decision-relevant merge, weights kept
      2b  all modes, weights kept
      2c  as 2a with equal weights
      det deterministic: best mode, probability exactly 1 (existence is not applied), covariance dropped
          downstream (see mode_steps / track_to_spec: constant-velocity mean path, semi-axes exactly 0).
          For front ends whose output has no uncertainty (GT, DODT, FAPP via /frontend/tracks).
    """
    if level not in EXPORT_LEVELS:
        raise ValueError("unknown export_level %r (expected one of %s)"
                         % (level, ", ".join(EXPORT_LEVELS)))
    modes = [m for m in modes if mode_is_finite(m)]
    if not modes:
        return []
    r = float(existence)
    n = normalise_weights(modes)
    best = max(n, key=lambda m: m.w)

    if level == "det":
        return [Mode(1.0, best.x, np.zeros((4, 4)))]
    if level == "0a":
        out = [Mode(1.0, best.x, best.P)]
    elif level == "1a":
        mm = moment_match(n)
        out = [Mode(1.0, mm.x, mm.P)]
    elif level == "1b":
        out = [Mode(1.0, best.x, kappa * best.P)]
    elif level == "2b":
        out = n
    else:  # 2a, 2c
        out = merge_decision_relevant(n, taus, threshold)
        if level == "2c":
            out = [Mode(1.0 / len(out), m.x, m.P) for m in out]
    return [Mode(m.w * r, m.x, m.P) for m in out]


# --------------------------------------------------------------------------
# Risk allocation (reference for the C++ rule in obstacleCallback)
# --------------------------------------------------------------------------

def allocate_risk(probs, eps):
    """Per-mode conditional risk eps_h = eps / (M_kept * p_h).

    M_kept = number of modes with eps / (M * p_h) < 1 (computed once, with M
    the number of modes received).  Modes with p_h <= 0 get inf.  Callers
    skip every mode with eps_h >= 1 (negligible: it is not avoided at all).
    M = 1, p = 1 gives eps_h = eps, i.e. today's single-mode behaviour."""
    m = len(probs)
    inf = float("inf")
    kept = sum(1 for p in probs if p > 0.0 and eps / (m * p) < 1.0)
    if kept == 0:
        return [inf] * m
    return [eps / (kept * p) if p > 0.0 else inf for p in probs]


def kept_modes(probs, eps):
    """[(index, eps_h)] of the modes that become pseudo-obstacles (eps_h < 1)."""
    return [(h, e) for h, e in enumerate(allocate_risk(probs, eps)) if e < 1.0]


def chi_from_risk(risk):
    """chi = ExponentialQuantile(0.5, 1 - risk) = -2 ln(risk) (ros_tools)."""
    return -math.log(risk) / 0.5


def chord_margin(R, v_c, dt):
    """Stage-discretisation margin delta [m] of a disc constraint of distance R between a robot and an obstacle.

    The MPC enforces |robot_k - obstacle_k| >= R only at the stage nodes t_k = k * dt.  Between two nodes that both satisfy it, the relative position
    moves along a straight chord of length at most L = v_c * dt, v_c = (largest robot speed) + (largest obstacle speed) (opposing velocities).
    The chord of a circle of radius R with half-length L / 2 dips to sqrt(R^2 - (L / 2)^2) at its middle, so the continuous-time distance can
    fall below R by at most  delta = R - sqrt(R^2 - (L / 2)^2).  Inflating the planner's obstacle radius by delta makes the constraint hold between
    the nodes for a criterion R (the collision criterion, robot radius + pedestrian radius).  If L / 2 >= R the chord can pass through the
    centre and no finite inflation is enough: ValueError."""
    half = 0.5 * v_c * dt
    if not (R > 0.0 and v_c >= 0.0 and dt > 0.0):
        raise ValueError("chord_margin needs R > 0, v_c >= 0, dt > 0")
    if half >= R:
        raise ValueError("chord_margin: v_c * dt / 2 = %.3f m >= R = %.3f m" % (half, R))
    return R - math.sqrt(R * R - half * half)


# --------------------------------------------------------------------------
# One track -> planner steps
# --------------------------------------------------------------------------

@dataclass
class TrackIn:
    id: int
    existence: float
    radius: float
    z: float
    t_state: float           # sensor stamp the mode states refer to [s]
    modes: list              # list[Mode]


def mode_steps(mode, t_state, now, n_steps, dt, sigma_a, min_axis=0.01, deterministic=False):
    """N = n_steps steps k = 0..N-1 at now + (k+1)*dt.  Each step is
    (px, py, yaw_major, major_std, minor_std); exact CV propagation of the
    mean and covariance from t_state (latency-compensated: the age of the
    state is included in every step).
    deterministic=True (export level det): constant-velocity mean only, semi-axes exactly 0.0 at every
    step (no min_axis floor, no process noise); the planner treats an obstacle whose last major
    semi-axis is exactly 0 as DETERMINISTIC. yaw = direction of the velocity (0 if standing)."""
    steps = []
    if deterministic:
        vx, vy = float(mode.x[2]), float(mode.x[3])
        yaw = math.atan2(vy, vx) if math.hypot(vx, vy) > 1e-3 else 0.0
        for tau in horizon_times(t_state, now, n_steps, dt):
            steps.append((float(mode.x[0] + vx * tau), float(mode.x[1] + vy * tau), yaw, 0.0, 0.0))
        return steps
    for tau in horizon_times(t_state, now, n_steps, dt):
        x, P = propagate(mode.x, mode.P, tau, sigma_a)
        major, minor, yaw = position_ellipse(P[:2, :2], min_axis)
        steps.append((float(x[0]), float(x[1]), yaw, major, minor))
    return steps


def track_to_spec(track, now, cfg):
    """Pure core of the adapter for one track.

    cfg keys: export_level, N, dt, sigma_a, kappa, r_robot, min_axis.
    Returns None if the track has no usable mode, else
      {'id', 'z', 'pos': (x, y), 'heading', 'radius', 'modes': [{'prob', 'steps'}]}
    where pos/heading are those of the first exported mode at 'now'; radius is the track's own disc radius [m]
    (0.0 = unknown / not positive: the planner then uses its config obstacle_radius)."""
    n, dt = cfg["N"], cfg["dt"]
    taus = horizon_times(track.t_state, now, n, dt)
    threshold = 2.0 * (track.radius + cfg["r_robot"])
    exported = export_modes(track.modes, cfg["export_level"], track.existence,
                            taus, threshold, cfg.get("kappa", 1.0))
    if not exported:
        return None
    det = cfg["export_level"] == "det"
    out = []
    for m in exported:
        out.append({"prob": float(m.w),
                    "steps": mode_steps(m, track.t_state, now, n, dt,
                                        cfg["sigma_a"], cfg.get("min_axis", 0.01), deterministic=det)})
    xe, _ = propagate(exported[0].x, exported[0].P,
                      max(0.0, now - track.t_state), cfg["sigma_a"])
    speed = math.hypot(xe[2], xe[3])
    heading = math.atan2(xe[3], xe[2]) if speed > 1e-3 else 0.0
    radius = float(track.radius)
    if not (math.isfinite(radius) and radius > 0.0):
        radius = 0.0
    return {"id": track.id, "z": track.z, "pos": (float(xe[0]), float(xe[1])),
            "heading": heading, "radius": radius, "modes": out}


# --------------------------------------------------------------------------
# Slot budget: which tracks the planner can take (T-MPC max_obstacles)
# --------------------------------------------------------------------------
#
# The planner turns every mode with eps_h < 1 into one pseudo-obstacle, and the solver has a fixed
# number of slots (settings.yaml max_obstacles).  If the tracks need more, the adapter chooses before
# it publishes (the planner's own truncation never fires).  Two rules, param ~selection (A/B comparison):
#
#   topk_nearest  (baseline) keep the tracks whose nearest kept mode is nearest to the robot NOW
#                 (distance of the mode's first pose, i.e. now + dt, to the robot); the same idea as
#                 T-MPC's own truncation, but whole tracks are kept together.  Ignores existence and
#                 the time of approach.
#   risk          rank by collision risk = p_h * P(reach)  (below).
#
# Both: tracks are taken greedily in rank order while their pseudo-obstacle count fits into the
# remaining slots (a track is never split); ties by track id.
#
# Risk of one pseudo-obstacle (mode h, probability p_h = w_h * existence), per step k at time
# t_k = (k + 1) * dt:
#   R_k   = v_max * t_k                     reach of the robot: where it can be at t_k (disc around its position now)
#   P_k   = area(disc(robot, R_k) ∩ disc(mode centre_k, r_sum)) / (pi R_k^2)
#           "uninformative prior": the robot is anywhere in its reach disc with equal density; the
#           mode collides if the robot centre lies within r_sum = obstacle + robot radius of it.
#           P_k = 0 if d_k >= R_k + r_sum (collision kinematically impossible: the hard q <= 1 test of
#           Part B, here smooth at its boundary), ~ (r_sum / R_k)^2 when well inside, 1 if already overlapping.
#   risk_h = p_h * max_k P_k ;  a track's risk = max over its kept modes.
# Unlike the Part B key (distance/p inside the reachable class), a near low-existence mode can outrank a
# far certain pedestrian, because the far one is only reachable late and with a small share of the disc;
# and a track that cannot be reached at all gets risk 0 and comes last (ordered by distance).

SELECTIONS = ("topk_nearest", "risk")


def n_pseudo_obstacles(spec, eps):
    """Number of pseudo-obstacles the planner builds from one track spec (modes with eps_h < 1)."""
    return len(kept_modes([m["prob"] for m in spec["modes"]], eps))


def sum_pseudo_obstacles(specs, eps):
    """Total number of planner slots the given track specs need."""
    return sum(n_pseudo_obstacles(s, eps) for s in specs)


def disc_overlap_fraction(R, r, d):
    """area(disc(0, R) ∩ disc(d, r)) / (pi R^2); R > 0."""
    if d >= R + r:
        return 0.0
    if d <= abs(R - r):
        return min(R, r) ** 2 / (R * R)
    a = (d * d + R * R - r * r) / (2.0 * d * R)
    b = (d * d + r * r - R * R) / (2.0 * d * r)
    area = (R * R * math.acos(max(-1.0, min(1.0, a))) + r * r * math.acos(max(-1.0, min(1.0, b)))
            - 0.5 * math.sqrt(max(0.0, (-d + R + r) * (d + R - r) * (d - R + r) * (d + R + r))))
    return max(0.0, area) / (math.pi * R * R)


def mode_collision_risk(spec, h, robot_xy, v_max, dt, r_sum):
    """p_h * max_k P_k of mode h of a track spec (see the block comment)."""
    best = 0.0
    for k, (px, py, _yaw, _major, _minor) in enumerate(spec["modes"][h]["steps"]):
        R = v_max * (k + 1) * dt
        best = max(best, disc_overlap_fraction(R, r_sum, math.hypot(px - robot_xy[0], py - robot_xy[1])))
    return spec["modes"][h]["prob"] * best


def track_distance_now(spec, eps, robot_xy):
    """Distance [m] from the robot to the nearest kept mode (first pose); inf if no mode is kept."""
    kept = kept_modes([m["prob"] for m in spec["modes"]], eps)
    return min((math.hypot(spec["modes"][h]["steps"][0][0] - robot_xy[0],
                           spec["modes"][h]["steps"][0][1] - robot_xy[1]) for h, _ in kept),
               default=float("inf"))


def track_risk(spec, eps, robot_xy, v_max, dt, r_sum):
    """Collision risk of a track = max over its kept modes (0 if it has none)."""
    return max((mode_collision_risk(spec, h, robot_xy, v_max, dt, r_sum)
                for h, _ in kept_modes([m["prob"] for m in spec["modes"]], eps)), default=0.0)


def select_tracks(specs, eps, max_obstacles, robot_xy, v_max, dt, r_sum, selection="risk"):
    """Choose the tracks that fit into max_obstacles planner slots.

    specs: list of track specs (track_to_spec); r_sum = obstacle radius + robot radius [m];
    selection: 'topk_nearest' | 'risk'.
    Returns (kept_specs, n_dropped_tracks, n_pseudo_total).  If everything fits, all specs are kept
    unchanged (robot_xy is not needed then and may be None)."""
    if selection not in SELECTIONS:
        raise ValueError("selection must be one of %s, got %r" % (SELECTIONS, selection))
    counts = [n_pseudo_obstacles(s, eps) for s in specs]
    total = sum(counts)
    if total <= max_obstacles:
        return list(specs), 0, total
    if selection == "topk_nearest":
        def key(i):
            return (track_distance_now(specs[i], eps, robot_xy), specs[i]["id"])
    else:
        def key(i):
            return (-track_risk(specs[i], eps, robot_xy, v_max, dt, r_sum),
                    track_distance_now(specs[i], eps, robot_xy), specs[i]["id"])
    order = sorted(range(len(specs)), key=key)
    kept, used = set(), 0
    for i in order:
        if counts[i] == 0:
            continue
        if used + counts[i] <= max_obstacles:
            kept.add(i)
            used += counts[i]
    out = [s for i, s in enumerate(specs) if i in kept]
    return out, len(specs) - len(out), total


def select_by_risk(specs, eps, max_obstacles, robot_xy, v_max, dt, r_sum):
    return select_tracks(specs, eps, max_obstacles, robot_xy, v_max, dt, r_sum, "risk")


def select_topk_nearest(specs, eps, max_obstacles, robot_xy):
    return select_tracks(specs, eps, max_obstacles, robot_xy, 1.0, 0.2, 0.5, "topk_nearest")


# --------------------------------------------------------------------------
# diag_gtfilter: DIAGNOSTIC ground-truth slot filter (never a method arm)
# --------------------------------------------------------------------------
#
# Question it answers: how much of the planner's failure in a run is caused by exported slots that are not pedestrians (ghost slots,
# static structure flagged dynamic) rather than by the pedestrian estimates themselves.  Switched on by `--diag-gtfilter` of
# arena_scot_run.sh (scot_to_tmpc ~diag_gtfilter, default off).  It sits on the EXPORT path only: after the front end and the slot
# construction (track_to_spec), before the slot budget (select_tracks) and the publication.  Every spec (one exported planner slot) whose
# position at the output stamp is not within `radius` (1.0 m) of a ground-truth agent (pedsim `ped<N>`, the same set the oracle front end
# exports) at that stamp is removed.  With no usable ground truth (no sample yet, or newer than 0.25 s stale) the set is empty and every slot
# is removed (counted by the caller).  The static channel and the front end are not touched.  Results of runs with this filter carry the
# label `diag_gtfilter` (frontend.txt, frontend_variant.txt, planning_metrics.json) and must never be reported as a SCOT result.

GTFILTER_RADIUS = 1.0


def gt_filter_specs(specs, gt_xy, radius=GTFILTER_RADIUS):
    """Keep the specs whose position (spec['pos'], at the output stamp) is within `radius` [m] of some ground-truth point.

    specs: list of track specs (track_to_spec); gt_xy: iterable of (x, y) of the GT agents at the same stamp (may be empty).
    Returns (kept_specs, n_removed); the kept specs are the same objects, order unchanged."""
    pts = [(float(x), float(y)) for x, y in gt_xy]
    kept = [s for s in specs
            if any(math.hypot(s["pos"][0] - gx, s["pos"][1] - gy) <= radius for gx, gy in pts)]
    return kept, len(specs) - len(kept)


class GtBuffer:
    """Time-ordered buffer of ground-truth agent states (pedsim AgentStates), ROS-free.

    push(t, {id: (x, y, vx, vy)}): a message without any scripted pedestrian, and an out-of-order or duplicate stamp, are ignored (as in the
    oracle front end, gt_frontend.run).  positions_at(t): [(x, y)] of all agents at time t (linear interpolation between the bracketing samples,
    constant-velocity extrapolation from the newest one for at most 0.25 s, gt_frontend.state_at) or None if there is no usable state."""

    def __init__(self, buf_s=1.0):
        self.buf_s = float(buf_s)
        self.samples = []

    def push(self, t, d):
        if not d:
            return False
        if self.samples and t <= self.samples[-1][0]:
            return False
        self.samples.append((t, dict(d)))
        while len(self.samples) > 2 and t - self.samples[0][0] > self.buf_s:
            self.samples.pop(0)
        return True

    def positions_at(self, t, max_extrapolation=0.25):
        from gt_frontend import state_at   # lazy: the default adapter path never imports it
        st = state_at(self.samples, t, max_extrapolation)
        if st is None:
            return None
        return [(v[0], v[1]) for v in st.values()]


# --------------------------------------------------------------------------
# Heartbeat / staleness
# --------------------------------------------------------------------------

def perception_age(now, stamp):
    """Age [s] of the newest /scot/tracks message; inf if none received."""
    if stamp is None:
        return float("inf")
    return now - stamp


def perception_ok(now, stamp, t_dead):
    return perception_age(now, stamp) <= t_dead


def gate_open(now, ok_value, ok_rx_time, t_dead):
    """safety_gate rule: forward cmd_vel only if /scot/perception_ok was
    received within t_dead (receive time on the gate's clock) and is True."""
    if ok_rx_time is None or ok_value is not True:
        return False
    return (now - ok_rx_time) <= t_dead
