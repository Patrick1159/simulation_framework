"""Pure (ROS-free) functions of the SCOT -> T-MPC adapter.

Only numpy and math are imported, so this module is unit-tested on machines
without ROS (see test/test_scot_bridge.py).  The ROS wiring lives in
scot_to_tmpc.py and safety_gate.py.

Every front end publishes one state per track on /frontend/tracks (no uncertainty); the adapter exports it
DETERMINISTICALLY (the only export the harness uses, launch value export_level det):
  * a track's state x = [px, py, vx, vy] (m, m/s) in odom refers to the sensor stamp t_state; the adapter moves it
    to "now" with constant velocity (latency compensation),
  * the planner receives N poses k = 0..N-1 at now + (k+1)*dt (the planner reads mode[k-1] at solver stage k, i.e.
    at time k*dt), probability exactly 1, both semi-axes exactly 0 (the planner treats an obstacle whose last major
    semi-axis is 0 as DETERMINISTIC).

The risk allocation (allocate_risk) is the Python reference of the rule
implemented in mpc_planner_jackalsimulator/src/ros1_jackalsimulator.cpp.
"""

import math
from dataclasses import dataclass

import numpy as np

# --------------------------------------------------------------------------
# CV propagation
# --------------------------------------------------------------------------

def horizon_times(t_state, now, n_steps, dt):
    """Propagation intervals tau_k = max(0, now + (k+1)*dt - t_state), k = 0..N-1.

    Pose k is consumed at solver stage k+1 (ellipsoid module: mode[k-1] at
    stage k), so it must be the prediction at now + (k+1)*dt."""
    return [max(0.0, now + (k + 1) * dt - t_state) for k in range(n_steps)]


# --------------------------------------------------------------------------
# Modes: a track may carry several; the deterministic export uses the best one
# --------------------------------------------------------------------------

@dataclass
class Mode:
    w: float
    x: np.ndarray  # [px, py, vx, vy]
    P: np.ndarray  # 4x4 (not used by the export; a non-finite P still drops the mode)


def mode_is_finite(m):
    return (math.isfinite(m.w) and np.all(np.isfinite(m.x))
            and np.all(np.isfinite(m.P)))


def best_mode(modes):
    """The finite mode with the largest weight (negative weights count as 0; ties and all-zero weights: the first), or None."""
    modes = [m for m in modes if mode_is_finite(m)]
    if not modes:
        return None
    return max(modes, key=lambda m: max(m.w, 0.0))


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
    radius: float
    z: float
    t_state: float           # sensor stamp the mode states refer to [s]
    modes: list              # list[Mode]


def mode_steps(mode, t_state, now, n_steps, dt):
    """N = n_steps deterministic steps k = 0..N-1 at now + (k+1)*dt: constant-velocity mean from t_state (latency-compensated: the age of
    the state is included in every step), each (px, py, yaw, 0.0, 0.0), semi-axes exactly 0.  yaw = direction of the velocity (0 if standing)."""
    vx, vy = float(mode.x[2]), float(mode.x[3])
    yaw = math.atan2(vy, vx) if math.hypot(vx, vy) > 1e-3 else 0.0
    return [(float(mode.x[0] + vx * tau), float(mode.x[1] + vy * tau), yaw, 0.0, 0.0)
            for tau in horizon_times(t_state, now, n_steps, dt)]


def track_to_spec(track, now, cfg):
    """Pure core of the adapter for one track.

    cfg keys: N, dt.  Returns None if the track has no usable mode, else
      {'id', 'z', 'pos': (x, y), 'heading', 'radius', 'modes': [{'prob': 1.0, 'steps'}]}
    where pos/heading are the state at 'now'; radius is the track's own disc radius [m]
    (0.0 = unknown / not positive: the planner then uses its config obstacle_radius)."""
    best = best_mode(track.modes)
    if best is None:
        return None
    n, dt = cfg["N"], cfg["dt"]
    steps = mode_steps(best, track.t_state, now, n, dt)
    tau = max(0.0, now - track.t_state)
    px, py, vx, vy = (float(best.x[0] + best.x[2] * tau), float(best.x[1] + best.x[3] * tau),
                      float(best.x[2]), float(best.x[3]))
    heading = math.atan2(vy, vx) if math.hypot(vx, vy) > 1e-3 else 0.0
    radius = float(track.radius)
    if not (math.isfinite(radius) and radius > 0.0):
        radius = 0.0
    return {"id": track.id, "z": track.z, "pos": (px, py),
            "heading": heading, "radius": radius, "modes": [{"prob": 1.0, "steps": steps}]}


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
