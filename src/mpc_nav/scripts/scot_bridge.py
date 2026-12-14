"""Pure (ROS-free) functions of the SCOT -> T-MPC adapter.

Only numpy and math are imported, so this module is unit-tested on machines
without ROS (see test/test_scot_bridge.py).  The ROS wiring lives in
scot_to_tmpc.py and safety_gate.py.

Every front end publishes one state per track on /frontend/tracks (no uncertainty); the adapter exports it
DETERMINISTICALLY (the only export there is):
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
    M = 1, p = 1 gives eps_h = eps, i.e. the single-mode behaviour."""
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
# it publishes (the planner's own truncation never fires): it keeps the tracks whose nearest kept mode
# is nearest to the robot now (distance of the mode's first pose, i.e. now + dt, to the robot); the same
# idea as T-MPC's own truncation, but whole tracks are kept together.  Tracks are taken greedily in that
# order while their pseudo-obstacle count fits into the remaining slots (a track is never split); ties
# by track id.


def n_pseudo_obstacles(spec, eps):
    """Number of pseudo-obstacles the planner builds from one track spec (modes with eps_h < 1)."""
    return len(kept_modes([m["prob"] for m in spec["modes"]], eps))


def sum_pseudo_obstacles(specs, eps):
    """Total number of planner slots the given track specs need."""
    return sum(n_pseudo_obstacles(s, eps) for s in specs)


def track_distance_now(spec, eps, robot_xy):
    """Distance [m] from the robot to the nearest kept mode (first pose); inf if no mode is kept."""
    kept = kept_modes([m["prob"] for m in spec["modes"]], eps)
    return min((math.hypot(spec["modes"][h]["steps"][0][0] - robot_xy[0],
                           spec["modes"][h]["steps"][0][1] - robot_xy[1]) for h, _ in kept),
               default=float("inf"))


def select_tracks(specs, eps, max_obstacles, robot_xy):
    """Choose the tracks that fit into max_obstacles planner slots, nearest to the robot first.

    specs: list of track specs (track_to_spec).
    Returns (kept_specs, n_dropped_tracks, n_pseudo_total).  If everything fits, all specs are kept
    unchanged (robot_xy is not needed then and may be None)."""
    counts = [n_pseudo_obstacles(s, eps) for s in specs]
    total = sum(counts)
    if total <= max_obstacles:
        return list(specs), 0, total
    order = sorted(range(len(specs)), key=lambda i: (track_distance_now(specs[i], eps, robot_xy), specs[i]["id"]))
    kept, used = set(), 0
    for i in order:
        if counts[i] == 0:
            continue
        if used + counts[i] <= max_obstacles:
            kept.add(i)
            used += counts[i]
    out = [s for i, s in enumerate(specs) if i in kept]
    return out, len(specs) - len(out), total


# --------------------------------------------------------------------------
# Heartbeat / staleness
# --------------------------------------------------------------------------

def perception_age(now, stamp):
    """Age [s] of the newest tracks message; inf if none received."""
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
