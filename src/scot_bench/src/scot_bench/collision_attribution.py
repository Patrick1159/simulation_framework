"""Collision attribution: pedestrian-induced vs robot-moving (spec_motion_library.md task 6).

Scripted pedestrians are non-reactive, so a contact can be caused by the robot driving into a pedestrian or by a pedestrian walking into a robot that is
standing. Both are always reported, with the total, minimum distance and TTC (the metrics already there). A collision EVENT is a contiguous run of samples
in which the robot disc overlaps a pedestrian disc (centre distance < r_robot + r_ped, the criterion of ``arena_metrics``); events of different
pedestrians are counted separately (same count as ``collision_events_ped``).

Class of an event, decided at its first sample:
  * ``ped_induced``  : the robot is AT REST: |v_robot| < V_REST (both the odometry twist and the position difference over +-0.1 s) AND the commanded linear
                       velocity was zero (|cmd v| < CMD_ZERO) during the CMD_WINDOW s before the contact. This is the "passive safety" situation of Fraichard et al.
                       (the robot is not moving at the contact, the pedestrian came to it). The reference must be verified before it goes into the paper.
  * ``robot_moving`` : every other contact.
V_REST is the measured odometry noise level: in the Arena runs the odometry is the Gazebo ground truth; over the stationary pre-GO segments of 8 runs
(2136 samples, robot commanded zero, runs q-disc / q-twoch 2026-11-07) the twist |v| was <= 1.3e-4 m/s and the position-difference speed (distinct
timestamps) <= 2.7 mm/s (p99 0.5 mm/s); V_REST = 5 mm/s is that maximum rounded up. Without cmd_vel in the bag only the odometry criterion is used
(``cmd_available: false`` in the output).
Recorded per event: time, pedestrian, robot speed, pedestrian speed, closing speed (-d|p_ped - p_robot|/dt, > 0 approaching), commanded-zero flag, class.
"""
import numpy as np

V_REST = 0.005       # [m/s] measured odometry noise level, rounded up (see module docstring)
CMD_ZERO = 1e-3      # [m/s] |commanded linear velocity| below this = commanded zero
CMD_WINDOW = 0.3     # [s] the command must have been zero this long before the contact
SPEED_WINDOW = 0.1   # [s] half-width of the position-difference velocity estimate


def _interp_xy(t, xy, tq):
    return np.stack([np.interp(tq, t, xy[:, 0]), np.interp(tq, t, xy[:, 1])], axis=-1)


def attribute_collisions(ot, oxy, gt, radii, robot_r, ov=None, cmd=None, v_rest: float = V_REST) -> dict:
    """ot (N,), oxy (N, 2): robot odometry; ov (N,) odometry linear twist (optional); gt: id -> (t, xy); radii: id -> r (or float);
    cmd: (M, >=2) array of (t, v_lin, ...) commanded velocities (optional)."""
    ot, oxy = np.asarray(ot, float), np.asarray(oxy, float).reshape(-1, 2)
    events = []
    cmd = None if cmd is None or len(cmd) == 0 else np.asarray(cmd, float)
    for pid, (gt_t, gt_xy) in gt.items():
        r_p = float(radii[pid]) if isinstance(radii, dict) else float(radii)
        gt_t, gt_xy = np.asarray(gt_t, float), np.asarray(gt_xy, float)
        p = _interp_xy(gt_t, gt_xy, ot)
        d = np.linalg.norm(p - oxy, axis=1)
        m = d < robot_r + r_p
        starts = np.nonzero(m & ~np.concatenate([[False], m[:-1]]))[0]
        for k in starts:
            t = ot[k]
            v_rob = (_interp_xy(ot, oxy, t + SPEED_WINDOW) - _interp_xy(ot, oxy, t - SPEED_WINDOW)) / (2 * SPEED_WINDOW)
            v_ped = (_interp_xy(gt_t, gt_xy, t + SPEED_WINDOW) - _interp_xy(gt_t, gt_xy, t - SPEED_WINDOW)) / (2 * SPEED_WINDOW)
            sp_rob = float(np.linalg.norm(v_rob))
            if ov is not None:
                sp_rob = max(sp_rob, float(abs(np.asarray(ov, float)[k])))
            rel = p[k] - oxy[k]
            closing = -float(np.dot(rel, v_ped - v_rob) / max(np.linalg.norm(rel), 1e-9))
            if cmd is not None:
                w = (cmd[:, 0] <= t) & (cmd[:, 0] >= t - CMD_WINDOW)
                cmd_zero = bool(w.any() and np.all(np.abs(cmd[w, 1]) < CMD_ZERO))
            else:
                cmd_zero = True
            at_rest = bool(sp_rob < v_rest and cmd_zero)
            events.append({"t": float(t), "ped": int(pid) if not isinstance(pid, str) else pid, "robot_speed_mps": sp_rob,
                           "ped_speed_mps": float(np.linalg.norm(v_ped)), "closing_speed_mps": closing, "commanded_zero": cmd_zero,
                           "class": "ped_induced" if at_rest else "robot_moving"})
    events.sort(key=lambda e: e["t"])
    n_ind = sum(1 for e in events if e["class"] == "ped_induced")
    return {"collisions_ped_induced": n_ind, "collisions_robot_moving": len(events) - n_ind, "collisions_ped_total": len(events),
            "collision_events_ped_detail": events, "v_rest_mps": v_rest, "cmd_available": cmd is not None}
