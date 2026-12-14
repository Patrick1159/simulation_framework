"""Scenario validator: reject scripts that break kinematic limits, hit static geometry, make
pedestrians overlap, show a pedestrian standing in view before it moves, or do not realise the
gap of a designed pedestrian pair."""
import math
from dataclasses import dataclass, field
from itertools import combinations
from typing import Dict, List, Optional

import numpy as np

from . import geometry as geo
from .labeler import FovParams, ped_visibility
from .scenario import CAMERA_AHEAD, Scenario
from .trajectory import Trajectory, build_trajectories


PED_GAP_MARGIN = 0.3   # [m] minimal gap between two pedestrian disc boundaries unless the pair is designated (reject d < 2r + margin; the margin
                       # equals the smallest designed near-miss gap, so an undesignated pair is never closer than the closest designed one)
PAIR_GAP_TOL = 0.1     # [m] tolerance of a designed near-miss gap (the arrival times are quantised to dt: v * dt / 2 ~ 0.03-0.07 m)
ROBOT_START_KEEP_OUT = 0.5   # [m] extra clearance (beyond the disc radii) that no pedestrian may violate at the waiting robot until START_WINDOW
START_WINDOW = 1.0     # [s] after GO the robot is still at rest (measured start-up lag 0.74 s)
STAND_SPEED = 0.05     # [m/s] below this a pedestrian counts as standing; only designed dwells may stand (``meta.dwells``)
STAND_TAIL = 0.3       # [s] a smoothstep ramp (peak acceleration 1 m/s^2, v <= 1.4 m/s) stays below STAND_SPEED for up to 0.25 s at its rest end: the standing
                       # interval measured on the samples may exceed the designed dwell by this much on each side, and one that starts at the onset is the ramp-up


@dataclass
class Issue:
    kind: str
    detail: str


@dataclass
class ValidationReport:
    issues: List[Issue] = field(default_factory=list)
    achieved: Dict[str, list] = field(default_factory=dict)  # "_pairs": achieved gap of every designated pair

    @property
    def ok(self) -> bool:
        return not self.issues

    def kinds(self) -> List[str]:
        return sorted(set(i.kind for i in self.issues))

    def __str__(self) -> str:
        if self.ok:
            return "OK"
        return "; ".join("%s: %s" % (i.kind, i.detail) for i in self.issues)


def pair_closest_approach(a: Trajectory, b: Trajectory):
    """(min distance, time) between two trajectories sampled on the same grid."""
    d = np.linalg.norm(a.xy - b.xy, axis=1)
    k = int(np.argmin(d))
    return float(d[k]), float(a.t[k]), k


def camera_pose(scn: Scenario):
    """Camera (optical centre) position and yaw at the robot start pose: ``CAMERA_AHEAD`` ahead of base_link."""
    sx, sy, yaw = scn.robot.start[0], scn.robot.start[1], scn.robot.start[2]
    return np.array([sx + CAMERA_AHEAD * math.cos(yaw), sy + CAMERA_AHEAD * math.sin(yaw)]), float(yaw)


def _fov(scn: Scenario) -> FovParams:
    return FovParams(scn.camera.h_fov_deg, scn.camera.min_depth, scn.camera.max_depth)


def _disc_visible(cam, yaw, centre, radius, polys, fov) -> dict:
    """The pedestrian is a disc, not a point: it is visible if ANY of the disc's centre, its two lateral extreme points (perpendicular
    to the camera ray) or its point nearest to the camera passes ``ped_visibility`` (the one definition, applied to probe points).
    A pedestrian whose centre is a degree outside the FOV still shows its body in the image edge (observed: detections of a held
    pedestrian 1 deg outside the centre-ray FOV)."""
    d = np.asarray(centre, float) - cam
    n = np.linalg.norm(d)
    u = d / n if n > 1e-9 else np.array([1.0, 0.0])
    lat = np.array([-u[1], u[0]])
    pts = [np.asarray(centre, float), centre + radius * lat, centre - radius * lat, centre - radius * u]
    gt = {i: (np.array([0.0, 1.0]), np.stack([q, q])) for i, q in enumerate(pts)}
    vis = ped_visibility(gt, np.array([0.0]), cam[None, :], np.array([yaw]), polys, fov, 1e-3)
    infov = any(bool(v[0][0]) for v in vis.values())
    seen = any(bool(v[0][0] and not v[1][0]) for v in vis.values())
    return {"visible": seen, "in_fov": infov, "blocked": infov and not seen,
            "by": sorted(set().union(*[v[2][0] for v in vis.values()]))}


def pre_go_visibility(scn: Scenario, trajs: Optional[Dict[int, Trajectory]] = None) -> Dict[int, dict]:
    """Per pedestrian: is it visible from the robot start pose while it waits at its pre-go pose?

    The pre-go pose is the first sample of its trajectory (the pose it holds until its onset). Visible = ``labeler.ped_visibility`` (the one visibility definition: axial depth in
    [min_depth, max_depth], |bearing| <= h_fov/2, centre ray not blocked by an occluder polygon or by the disc of
    another waiting pedestrian). Map walls are NOT used (the scenario does not know the map): the check is
    conservative, a pedestrian hidden only by a wall is reported visible."""
    if trajs is None:
        trajs = build_trajectories(scn)
    cam, yaw = camera_pose(scn)
    polys = [(o.id, np.asarray(o.polygon, float)) for o in scn.occluders]
    rad = {p.id: p.radius for p in scn.pedestrians}
    out = {}
    for pid, tr in trajs.items():
        r = _disc_visible(cam, yaw, tr.xy[0], rad[pid], polys, _fov(scn))
        rel = tr.xy[0] - cam
        r.update(xy=[float(v) for v in tr.xy[0]], axial_depth=float(rel[0] * math.cos(yaw) + rel[1] * math.sin(yaw)))
        out[pid] = r
    return out


def standing_intervals(tr: Trajectory, min_dur: float = 0.2, v_eps: float = STAND_SPEED):
    """[(t_begin, t_end)] of the intervals after the onset in which the pedestrian stands (speed < v_eps for >= min_dur)."""
    sp = np.linalg.norm(tr.velocity_samples(), axis=1)
    k0 = tr.onset_index
    out, i = [], k0
    while i < len(sp):
        if sp[i] < v_eps:
            j = i
            while j < len(sp) and sp[j] < v_eps:
                j += 1
            if tr.t[j] - tr.t[i] >= min_dur:
                out.append((float(tr.t[i]), float(tr.t[j])))
            i = j
        else:
            i += 1
    return out


def _motion_checks(scn: Scenario, trajs: Dict[int, Trajectory], rep: "ValidationReport", clearance_fn=None, held_onset: bool = False) -> None:
    """Motion-library rules: onset <= GO, designed standing only, free space, robot keep-out, pair gaps, GT velocity."""
    rad = {p.id: p.radius for p in scn.pedestrians}
    spec = {p.id: p.trajectory for p in scn.pedestrians}
    for pid, tr in trajs.items():
        if tr.onset > 1e-9 and not held_onset:
            rep.issues.append(Issue("starts_after_go", "ped %d starts to move at t=%.2f s > GO: it would wait (possibly in view) while the robot drives"
                                    % (pid, tr.onset)))
        dw = [(a, b) for a, b, _ in spec[pid].get("meta", {}).get("dwells", [])]
        for (a, b) in standing_intervals(tr):
            if a <= tr.onset + STAND_TAIL:
                continue
            if not any(a >= da - STAND_TAIL and b <= db + STAND_TAIL for da, db in dw):
                rep.issues.append(Issue("stands_still", "ped %d stands still during [%.2f, %.2f] s, not a designed dwell" % (pid, a, b)))
        if np.linalg.norm(tr.velocity_samples()[-1]) < STAND_SPEED:
            rep.issues.append(Issue("stands_still", "ped %d does not move at the end of the scene" % pid))
        if np.linalg.norm(tr.xy[0] - tr.xy[min(tr.onset_index + 1, len(tr.t) - 1)]) > 0.2:
            rep.issues.append(Issue("gt_velocity", "ped %d: first step too long" % pid))
        # GT velocity = derivative of the replayed trajectory: compare Trajectory.vel with the position difference over +-0.25 s
        t = tr.t[(tr.t >= tr.t[0] + 0.3) & (tr.t <= tr.t[-1] - 0.3)]
        if len(t):
            v1 = tr.vel(t)
            v2 = (tr.pos(t + 0.25) - tr.pos(t - 0.25)) / 0.5
            lim = 0.2 + scn.limits.a_max * 0.25           # a changing velocity moves the 0.5 s mean by at most a_max * 0.25
            if float(np.max(np.linalg.norm(v1 - v2, axis=1))) > lim:
                rep.issues.append(Issue("gt_velocity", "ped %d: published velocity differs from the position difference by > %.2f m/s" % (pid, lim)))
        if clearance_fn is not None:
            c = clearance_fn(tr.xy)
            if float(np.min(c)) < rad[pid] + 0.05 - 1e-6:
                k = int(np.argmin(c))
                rep.issues.append(Issue("off_free_space", "ped %d: clearance %.2f m < %.2f m at t=%.2f (map non-free cell or occluder)"
                                        % (pid, c[k], rad[pid] + 0.05, tr.t[k])))
    # waiting robot keep-out
    s = np.array(scn.robot.start[:2], float)
    for pid, tr in trajs.items():
        m = tr.t <= START_WINDOW
        d = np.linalg.norm(tr.xy[m] - s[None, :], axis=1)
        if d.min() < rad[pid] + scn.robot.radius + ROBOT_START_KEEP_OUT:
            rep.issues.append(Issue("robot_start_conflict", "ped %d passes %.2f m from the waiting robot (needs >= %.2f m) before t=%.1f s"
                                    % (pid, d.min(), rad[pid] + scn.robot.radius + ROBOT_START_KEEP_OUT, START_WINDOW)))
    # pair gaps
    desig = {frozenset(p["ids"]): p for p in scn.pairs}
    pair_res = []
    for a, b in combinations(sorted(trajs), 2):
        dmin, tmin, _ = pair_closest_approach(trajs[a], trajs[b])
        gap = dmin - rad[a] - rad[b]
        pr = desig.get(frozenset((a, b)))
        if pr is None:
            if gap < PED_GAP_MARGIN - 1e-9 and dmin >= rad[a] + rad[b] - 1e-9:
                rep.issues.append(Issue("ped_proximity", "peds %d,%d pass with a gap of %.2f m < %.2f m at t=%.2f (not a designated pair)"
                                        % (a, b, gap, PED_GAP_MARGIN, tmin)))
        else:
            pair_res.append({"ids": [a, b], "type": pr["type"], "gap_min_m": gap, "t": tmin})
            if pr["type"] == "cross" and abs(gap - float(pr["gap_target_m"])) > PAIR_GAP_TOL:
                rep.issues.append(Issue("pair_gap", "ped-ped cross %d,%d: achieved gap %.2f m vs designed %.2f m" % (a, b, gap, pr["gap_target_m"])))
    rep.achieved["_pairs"] = pair_res


def validate_scenario(scn: Scenario, trajs: Optional[Dict[int, Trajectory]] = None, clearance_fn=None, held_onset: bool = False) -> ValidationReport:
    """Checks (all must pass):
    speed/acceleration limits (finite differences of the sampled trajectory; the initial jump from
    rest to the start velocity is not counted); pedestrian disc vs static polygons (continuous along
    the sample segments); pedestrian discs overlapping each other; robot start/goal inside an
    occluder.

    Motion-library rules (:func:`_motion_checks`): ``starts_after_go`` (onset <= GO for every pedestrian: nobody waits while the robot drives),
    ``stands_still`` (pedestrians stand only inside their designed ``meta.dwells`` and move at the end of the scene), ``gt_velocity`` (the published
    velocity ``Trajectory.vel`` agrees with the position difference over +-0.25 s), ``off_free_space`` (``clearance_fn(points)`` >= radius + 0.05 m;
    optional: the scene node has no map), ``robot_start_conflict`` (nobody within r_ped + r_robot + 0.5 m of the waiting robot until 1 s after GO),
    ``ped_proximity`` (undesignated pedestrian pairs keep a gap >= PED_GAP_MARGIN between the DISC BOUNDARIES; the near-miss gap of a designated
    pair is gap = centre distance - r_a - r_b, so a near miss never overlaps: ``ped_overlap`` stays absolute) and ``pair_gap`` (designed ped-ped cross).

    Pre-go visibility: no pedestrian may be visible from the robot start pose at the pose where it
    waits until its onset (:func:`pre_go_visibility`, kind ``visible_before_motion``), so no pedestrian
    is ever seen standing still.

    ``held_onset`` (opt-in, study scenes of the scene matrix): a pedestrian may start to move after GO (``starts_after_go`` is not raised) because it
    is HELD at its first sample until its onset. That is safe only while the held pose is invisible: ``visible_before_motion`` checks it from the robot start
    pose, ``scene_stats.onset_hold_ok`` / ``study_checks`` along the whole route prefix. Default False."""
    rep = ValidationReport()
    if trajs is None:
        trajs = build_trajectories(scn)
    radius = {p.id: p.radius for p in scn.pedestrians}
    polys = [(o.id, geo.as_polygon(o.polygon)) for o in scn.occluders]

    for pid, tr in trajs.items():
        v = tr.velocity_samples()
        speed = np.linalg.norm(v, axis=1)
        if speed.max() > scn.limits.v_max + 1e-6:
            rep.issues.append(Issue("speed", "ped %d max speed %.3f > %.3f" % (pid, speed.max(), scn.limits.v_max)))
        if len(tr.t) > 2:
            acc = np.linalg.norm(tr.acceleration_samples(), axis=1)
            k_on = tr.onset_index
            if k_on >= 1 and k_on - 1 < len(acc):
                acc[k_on - 1] = 0.0      # the step from rest to the start velocity at the onset is not counted
            if acc.max() > scn.limits.a_max + 1e-6:
                rep.issues.append(Issue("accel", "ped %d max accel %.3f > %.3f" % (pid, acc.max(), scn.limits.a_max)))
        lo, hi = tr.xy.min(axis=0), tr.xy.max(axis=0)
        for oid, poly in polys:
            if np.maximum(poly.min(axis=0) - hi, lo - poly.max(axis=0)).max() > radius[pid] + 1e-6:
                continue      # the bounding boxes of path and polygon are farther apart than the disc radius: no contact, whatever the exact distance
            dist = geo.segments_polygon_distance(tr.xy[:-1], tr.xy[1:], poly)
            if dist.min() < radius[pid]:
                k = int(np.argmin(dist))
                rep.issues.append(Issue("static_collision", "ped %d within %.2f m of occluder %s at t=%.2f"
                                        % (pid, dist.min(), oid, tr.t[k])))

    for a, b in combinations(sorted(trajs), 2):
        dmin, tmin, _ = pair_closest_approach(trajs[a], trajs[b])
        if dmin < radius[a] + radius[b] - 1e-9:
            rep.issues.append(Issue("ped_overlap", "peds %d,%d closest %.2f m < %.2f m at t=%.2f"
                                    % (a, b, dmin, radius[a] + radius[b], tmin)))

    _motion_checks(scn, trajs, rep, clearance_fn, held_onset)

    for pid, r in pre_go_visibility(scn, trajs).items():
        if r["visible"]:
            rep.issues.append(Issue("visible_before_motion",
                                    "ped %d waits at (%.2f, %.2f) in view of the robot start pose (axial depth %.2f m, FOV %s): "
                                    "it would stand still in view"
                                    % (pid, r["xy"][0], r["xy"][1], r["axial_depth"], "inside" if r["in_fov"] else "outside")))

    for label, pos in (("start", scn.robot.start[:2]), ("goal", scn.robot.goal[:2])):
        for oid, poly in polys:
            if geo.points_polygon_distance(np.array([pos]), poly)[0] < scn.robot.radius:
                rep.issues.append(Issue("robot_in_occluder", "robot %s within robot radius of occluder %s" % (label, oid)))
    return rep
