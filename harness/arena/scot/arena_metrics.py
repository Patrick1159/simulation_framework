#!/usr/bin/env python3
"""Post-run metrics of an Arena SCOT closed-loop run (runs in the scot-arena container, system python3).

  arena_metrics.py --run-dir RUN --scene scene.yaml [--goal-tol 0.6] [--goal-settle 1.0] [--sigma-a 0.15] [--eps 0.05]

Reads RUN/raw.bag and writes
  planning_metrics.json  path length, goal, clearance/collisions vs GT pedestrians and static boxes, perception and
                         planner message counts, MPC solve time, appearance worker counts/latency, `valid` + `invalid_reasons`
                         Goal rule (2026-11-07): success = min distance to the goal <= goal_tol at ANY time
                         (`min_goal_distance_m`, `t_goal_reached_s` after go); the run ends goal_settle s after the first
                         entry (arena_wait.py), `t_after_goal_s` records what was actually left. `final_goal_distance_m` is kept.
  tracking_metrics.json  MOTA/IDF1/IDSW and predictive NEES/coverage (scot_bench) on the VISIBLE GT (FOV, axial depth,
                         not occluded), reported TWICE: on all published tracks (planner-visible, incl. TENTATIVE:
                         `mot_all_published`, `predictive_all_published`; legacy keys `mot_visible_gt` /
                         `predictive_visible_gt` are the same) and on CONFIRMED+COASTING only (`mot_confirmed_only`,
                         `predictive_confirmed_only`); `latency_chain` per GT pedestrian (scot_bench.latency): first visible
                         frame -> detection -> published track -> confirmed track -> planner obstacle; crossing events from
                         the labeler, predictive scores inside the ambiguity windows
                         Scripted non-human agents (scene `pedestrians[].kind` != person, 2026-11-21): every scripted agent, whatever its kind, stays in
                         the existing keys (`collision_events_ped`, `min_clearance_ped_m`, MOT/IDF1 on the visible GT, ...: "ped" = scripted agent, as
                         before). Per-kind additions: `agent_kind` {id: kind}, `collision_events_by_kind`, `min_clearance_by_kind_m` (planning_metrics.json),
                         `visible_gt_by_kind`, `detection_rate_by_kind` (tracking_metrics.json; rate = visible-GT frames with a track within the match
                         gate / visible-GT frames, per kind, for all published and for confirmed-only tracks). Clearance and collision use each agent's
                         own scene `radius`. A non-person agent lower than the camera (`PedSpec.occludes` False) is labelled itself but occludes nobody.
  scene_check.json       validator report of the scenario + realised crossing (offset, time) from the recorded GT +
                         Gazebo actor poses vs GT
  csv/                   gt.csv tracker.csv camera.csv detections.csv ... (scot_bench bag_to_csv); mpc_status.csv (this script: one row per /mpc/status
                         message: t_rel_go, success, solve_ms, exit_flag, exit_text; exit_flag / exit_text and the T-MPC columns n_guidance, best_solver, best_class, solver_exit, solver_class, solver_obj empty for a bag of an old planner binary)
Scene matrix additions (2026-11-21, scene_build_plan.md 3.3 / 4.4 / 6; all additive):
  planning_metrics.json  `min_clearance_static_by_class_m`, `collision_events_static_by_class`, `static_count_by_class` (clutter height classes
                         low/mid/tall/pole), `view_count_peak1s_realised` / `view_count_max_realised` / `view_count_mean_realised` (persons in the view
                         wedge 87 deg, 0.3-7 m, not behind a static polygon, 1-s sustained peak; series in csv/view_count.csv), `start_mode`,
                         `trigger_lag_s` / `trigger_fired` per sync group (lag = T_f - t_go - tau*), `encounter_happened` + `encounter_detail`
                         (2026-11-24: from the GT frames: some agent with min centre distance < 2.0 m and in
                         the camera view >= 1.0 s of the 5.0 s before it; per agent min_dist_m, t_closest_*, in_view_s_pre, flags), `encounter_designed`
                         (+ `encounter_designed_detail`) = the old result from the scene's `study.interactions`; `arena_metrics.py --encounter-only` recomputes
                         the new flag from csv/ alone
  encounter.json         the same flags: `detail` per agent, `designed_detail` per designed interaction (scene `study.interactions`)
  events.json            t_go_sim, start mode, per-group clocks, designed events (`study.events`) with their realised sim time (time mode t_go + t;
                         progress mode T_f(g) + t - tau*), realised occlusion intervals / crossings from the labeler, `occlusion_realised_s`
  tracking_metrics.json  `static_detection_by_class` (fraction of 3 Hz costmap frames with the object in view in which a lethal cell lies in its footprint)
All times are sim times. t_go = stamp of /scot_arena/goal (start of robot goal AND pedestrian script).
"""
import argparse
import json
import math
import os
import subprocess
import sys

import numpy as np
import yaml

from scot_bench import geometry as geo
from scot_bench.evaluation import EvalConfig, build_frames, evaluate, event_mask, summarize_predictive
from scot_bench.io_csv import (filter_tracker_frames, load_camera_csv, load_detections_csv, load_gt_csv,
                               load_tracker_csv)
from scot_bench.latency import STATUS_TENTATIVE, latency_chain, motion_onsets
from scot_bench.labeler import FovParams, label_run, labels_to_dict
from scot_bench.scenario import load_scenario
from scot_bench.trajectory import build_trajectories
from scot_bench.validator import validate_scenario


def jsonable(o):
    if isinstance(o, dict):
        return {str(k): jsonable(v) for k, v in o.items() if k != "matches"}
    if isinstance(o, (list, tuple)):
        return [jsonable(v) for v in o]
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, float) and (math.isnan(o) or math.isinf(o)):
        return None
    return o


def rect_polygon(cx, cy, sx, sy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)]
    return np.array([[cx + c * x - s * y, cy + s * x + c * y] for x, y in pts])


def episodes_below(t, v, thr):
    """number of contiguous runs with v < thr"""
    m = v < thr
    return int(np.sum(m[1:] & ~m[:-1]) + (1 if len(m) and m[0] else 0))


def read_bag(bag_path, tracks_topic="/scot/tracks"):
    import rosbag      # lazy: the pure functions of this module are importable (and unit-tested) without ROS
    d = {k: [] for k in ("odom", "goal", "tracks", "track_rows", "boxes", "obs", "obs_rows", "obs_rad", "status", "ok", "stop", "cmd_raw",
                         "cmd", "ms", "ms_model", "dropped", "app_req", "app_res", "app_ready", "app_stats",
                         "filt", "decomp", "costmap", "triggers", "costgrid", "gpath")}
    models = {}
    with rosbag.Bag(bag_path) as bag:
        t_first = bag.get_start_time()
        t_last = bag.get_end_time()
        for topic, m, t in bag.read_messages(topics=[
                "/scot_disc/odom", "/scot_arena/goal", tracks_topic, "/umap/3D_bounding_boxes", "/doa_obstacles_tmpc",
                "/mpc/status", "/scot/perception_ok", "/scot/safety_stop", "/mpc/cmd_vel_raw", "/scot_disc/cmd_vel",
                "/scot/tracker_ms", "/scot_arena/model_states_20hz", "/scot/export_dropped", "/scot/appearance_request",
                "/scot/appearance_result", "/scot/appearance_ready", "/appearance_worker/stats",
                "/scot/static_filter_stats", "/mpc/decomp_stats", "/mpc/costmap_stats", "/scot_arena/triggers", "/scot_arena/static_costmap_3hz", "/scot_arena/global_path_stats"]):
            ts = t.to_sec()
            if topic == "/scot_disc/odom":
                p, q = m.pose.pose.position, m.pose.pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                d["odom"].append((m.header.stamp.to_sec(), p.x, p.y, yaw, m.twist.twist.linear.x))
            elif topic == "/scot_arena/goal":
                d["goal"].append((m.header.stamp.to_sec(), m.pose.position.x, m.pose.position.y))
            elif topic == tracks_topic:          # /scot/tracks (SCOT) or /frontend/tracks (gt | dodt | fapp), same message type
                d["tracks"].append((m.header.stamp.to_sec(), len(m.tracks)))
                for k in m.tracks:
                    x = k.modes[0].x if len(k.modes) else (float("nan"),) * 4
                    d["track_rows"].append((m.header.stamp.to_sec(), int(k.id), int(k.status), bool(k.mover),
                                            float(k.existence), float(x[0]), float(x[1])))
            elif topic == "/umap/3D_bounding_boxes":
                d["boxes"].append((m.header.stamp.to_sec(), len(m.box_ids)))
            elif topic == "/doa_obstacles_tmpc":
                d["obs"].append((ts, len(m.obstacles)))
                for o in m.obstacles:
                    d["obs_rows"].append((m.header.stamp.to_sec(), int(o.id), o.pose.position.x, o.pose.position.y))
                    d["obs_rad"].append(float(getattr(o, "radius", 0.0)))   # ObstacleGMM.radius (bags before 2026-11-21 have none: 0 = planner config)
            elif topic == "/mpc/status":
                # exit_flag / exit_text: solver exit code of the solve (mpc_nav/MPCStatus since 2026-11-24; bags before have none: None)
                # T-MPC diagnostics (mpc_nav/MPCStatus since 2026-11-24, second extension): guidance classes found, selected solver / class, per-solver
                # exit code / class / objective (None / empty for bags of an older planner binary)
                d["status"].append((ts, bool(m.success), float(m.solve_time_ms), getattr(m, "exit_flag", None), getattr(m, "exit_text", None),
                                    getattr(m, "n_guidance", None), getattr(m, "best_solver", None), getattr(m, "best_class", None),
                                    list(getattr(m, "solver_exit_codes", None) or []), list(getattr(m, "solver_classes", None) or []),
                                    list(getattr(m, "solver_objectives", None) or [])))
            elif topic == "/scot/perception_ok":
                d["ok"].append((ts, bool(m.data)))
            elif topic == "/scot/safety_stop":
                d["stop"].append((ts, bool(m.data)))
            elif topic == "/mpc/cmd_vel_raw":
                d["cmd_raw"].append((ts, m.linear.x, m.angular.z))
            elif topic == "/scot_disc/cmd_vel":
                d["cmd"].append((ts, m.linear.x, m.angular.z))
            elif topic == "/scot/export_dropped":
                d["dropped"].append((ts, int(m.data)))
            elif topic == "/scot/appearance_request":
                d["app_req"].append((ts, len(m.det_ids)))
            elif topic == "/scot/appearance_result":
                d["app_res"].append((ts, len(m.det_ids), int(sum(1 for v in m.valid if v)),
                                     ts - m.header.stamp.to_sec()))   # bag time - image stamp (sim s)
            elif topic == "/scot/appearance_ready":
                d["app_ready"].append((ts, bool(m.data)))
            elif topic == "/appearance_worker/stats":
                d["app_stats"].append((ts,) + tuple(float(v) for v in m.data))
            elif topic == "/scot/static_filter_stats":      # [cloud_stamp, publish_time, n_in, n_removed, n_centres, proc_ms]
                d["filt"].append(tuple(float(v) for v in m.data))
            elif topic == "/mpc/decomp_stats":              # [stamp, n_occupied_cells, rows_used, rows_available, update_ms, n_truncated]
                d["decomp"].append(tuple(float(v) for v in m.data))
            elif topic == "/scot_arena/global_path_stats":  # [stamp, calls, ok, failures, published, replans, held_len_m, last_plan_ms, held_is_straight, max_plan_ms, (extended, 22 values) clears, clear_failures, clear_timeouts, side_flips, side_flips_raw, max_lat_dev, n_bent, bent_static, bent_ped, bent_other, bent_none, max_lat_dev_raw] (arena_global_path.py)
                d["gpath"].append(tuple(float(v) for v in m.data))
            elif topic == "/mpc/costmap_stats":             # [now, age_at_solve_s, receive_delay_s, n_lethal_cells]
                d["costmap"].append(tuple(float(v) for v in m.data))
            elif topic == "/scot_arena/triggers":          # std_msgs/String JSON, latched, republished at every fire (arena_scene_node.py)
                d["triggers"].append((ts, json.loads(m.data)))
            elif topic == "/scot_arena/static_costmap_3hz":  # nav_msgs/OccupancyGrid, FREE 0 / LETHAL 100: keep the lethal cell centres only
                d["costgrid"].append((m.header.stamp.to_sec(), lethal_xy(m.data, m.info.width, (m.info.origin.position.x, m.info.origin.position.y),
                                                                      m.info.resolution), float(m.info.resolution)))
            elif topic == "/scot/tracker_ms":
                d["ms"].append((ts, float(m.data)))
            elif topic == "/scot_arena/model_states_20hz":
                for n, pose in zip(m.name, m.pose):
                    if n.startswith("ped") or n == "scot_disc" or n.startswith("scot_occ"):
                        models.setdefault(n, []).append((ts, pose.position.x, pose.position.y))
    return d, models, (t_first, t_last)


def occluding_ids(scn):
    """Ids of the scripted agents that may hide another agent from the level camera (labeler `occluding_ids`); None = all of them (every scene
    without a low non-human agent: identical to the behaviour before 2026-11-21)."""
    ids = set(p.id for p in scn.pedestrians if p.occludes)
    return None if len(ids) == len(scn.pedestrians) else ids


def detection_rate_by_kind(frames, matches, kind_of):
    """Per kind: {n_gt_frames, n_matched, rate}. frames = evaluation.build_frames output (visible GT ids per tracker frame), matches = mot['matches']
    (per frame {track id: gt id}); a GT agent counts as detected in a frame when a published track is matched to it (match gate of EvalConfig)."""
    out = {}
    for fr, m in zip(frames, matches):
        matched = set(m.values())
        for g in fr["gt_ids"]:
            o = out.setdefault(kind_of.get(g, "person"), {"n_gt_frames": 0, "n_matched": 0})
            o["n_gt_frames"] += 1
            o["n_matched"] += int(g in matched)
    for o in out.values():
        o["rate"] = o["n_matched"] / o["n_gt_frames"] if o["n_gt_frames"] else None
    return out


# ======================================================================================================================================
# 2026-11-21 (scene matrix, plan 4.4 / 6 / 3.3): static layer per class, start clocks, designed events, view count, encounter flag.
# Everything below is pure numpy (no ROS) and unit-tested in scot_bench/tests/test_static_layout.py.
# Scene yaml keys read here (written by the study generator):
#   pedestrians[].start = {sync_group, s_trigger_m, tau_trigger_s}        (see arena_scene_node.py: start clocks)
#   study.start_mode, study.events = [{t (script s, GO = 0), kind, ids, params}],
#   study.interactions = [{name, type: I1|I2|I3|I4|I5|I6|I9|I10|I10_headon|I10_cross, ids: [core agent ids], designed_min_dist_m (I1/I5/I10),
#                          junction_xy (I9), band_lo (I6)}]      (own schema, plan 6 leaves it open; see scene_B_report.md)
# ======================================================================================================================================
VIEW_MAX_DEPTH = 7.0      # [m] depth limit of the nominal view wedge (density statistic, D11) and of the I2 "within 7 m axial depth" criterion
VIEW_DT = 0.05            # [s] sampling of the view count


def static_class_metrics(ot, oxy, entries, off, robot_r):
    """Robot disc vs the clutter footprints, split by height class (`static_layout` entries, world = local + off). Returns
    {count_by_class, min_clearance_static_by_class_m, collision_events_static_by_class}; clearance = polygon distance - robot_r (negative = contact)."""
    from scot_bench import geometry as geo
    from scot_bench.static_layout import CLASSES, entry_polygon
    out = {"static_count_by_class": {}, "min_clearance_static_by_class_m": {}, "collision_events_static_by_class": {}}
    for c in CLASSES:
        ps = [entry_polygon(e, off) for e in entries if e["cls"] == c]
        out["static_count_by_class"][c] = len(ps)
        if not ps:
            continue
        cl = np.min(np.stack([geo.points_polygon_distance(oxy, p) for p in ps]), axis=0) - robot_r
        out["min_clearance_static_by_class_m"][c] = float(cl.min())
        out["collision_events_static_by_class"][c] = episodes_below(ot, cl, 0.0)
    return out


def cam_pose_at(cam_t, cam_xy, cam_yaw, tt):
    """Camera pose interpolated at times tt (yaw unwrapped)."""
    cam_t, cam_xy = np.asarray(cam_t, float), np.asarray(cam_xy, float)
    yaw = np.unwrap(np.asarray(cam_yaw, float))
    return (np.stack([np.interp(tt, cam_t, cam_xy[:, 0]), np.interp(tt, cam_t, cam_xy[:, 1])], 1), np.interp(tt, cam_t, yaw))


def view_count_series(gt, person_ids, cam_t, cam_xy, cam_yaw, occ_polys, t0, t1, fov, dt=VIEW_DT):
    """n(t) = number of persons whose centre is in the camera view wedge `fov` (labeler FovParams) and not behind a static polygon
    (occ_polys = [(id, polygon)], agent-agent occlusion ignored), at t0, t0 + dt, ... < t1. Returns (tt, n)."""
    from scot_bench.labeler import ped_visibility
    tt = np.arange(t0, t1, dt)
    if len(tt) == 0 or not person_ids:
        return tt, np.zeros(len(tt), int)
    cxy, cyaw = cam_pose_at(cam_t, cam_xy, cam_yaw, tt)
    vis = ped_visibility({i: gt[i] for i in person_ids}, tt, cxy, cyaw, occ_polys, fov, 0.25, occluding_ids=set())
    n = np.zeros(len(tt), int)
    for infov, blocked, _ in vis.values():
        n += (infov & ~blocked).astype(int)
    return tt, n


def peak_sustained(n, dt=VIEW_DT, window_s=1.0):
    """Level statistic (D11): max over t of the minimum of n on [t, t + window_s] (the largest count held for window_s)."""
    n = np.asarray(n)
    w = int(round(window_s / dt)) + 1
    if len(n) < w:
        return int(n.min()) if len(n) else 0
    m = np.lib.stride_tricks.sliding_window_view(n, w).min(axis=1)
    return int(m.max())


def posthoc_triggers(ot, oxy, t_go, start_xy, goal_xy, groups):
    """T_f per group recomputed from the recorded odometry with the node's own clock class (works in both start modes): {g: {T_f, s_fire}}."""
    from arena_scene_node import StartClocks
    ck = StartClocks("progress", start_xy, goal_xy, groups)
    ck.set_go(t_go)
    for t, p in zip(ot, oxy):
        ck.on_odom(float(t), p)
    return ck.fired


def event_sim_time(mode, t_go, T_f, tau_star, tau_event):
    """Sim time of a designed event (script time tau_event, GO = 0 in the nominal clock): time mode t_go + tau; progress mode T_f(g) + (tau - tau*),
    None when the group's trigger never fired."""
    if mode == "time":
        return float(t_go + tau_event)
    return None if T_f is None else float(T_f + (tau_event - tau_star))


def convert_events(events, of, groups, fired, mode, t_go):
    """Designed events + realised sim times. `events` = study.events, `of`/`groups` from arena_scene_node.agent_groups, `fired` = {g: {T_f, s_fire}}."""
    out = []
    for ev in events or []:
        g = (ev.get("params", {}) or {}).get("sync_group") or next((of[i] for i in ev.get("ids", []) if i in of), None)
        tau_star = groups[g]["tau_trigger_s"] if g in groups else 0.0
        T_f = fired.get(g, {}).get("T_f") if g is not None else None
        if g is None and mode == "progress":
            ts = None
        else:
            ts = event_sim_time(mode, t_go, T_f if g is not None else None, tau_star, float(ev["t"]))
        out.append(dict(ev, sync_group=g, t_sim=ts, t_rel_go=None if ts is None else ts - t_go))
    return out


def trigger_lags(groups, fired, t_go):
    """{g: {tau_trigger_s, s_trigger_m, T_f, trigger_lag_s}}; trigger_lag_s = T_f - t_go - tau* (robot lateness at the trigger), None if never fired."""
    return {g: {"tau_trigger_s": v["tau_trigger_s"], "s_trigger_m": v["s_trigger_m"], "agents": v["agents"],
                "fired": g in fired, "T_f": fired.get(g, {}).get("T_f"),
                "trigger_lag_s": (fired[g]["T_f"] - t_go - v["tau_trigger_s"]) if g in fired else None} for g, v in groups.items()}


def state_runs(state, t, dt):
    """Contiguous runs of a state sequence: [(value, t0, t1)] with t1 = time of the last sample + dt."""
    out, i, n = [], 0, len(state)
    while i < n:
        j = i
        while j + 1 < n and state[j + 1] == state[i]:
            j += 1
        out.append((int(state[i]), float(t[i]), float(t[j] + dt)))
        i = j + 1
    return out


def pattern_vbv(state, t, dt, min_visible=0.3):
    """I4 pattern: a visible run (state 1) of >= min_visible s, directly followed by a blocked-in-view run (state 2), directly followed by a visible
    run of >= min_visible s (state 0 = not in view). Returns {found, blocked_s, t_block0, t_block1} for the first such pattern."""
    runs = state_runs(state, t, dt)
    for k in range(1, len(runs) - 1):
        (v0, a0, a1), (v1, b0, b1), (v2, c0, c1) = runs[k - 1], runs[k], runs[k + 1]
        if v1 == 2 and v0 == 1 and v2 == 1 and a1 - a0 >= min_visible - 1e-9 and c1 - c0 >= min_visible - 1e-9:
            return {"found": True, "blocked_s": b1 - b0, "t_block0": b0, "t_block1": b1}
    return {"found": False, "blocked_s": None, "t_block0": None, "t_block1": None}


def _crit(value, threshold, ok):
    return {"value": value, "threshold": threshold, "ok": ok}


def encounter_flags(interactions, mode, groups, of, fired, sim_events, t_go, ot, oxy, gt, vis_fn, cam, view_peak, dt=0.05):
    """(encounter_happened, detail): one entry per designed interaction (plan 6 table, tolerances D18).
    vis_fn(pid, tt) -> bool mask: agent in the camera view and not blocked (actual camera, labeler); cam = (cam_t, cam_xy, cam_yaw);
    view_peak = realised 1-s sustained in-view count; sim_events = convert_events output. A criterion whose designed value is missing in the scene is
    reported with ok None (skipped) and does not decide; the trigger criterion (progress mode) is required for every group of the interaction."""
    detail = {}
    t_end = float(ot[-1])
    tt = np.arange(t_go, t_end, dt)
    robot = np.stack([np.interp(tt, ot, oxy[:, 0]), np.interp(tt, ot, oxy[:, 1])], 1)

    def agent_xy(pid):
        t, xy = gt[pid]
        return np.stack([np.interp(tt, t, xy[:, 0]), np.interp(tt, t, xy[:, 1])], 1)
    for it in interactions or []:
        name, typ, ids = str(it.get("name", it.get("type"))), str(it["type"]), [int(i) for i in it["ids"]]
        crit = {}
        gs = sorted(set(of[i] for i in ids if i in of))
        if mode == "progress":
            crit["trigger_fired"] = _crit([g for g in gs if g not in fired], "none missing", bool(gs) and all(g in fired for g in gs))
        miss = [i for i in ids if i not in gt]
        if miss or len(tt) < 2:
            crit["gt_available"] = _crit(miss, "all core agents in the GT", False)
        elif typ in ("I1", "I5", "I10", "I10_headon", "I10_cross"):
            pid = ids[0]
            d = np.linalg.norm(agent_xy(pid) - robot, axis=1)
            k = int(np.argmin(d))
            vis = vis_fn(pid, tt)
            crit["in_view_before_pass_s"] = _crit(float(vis[:k + 1].sum() * dt), 1.0, bool(vis[:k + 1].sum() * dt >= 1.0))
            dd = it.get("designed_min_dist_m")
            crit["min_center_distance_m"] = _crit(float(d[k]), None if dd is None else float(dd) + 1.0, None if dd is None else bool(d[k] <= float(dd) + 1.0))
            if typ == "I5":
                evs = [e for e in sim_events if e.get("kind") in ("stop_start", "turn_back") and pid in e.get("ids", []) and e.get("t_sim") is not None]
                inview = [bool(vis[min(max(int(round((e["t_sim"] - t_go) / dt)), 0), len(tt) - 1)]) for e in evs]
                crit["stop_or_turn_back_in_view"] = _crit(inview, "any in view", bool(any(inview)) if evs else False)
        elif typ == "I2":
            a, b = ids[:2]
            dab = np.linalg.norm(agent_xy(a) - agent_xy(b), axis=1)
            k = int(np.argmin(dab))
            both = bool(vis_fn(a, tt)[k] and vis_fn(b, tt)[k])
            crit["both_in_view_at_crossing"] = _crit(float(tt[k] - t_go), "visible", both)
            cxy, cyaw = cam_pose_at(cam[0], cam[1], cam[2], tt[k:k + 1])
            pt = 0.5 * (agent_xy(a)[k] + agent_xy(b)[k])
            depth = float((pt - cxy[0]) @ np.array([math.cos(cyaw[0]), math.sin(cyaw[0])]))
            crit["crossing_axial_depth_m"] = _crit(depth, VIEW_MAX_DEPTH, bool(depth <= VIEW_MAX_DEPTH))
        elif typ == "I3":
            allv = np.all(np.stack([vis_fn(i, tt) for i in ids]), axis=0)
            crit["all_in_view_s"] = _crit(float(allv.sum() * dt), 1.0, bool(allv.sum() * dt >= 1.0))
        elif typ == "I4":
            pid = ids[0]
            vis = vis_fn(pid, tt)
            # blocked in view = in view but not visible: vis_fn is "in view and not blocked"; the blocked state is supplied by vis_fn(pid, tt, True)
            blk = vis_fn(pid, tt, True)
            state = np.where(vis, 1, np.where(blk, 2, 0))
            pat = pattern_vbv(state, tt, dt, 0.3)
            crit["visible_blocked_visible"] = _crit(pat["blocked_s"], 0.3, bool(pat["found"]))
            it_extra = {"occlusion_realised_s": pat["blocked_s"], "t_block_rel_go": None if not pat["found"] else pat["t_block0"] - t_go}
            detail[name] = {"extra": it_extra}
        elif typ == "I9":
            pid = ids[0]
            vis = vis_fn(pid, tt)
            jx = it.get("junction_xy")
            if not vis.any():
                crit["first_visible_within_5m_of_junction"] = _crit(None, 5.0, False)
            else:
                k = int(np.argmax(vis))
                dj = None if jx is None else float(np.linalg.norm(robot[k] - np.asarray(jx, float)))
                crit["first_visible_within_5m_of_junction"] = _crit(dj, 5.0, None if dj is None else bool(dj <= 5.0))
                dist = float(np.linalg.norm(agent_xy(pid)[k] - robot[k]))
                closing = float(-np.dot((agent_xy(pid)[min(k + 1, len(tt) - 1)] - agent_xy(pid)[k] - (robot[min(k + 1, len(tt) - 1)] - robot[k])) / dt,
                                        (agent_xy(pid)[k] - robot[k]) / max(dist, 1e-9)))
                detail.setdefault(name, {})["extra"] = {"emergence_distance_m": dist, "emergence_t_rel_go": float(tt[k] - t_go),
                                                        "ttc_at_emergence_s": (dist / closing) if closing > 0.05 else None}
        elif typ == "I6":
            lo = it.get("band_lo")
            crit["view_count_peak1s"] = _crit(int(view_peak), lo, None if lo is None else bool(view_peak >= lo))
        else:
            crit["known_type"] = _crit(typ, "I1|I2|I3|I4|I5|I6|I9|I10*", False)
        decided = [c["ok"] for c in crit.values() if c["ok"] is not None]
        e = detail.setdefault(name, {})
        e.update({"type": typ, "ids": ids, "sync_groups": gs, "criteria": crit, "ok": bool(decided) and all(decided),
                  "skipped": [k for k, c in crit.items() if c["ok"] is None]})
    happened = bool(detail) and all(v["ok"] for v in detail.values()) if detail else None
    return happened, detail



# ---- encounter flag from the GT frame values (2026-11-24, user decision): no scene metadata, no front end involved.
ENC_DIST_M = 2.0         # minimum horizontal robot-pedestrian CENTRE distance below which the episode counts as an encounter [m]. Provenance: approved pilot spec
                         # (.planning/2026-11-23-arena-difficulty/pilot_spec.md H3, coordinator 2026-11-24); replaces the first draft 1.2 m + r_robot + r_ped.
ENC_WINDOW_S = 5.0       # the pedestrian must have been in view in the window before its closest approach
ENC_MIN_VIEW_S = 1.0     # ... for at least this long
CAM_FWD_M = 0.18         # camera optical centre ahead of base_link (scot_disc.urdf.xacro cam_x): robot centre = camera.csv xy - CAM_FWD_M * heading
ENC_DEFINITION = ("True iff a GT agent has min horizontal centre distance to the robot over the episode < 2.0 m and was in the "
                  "camera view (fov_mask, not occluded) for >= 1.0 s within the 5.0 s up to its closest approach")


def make_vis_fn(lab):
    """vis_fn(pid, tt, want_blocked=False) from a labeler result: True where the agent is in the camera view (labeler fov_mask: axial depth +
    bearing) and not occluded (static polygon / another occluding agent); want_blocked=True returns in view AND occluded instead."""
    def vis_fn(pid, tq, want_blocked=False):
        m = np.zeros(len(tq), bool)
        for iv in lab.in_fov:
            if iv.ped_id == pid:
                m |= (tq >= iv.t0) & (tq < iv.t1)
        b = np.zeros(len(tq), bool)
        for iv in lab.occlusions:
            if iv.ped_id == pid:
                b |= (tq >= iv.t0) & (tq < iv.t1)
        return (m & b) if want_blocked else (m & ~b)
    return vis_fn


def encounter_from_frames(gt, ot, oxy, vis_fn, t_go, robot_r, ped_r, dt=0.05):
    """(encounter_happened, detail) from the recorded frames only. encounter_happened = True iff some GT agent p has
    (i) min over t >= t_go of the horizontal centre distance to the robot < ENC_DIST_M (2.0 m), and
    (ii) p in the camera view (vis_fn: in the field of view and not occluded) for >= 1.0 s within the 5.0 s up to and including the closest approach
         (window clipped at t_go).
    gt = {id: (t, xy)}, ot / oxy = robot centre track (robot_r, ped_r kept in the signature for callers; the 2.0 m rule does not use them). detail[id] = {min_dist_m, t_closest_rel_go, t_closest_sim, d_enc_m,
    in_view_s_pre, close_enough, in_view_ok, encounter}. None (not False) if there is no GT agent or the run has no frames after t_go."""
    t_end = float(ot[-1])
    tt = np.arange(t_go, t_end, dt)
    if len(tt) < 2 or not gt:
        return None, {}
    robot = np.stack([np.interp(tt, ot, oxy[:, 0]), np.interp(tt, ot, oxy[:, 1])], 1)
    detail = {}
    for pid in sorted(gt):
        t, xy = gt[pid]
        p = np.stack([np.interp(tt, t, xy[:, 0]), np.interp(tt, t, xy[:, 1])], 1)
        d = np.linalg.norm(p - robot, axis=1)
        k = int(np.argmin(d))
        lo = max(0, k - int(round(ENC_WINDOW_S / dt)))
        vis = vis_fn(pid, tt)
        in_view = float(vis[lo:k + 1].sum() * dt)
        d_enc = ENC_DIST_M
        close, seen = bool(d[k] < d_enc), bool(in_view >= ENC_MIN_VIEW_S - 1e-9)
        detail[int(pid)] = {"min_dist_m": float(d[k]), "t_closest_rel_go": float(tt[k] - t_go), "t_closest_sim": float(tt[k]), "d_enc_m": d_enc,
                            "in_view_s_pre": in_view, "close_enough": close, "in_view_ok": seen, "encounter": close and seen}
    return any(v["encounter"] for v in detail.values()), detail


def encounter_from_run_dir(R, scene_path=None):
    """Post-run entry: the encounter flag from csv/gt.csv, csv/camera_optical.csv (view), csv/camera.csv (robot), scene.yaml (occluders, radii,
    camera) and planning_metrics.json (t_go, robot_radius_m) of a run dir; no bag, no ROS. Writes encounter_happened / encounter_detail into
    planning_metrics.json and encounter.json (keeps the designed-interaction result as `encounter_designed`). Returns (happened, detail)."""
    csv_dir = os.path.join(R, "csv")
    scene_path = scene_path or os.path.join(R, "scene.yaml")
    scn = load_scenario(scene_path)
    raw = yaml.safe_load(open(scene_path))
    off = np.array((raw.get("arena", {}) or {}).get("offset", [0.0, 0.0]), float)
    pm_path = os.path.join(R, "planning_metrics.json")
    pm = json.load(open(pm_path))
    t_go, robot_r = float(pm["t_go"]), float(pm.get("robot_radius_m", scn.robot.radius))
    ped_r = {p.id: p.radius for p in scn.pedestrians}
    gt = {k: v for k, v in load_gt_csv(os.path.join(csv_dir, "gt.csv")).items() if k in ped_r}
    opt = os.path.join(csv_dir, "camera_optical.csv")
    cam_t, cam_xy, cam_yaw = load_camera_csv(opt if os.path.exists(opt) else os.path.join(csv_dir, "camera.csv"))
    fov = FovParams(scn.camera.h_fov_deg, scn.camera.min_depth, scn.camera.max_depth)
    occ = [(o.id, np.array(o.polygon, float) + off) for o in scn.occluders]
    ot, oc_xy, oc_yaw = load_camera_csv(os.path.join(csv_dir, "camera.csv"))
    oxy = oc_xy - CAM_FWD_M * np.stack([np.cos(oc_yaw), np.sin(oc_yaw)], 1)
    lab = label_run(gt, cam_t, cam_xy, cam_yaw, occ, fov, ped_r, robot_pose=(ot, oxy), occluding_ids=occluding_ids(scn))
    happened, detail = encounter_from_frames(gt, ot, oxy, make_vis_fn(lab), t_go, robot_r, ped_r)
    pm["encounter_happened"], pm["encounter_detail"] = happened, detail
    json.dump(jsonable(pm), open(pm_path, "w"), indent=1)
    ep = os.path.join(R, "encounter.json")
    old = json.load(open(ep)) if os.path.exists(ep) else {}
    json.dump(jsonable({"encounter_happened": happened, "encounter_designed": old.get("encounter_designed", old.get("encounter_happened")),
                        "start_mode": old.get("start_mode"), "definition": ENC_DEFINITION, "detail": detail,
                        "designed_detail": old.get("designed_detail", old.get("detail", {}))}), open(ep, "w"), indent=1)
    return happened, detail


def lethal_xy(data, width, origin_xy, res):
    """World xy of the occupied cells (value > 0: the static costmap has only FREE 0 / LETHAL 254 -> 100) of a row-major OccupancyGrid."""
    idx = np.nonzero(np.asarray(data) > 0)[0]
    r, c = np.divmod(idx, width)
    return np.stack([origin_xy[0] + (c + 0.5) * res, origin_xy[1] + (r + 0.5) * res], 1)


def static_detection_by_class(entries, off, grids, cam_t, cam_xy, cam_yaw, occ_polys, fov, t_go):
    """Per height class: over the 3 Hz costmap frames after GO, the frames in which an object is in view (centre in the view wedge `fov`, not behind an
    occluder polygon other than its own id) and the frames among them in which >= 1 lethal cell lies in its footprint (polygon distance <= the cell
    size). grids = [(stamp, lethal_xy (n,2), res)]. Own metric. Returns {cls: {n_obj, n_frames_in_view, n_detected, rate}} and per object."""
    from scot_bench import geometry as geo
    from scot_bench.labeler import fov_mask
    from scot_bench.static_layout import entry_polygon
    polys = {e["id"]: entry_polygon(e, off) for e in entries}
    cls_of = {e["id"]: e["cls"] for e in entries}
    cen = {i: p.mean(0) for i, p in polys.items()}
    per = {i: [0, 0] for i in polys}
    for stamp, xy, res in grids:
        if stamp < t_go:
            continue
        cxy, cyaw = cam_pose_at(cam_t, cam_xy, cam_yaw, np.array([stamp]))
        for i, p in polys.items():
            if not fov_mask(cxy[0], cyaw[0], cen[i], fov):
                continue
            blocked = any(geo.segments_hit_polygon(cxy, cen[i][None, :], q)[0] for oid, q in occ_polys if oid != i)
            if blocked:
                continue
            per[i][0] += 1
            lo, hi = p.min(0) - res, p.max(0) + res
            sel = xy[(xy[:, 0] >= lo[0]) & (xy[:, 0] <= hi[0]) & (xy[:, 1] >= lo[1]) & (xy[:, 1] <= hi[1])] if len(xy) else xy
            per[i][1] += int(len(sel) > 0 and bool((geo.points_polygon_distance(sel, p) <= res).any()))
    out = {}
    for c in sorted(set(cls_of.values())):
        ids = [i for i in polys if cls_of[i] == c]
        nf, nd = sum(per[i][0] for i in ids), sum(per[i][1] for i in ids)
        out[c] = {"n_obj": len(ids), "n_frames_in_view": nf, "n_detected": nd, "rate": (nd / nf) if nf else None}
    return out, {i: {"cls": cls_of[i], "frames_in_view": v[0], "detected": v[1]} for i, v in per.items()}


def difficulty_block(scene_path, scn, off, gt, t_go, start_xy, goal_xy, omap, polys, robot_r, ped_r, csv_dir, odom_t, odom_xy,
                     t_max=12.0, d_sample=0.5):
    """Dynamic-scene difficulty of this run (survivability, Shi/Chen et al. IROS 2024, arXiv 2404.14848 Eq. 6, with our static-free-space and
    operating-region extensions, see scot_bench/survivability.py) + our association-difficulty measures.  Post-run S uses the recorded GT with
    the time origin at t_go; pre-run S (scenario script, same cells) is reported next to it as a consistency check.  Never raises: errors
    are returned in the dict (key 'error')."""
    from scot_bench import survivability as sv
    from scot_bench.difficulty import association_difficulty
    out = {}
    try:
        clear = sv.static_clearance_fn(omap, [p for _, p in polys])
        post = sv.score_run(gt, ped_r, start_xy, goal_xy, t_go, clear, robot_r, t_max, d_sample, None,
                            getattr(omap, "dir", None) and os.path.basename(os.path.dirname(os.path.normpath(omap.dir))) or None,
                            with_sensitivity=True)
        out.update(post.to_dict())
        try:
            pre = sv.score_scenario(scene_path, occ_map=omap, robot_radius=robot_r, t_max=t_max, d_sample=d_sample)
            out["pre_run_S"] = pre.S; out["pre_run_n_cells"] = pre.n_cells
            out["pre_minus_post_S"] = pre.S - post.S
        except Exception as e:
            out["pre_run_error"] = repr(e)
    except Exception:
        import traceback
        out["error"] = traceback.format_exc()
        return out
    try:   # association difficulty from the labelled run (labels recomputed here; same inputs as the tracking block)
        opt = os.path.join(csv_dir, "camera_optical.csv")
        ct, cxy, cyaw = load_camera_csv(opt if os.path.exists(opt) else os.path.join(csv_dir, "camera.csv"))
        fov = FovParams(scn.camera.h_fov_deg, scn.camera.min_depth, scn.camera.max_depth)
        occ = [(o.id, np.array(o.polygon, float) + off) for o in scn.occluders]
        lab = label_run(gt, ct, cxy, cyaw, occ, fov, ped_r, robot_pose=(odom_t, odom_xy), occluding_ids=occluding_ids(scn))
        ev = [e for e in lab.events if e.t >= t_go]
        lab.events = ev
        out["association"] = association_difficulty(lab, duration=float(odom_t[-1] - t_go))
    except Exception:
        import traceback
        out["association_error"] = traceback.format_exc()
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--scene", required=True)
    ap.add_argument("--goal-tol", type=float, default=0.6)
    ap.add_argument("--goal-settle", type=float, default=1.0, help="s the run continues after the first goal entry (as arena_wait.py)")
    ap.add_argument("--sigma-a", type=float, default=0.15)
    ap.add_argument("--eps", type=float, default=0.05)
    ap.add_argument("--export-level", default="")
    ap.add_argument("--vref", type=float, default=None, help="planner reference velocity of this run [m/s]")
    ap.add_argument("--vref-source", default="", help="override|yaml")
    ap.add_argument("--robot-radius", type=float, default=None,
                    help="robot disc radius [m] = planner settings.yaml robot_radius (arena_scot_run.sh passes it); default: the scene yaml robot.radius")
    ap.add_argument("--planner-obstacle-radius", type=float, default=None,
                    help="settings.yaml obstacle_radius [m]: the radius the planner uses only for an exported obstacle WITHOUT its own radius (<= 0); "
                         "adds the fixed-config-radius planner-view clearance min_clearance_ped_planner_view_cfg_m")
    ap.add_argument("--planner-margin-delta", type=float, default=0.0,
                    help="stage margin delta [m] scot_to_tmpc.py adds to every exported obstacle radius (scot_bridge.chord_margin); arena_scot_run.sh passes it. "
                         "Planner view = scene pedestrian radius + delta (the radius of the exported obstacle) wherever no exported obstacle matches")
    ap.add_argument("--map", default="", help="Arena map name (or dir): its non-free cells enter the static clearance")
    ap.add_argument("--maps-root", default="/ws/src/arena/simulation-setup/worlds")
    ap.add_argument("--frontend", default="scot", help="perception front end of the run (scot|gt|dodt|fapp); non-SCOT front ends publish "
                    "umap/ScotTrackArray on /frontend/tracks and there is no /scot/tracks")
    ap.add_argument("--tracks-topic", default="", help="default: /scot/tracks for --frontend scot, else /frontend/tracks")
    ap.add_argument("--camera-frame", default="scot_disc/rgbd_camera_link")
    ap.add_argument("--world-frame", default="odom")
    ap.add_argument("--camera-info-topic", default="/scot_disc/rgbd/depth/camera_info")
    ap.add_argument("--encounter-only", action="store_true",
                    help="post-run, no bag / ROS: recompute encounter_happened / encounter_detail from the run dir's csv/ + planning_metrics.json (+ --scene) and exit")
    a = ap.parse_args()
    if a.encounter_only:
        h, det = encounter_from_run_dir(a.run_dir, a.scene)
        print(json.dumps({"encounter_happened": h, "detail": jsonable(det)}, indent=1))
        return 0
    tracks_topic = a.tracks_topic or ("/scot/tracks" if a.frontend == "scot" else "/frontend/tracks")
    R = a.run_dir
    bag_path = os.path.join(R, "raw.bag")
    scn = load_scenario(a.scene)
    raw = yaml.safe_load(open(a.scene))
    arena = raw.get("arena", {}) or {}
    off = np.array(arena.get("offset", [0.0, 0.0]), float)
    robot_r = float(a.robot_radius) if a.robot_radius is not None else float(scn.robot.radius)   # ONE robot radius (planner settings.yaml)
    scn.robot.radius = robot_r
    ped_r = {p.id: p.radius for p in scn.pedestrians}
    ped_ids = sorted(ped_r)
    goal_xy = np.array(scn.robot.goal[:2]) + off

    # ---- csv export (scot_bench)
    csv_dir = os.path.join(R, "csv")
    if not os.path.isdir(csv_dir):
        subprocess.run([sys.executable, os.path.join(os.environ.get("SCOT_BENCH_SCRIPTS", "/scot_ws/src/scot_bench/scripts"), "bag_to_csv.py"),
                        bag_path, "--out-dir", csv_dir, "--world-frame", a.world_frame,
                        "--camera-frame", a.camera_frame, "--camera-info-topic", a.camera_info_topic,
                        "--tracks-topic", tracks_topic],
                       check=True)

    d, models, (b0, b1) = read_bag(bag_path, tracks_topic)
    reasons = []
    if not d["goal"]:
        reasons.append("no-goal-msg")
    t_go = d["goal"][0][0] if d["goal"] else (d["odom"][0][0] if d["odom"] else b0)
    odom = np.array([o for o in d["odom"] if o[0] >= t_go - 1e-6]).reshape(-1, 5)
    pm = {"scene_id": scn.scenario_id, "export_level": a.export_level, "t_go": t_go, "bag_start": b0, "bag_end": b1,
          "sim_run_duration_s": float(odom[-1, 0] - t_go) if len(odom) else 0.0,
          "reference_velocity": a.vref, "reference_velocity_source": a.vref_source,
          "frontend": a.frontend, "tracks_topic": tracks_topic}   # scot_tracks_* keys below count tracks_topic (the front end's own output)
    if len(odom) < 2:
        pm.update(valid=False, invalid_reasons=reasons + ["no-odom"])
        json.dump(jsonable(pm), open(os.path.join(R, "planning_metrics.json"), "w"), indent=1)
        print("no odometry"); return 1
    ot, oxy = odom[:, 0], odom[:, 1:3]
    step = np.linalg.norm(np.diff(oxy, axis=0), axis=1)
    pm["path_length_m"] = float(step.sum())
    pm["start_xy"] = oxy[0].tolist(); pm["end_xy"] = oxy[-1].tolist()
    dg = np.linalg.norm(oxy - goal_xy, axis=1)
    pm["final_goal_distance_m"] = float(dg[-1]); pm["goal_xy"] = goal_xy.tolist()
    # goal rule: reached = within goal_tol at ANY time (min distance); the run ends goal_settle s after the first entry
    reached = np.nonzero(dg <= a.goal_tol)[0]
    pm["goal_tol_m"] = a.goal_tol; pm["goal_settle_s"] = a.goal_settle
    pm["min_goal_distance_m"] = float(dg.min())
    pm["goal_success"] = int(len(reached) > 0)
    pm["t_goal_reached_s"] = float(ot[reached[0]] - t_go) if len(reached) else None
    pm["time_to_goal_s"] = pm["t_goal_reached_s"]      # legacy name (v1 metrics / vref_table)
    pm["t_after_goal_s"] = float(ot[-1] - ot[reached[0]]) if len(reached) else None   # recorded settle (>= goal_settle if the run was not cut short)
    pm["mean_speed_mps"] = float(pm["path_length_m"] / max(ot[-1] - ot[0], 1e-6))
    pm["max_speed_mps"] = float(np.abs(odom[:, 4]).max())
    # ---- cruise speed and start-up lag (scene timing: t_cross = t_lag + (|y0| - d_pre) / vref)
    cum = np.concatenate([[0.0], np.cumsum(step)])
    vlin = np.abs(odom[:, 4])
    mv = vlin > 0.2
    pm["cruise_speed_mps"] = float(vlin[mv].mean()) if mv.any() else 0.0           # mean of |v| while moving (> 0.2 m/s)
    pm["cruise_speed_p90_mps"] = float(np.percentile(vlin[mv], 90)) if mv.any() else 0.0
    mf = np.nonzero(cum > 0.05)[0]
    pm["t_first_move_s"] = float(ot[mf[0]] - t_go) if len(mf) else None
    seg = (cum >= 2.0) & (cum <= 5.0)                                               # before the crossing region, ramp finished
    if seg.sum() >= 5:
        vc, c0 = np.polyfit(ot[seg] - t_go, cum[seg], 1)                            # s = vc * (t - t_lag)
        pm["fit_speed_mps"] = float(vc); pm["t_lag_s"] = float(-c0 / vc) if vc > 1e-3 else None
    else:
        pm["fit_speed_mps"] = None; pm["t_lag_s"] = None
    # ---- clearance vs GT pedestrians (commanded GT on /pedsim_simulator/simulated_agents) and static boxes
    gt = load_gt_csv(os.path.join(csv_dir, "gt.csv"))
    gt = {k: v for k, v in gt.items() if k in ped_r}
    for pid in ped_ids:
        if pid not in gt:
            reasons.append("no-gt-for-ped-%d" % pid)
    clear, ped_min = {}, {}
    for pid, (gt_t, gt_xy) in gt.items():
        px = np.interp(ot, gt_t, gt_xy[:, 0]); py = np.interp(ot, gt_t, gt_xy[:, 1])
        dist = np.hypot(oxy[:, 0] - px, oxy[:, 1] - py)
        clear[pid] = dist - robot_r - ped_r[pid]
        ped_min[pid] = float(dist.min())
    allc = np.min(np.stack(list(clear.values())), axis=0) if clear else np.full(len(ot), np.inf)
    pm["min_clearance_ped_m"] = float(allc.min()) if clear else None
    # collision = centre distance < robot_r + GT pedestrian radius (0.25 + 0.25 = 0.5 m for scot_disc, physical sizes). The planner itself keeps
    # robot_r + (radius of the exported obstacle) = robot_r + scene pedestrian radius + delta at its stage nodes (delta = stage margin added by
    # scot_to_tmpc.py, about 0.09 m, so 0.59 m for a person; before 2026-11-24 delta was 0 and the planner kept exactly the 0.5 m of the collision
    # criterion). Its own view of the same trajectory, first with that radius for every agent; the per-obstacle refinement follows below:
    delta = float(a.planner_margin_delta)
    pm["planner_margin_delta_m"] = delta
    if ped_min:
        pm["min_clearance_ped_planner_view_m"] = float(min(v - robot_r - ped_r[pid] - delta for pid, v in ped_min.items()))
    if a.planner_obstacle_radius is not None and ped_min:
        pm["planner_obstacle_radius_m"] = float(a.planner_obstacle_radius)
        pm["min_clearance_ped_planner_view_cfg_m"] = float(min(v - robot_r - a.planner_obstacle_radius for v in ped_min.values()))   # fixed config radius, no delta
    pm["min_center_distance_ped_m"] = min(ped_min.values()) if ped_min else None
    # planner view with the PER-OBSTACLE radius (2026-11-21): for each GT agent the radius of the exported obstacle that matches it
    # (nearest to the agent's GT position within 0.5 m, on every /doa_obstacles_tmpc message after GO; <= 0 = config radius, which only an old
    # publisher produces); between matches the last matched radius is held for 0.3 s. Where an agent is not in the input (left the field of
    # view, not exported) the planner has no constraint for it; the view then uses the scene radius + delta, the radius the planner would give it
    # (2026-11-24; before it fell back to the config 0.3 m, which is not the radius of any exported pedestrian). min_clearance_ped_planner_view_m
    # becomes this value; the fixed-config-radius value is min_clearance_ped_planner_view_cfg_m (above).
    if clear:
        r_cfg = float(a.planner_obstacle_radius) if a.planner_obstacle_radius is not None else 0.3
        kind_pid = {p.id: p.kind for p in scn.pedestrians}
        ob_a = np.array(d["obs_rows"], dtype=float).reshape(-1, 4)
        ob_r = np.array(d["obs_rad"], dtype=float).reshape(-1)
        ob_r = np.where(np.isfinite(ob_r) & (ob_r > 0), ob_r, r_cfg)   # exported without a radius (old publisher): the planner's config radius
        keep = ob_a[:, 0] >= t_go - 1e-6
        ob_a, ob_r = ob_a[keep], ob_r[keep]
        by_kind, view = {}, []
        for pid, (gt_t, gt_xy) in gt.items():
            r_scene = ped_r[pid] + delta
            r_t = np.full(len(ot), r_scene)
            if len(ob_a):
                tt = np.unique(ob_a[:, 0])
                gx, gy = np.interp(tt, gt_t, gt_xy[:, 0]), np.interp(tt, gt_t, gt_xy[:, 1])
                m_t, m_r = [], []
                for k, t0 in enumerate(tt):
                    sel = np.nonzero(ob_a[:, 0] == t0)[0]
                    dd = np.hypot(ob_a[sel, 2] - gx[k], ob_a[sel, 3] - gy[k])
                    j = int(np.argmin(dd))
                    if dd[j] <= 0.5:
                        m_t.append(t0); m_r.append(ob_r[sel[j]])
                if m_t:
                    m_t, m_r = np.array(m_t), np.array(m_r)
                    idx = np.searchsorted(m_t, ot, side="right") - 1
                    ok = (idx >= 0) & (ot - m_t[np.clip(idx, 0, None)] <= 0.3)
                    r_t = np.where(ok, m_r[np.clip(idx, 0, None)], r_scene)
                    by_kind.setdefault(kind_pid.get(pid, "person"), []).extend(m_r.tolist())
            px, py = np.interp(ot, gt_t, gt_xy[:, 0]), np.interp(ot, gt_t, gt_xy[:, 1])
            view.append(float((np.hypot(oxy[:, 0] - px, oxy[:, 1] - py) - robot_r - r_t).min()))
        pm["min_clearance_ped_planner_view_m"] = float(min(view)) if view else None
        pm["planner_radius_by_kind"] = {k: {"n": len(v), "median": float(np.median(v)), "p5": float(np.percentile(v, 5)),
                                            "p95": float(np.percentile(v, 95))} for k, v in sorted(by_kind.items())}
    pm["collision_events_ped"] = sum(episodes_below(ot, c, 0.0) for c in clear.values())
    # per-kind split (scripted non-human agents); the keys above count ALL scripted agents. Clearance uses each agent's own radius (clear[pid] above)
    kind_of = {p.id: p.kind for p in scn.pedestrians}
    pm["agent_kind"] = {str(k): v for k, v in sorted(kind_of.items())}
    pm["collision_events_by_kind"] = {k: sum(episodes_below(ot, clear[i], 0.0) for i in clear if kind_of[i] == k) for k in sorted(set(kind_of.values()))}
    pm["min_clearance_by_kind_m"] = {k: (float(min(clear[i].min() for i in clear if kind_of[i] == k)) if any(kind_of[i] == k for i in clear) else None)
                                     for k in sorted(set(kind_of.values()))}
    # attribution (2026-11-08, scot_bench.collision_attribution): robot at rest at the contact (|v| < measured odometry noise, commanded zero) =
    # pedestrian-induced, every other contact = robot-moving; total = collision_events_ped; static collisions are counted below, unchanged
    from scot_bench.collision_attribution import attribute_collisions
    att = attribute_collisions(ot, oxy, gt, ped_r, robot_r, ov=odom[:, 4], cmd=np.array(d["cmd"]).reshape(-1, 3) if d["cmd"] else None)
    pm.update(collisions_ped_induced=att["collisions_ped_induced"], collisions_robot_moving=att["collisions_robot_moving"],
              collision_events_ped_detail=att["collision_events_ped_detail"], collision_v_rest_mps=att["v_rest_mps"], collision_cmd_available=att["cmd_available"])
    assert att["collisions_ped_total"] == pm["collision_events_ped"], "collision attribution disagrees with collision_events_ped"
    polys = [(o.id, np.array(o.polygon, float) + off) for o in scn.occluders]
    from scot_bench.static_layout import clutter_entries, clutter_polygons      # list form + dict form (box / cylinder)
    clutter_ents = clutter_entries(arena)
    polys.extend(clutter_polygons(arena, off))
    # ONE static clearance: robot disc to (map non-free cells U GT footprints of our occluders/clutter), see map_check.static_clearance
    omap = None
    if a.map:
        try:
            import map_check
            omap = map_check.load(a.map, a.maps_root)
        except Exception as e:                                    # fail loudly in the output, do not silently fall back
            pm["static_clearance_map_error"] = repr(e); reasons.append("static-map-unavailable")
    if omap is not None or polys:
        import map_check
        sd, per_src = map_check.static_clearance(omap, oxy, polys, robot_r)
        pm["min_clearance_static_m"] = float(sd.min()); pm["collision_events_static"] = episodes_below(ot, sd, 0.0)
        pm["static_clearance_sources_min_m"] = per_src
        pm["static_clearance_map"] = a.map if omap is not None else None
        pm["static_clearance_frac_below_0p3_m"] = float((sd < 0.3).mean())   # share of the path closer than 0.3 m (hugging walls)
    else:
        pm["min_clearance_static_m"] = None; pm["collision_events_static"] = 0; pm["static_clearance_map"] = None
    if clutter_ents:      # per height class (low/mid/tall/pole), same disc-vs-footprint rule as above
        pm.update(static_class_metrics(ot, oxy, clutter_ents, off, robot_r))
    pm["min_clearance_m"] = float(min(pm["min_clearance_ped_m"] if pm["min_clearance_ped_m"] is not None else 1e9,
                                      pm["min_clearance_static_m"] if pm["min_clearance_static_m"] is not None else 1e9))
    pm["collision_events"] = pm["collision_events_ped"] + pm["collision_events_static"]
    pm["robot_radius_m"] = robot_r; pm["ped_radius_m"] = ped_r
    # ---- perception / planner counts (after go)
    def after(rows): return [r for r in rows if r[0] >= t_go - 1e-6]
    tr, bx, ob, st = after(d["tracks"]), after(d["boxes"]), after(d["obs"]), after(d["status"])
    T = max(ot[-1] - t_go, 1e-6)
    pm["scot_tracks_msgs"] = len(tr); pm["scot_tracks_nonempty_msgs"] = int(sum(1 for r in tr if r[1] > 0))
    pm["scot_tracks_rate_hz"] = len(tr) / T
    pm["umap_boxes_msgs"] = len(bx); pm["umap_boxes_rate_hz"] = len(bx) / T
    pm["umap_boxes_nonempty_msgs"] = int(sum(1 for r in bx if r[1] > 0))
    pm["planner_obstacle_msgs"] = len(ob); pm["planner_obstacle_nonempty_msgs"] = int(sum(1 for r in ob if r[1] > 0))
    pm["rematch_msgs"] = pm["scot_tracks_nonempty_msgs"]    # scot_v2 equivalent of the v1 metric (check_runs.py)
    pm["mpc_status_msgs"] = len(st); pm["mpc_success_frac"] = float(np.mean([r[1] for r in st])) if st else None
    # solver exit code histogram (after GO): {exit_flag: {"n", "text"}}; {} when the bag carries none (old planner binary)
    ex = {}
    for r in st:
        if r[3] is not None:
            e = ex.setdefault(str(int(r[3])), {"n": 0, "text": r[4]}); e["n"] += 1
    pm["mpc_exit_flag_hist"] = ex
    # per parallel solver exit codes after GO: {code: n} over all (cycle, solver) pairs that ran (-1 = not run is not counted), and the selection
    sx, nb, bc = {}, [], {}
    for r in st:
        for c in r[8]:
            if int(c) != -1:
                sx[str(int(c))] = sx.get(str(int(c)), 0) + 1
        if r[5] is not None and int(r[5]) >= 0:
            nb.append(int(r[5]))
        if r[7] is not None and int(r[7]) >= 0:
            bc[str(int(r[7]))] = bc.get(str(int(r[7])), 0) + 1
    pm["mpc_solver_exit_hist"] = sx                       # {} for an old binary
    pm["mpc_n_guidance_mean"] = float(np.mean(nb)) if nb else None
    pm["mpc_best_class_hist"] = bc
    # csv/mpc_status.csv: every /mpc/status message of the bag (also before GO), one row per solve
    os.makedirs(csv_dir, exist_ok=True)
    with open(os.path.join(csv_dir, "mpc_status.csv"), "w") as f:
        # last six columns (T-MPC, empty for old bags): n_guidance = topology classes found, best_solver / best_class = the solution used
        # (class 2*n_paths = the unguided T-MPC++ solver), solver_* = ';'-separated per parallel solver (guided 0..n_paths-1, unguided last; exit -1 = not run)
        f.write("t_rel_go,success,solve_ms,exit_flag,exit_text,n_guidance,best_solver,best_class,solver_exit,solver_class,solver_obj\n")
        f.writelines("%.3f,%d,%.2f,%s,%s,%s,%s,%s,%s,%s,%s\n" % (
            r[0] - t_go, r[1], r[2], "" if r[3] is None else int(r[3]), (r[4] or "").replace(",", ";"),
            "" if r[5] is None else int(r[5]), "" if r[6] is None else int(r[6]), "" if r[7] is None else int(r[7]),
            ";".join(str(int(x)) for x in r[8]), ";".join(str(int(x)) for x in r[9]), ";".join("%.4g" % x for x in r[10]))
            for r in d["status"])
    pm["mpc_solve_time_mean_ms"] = float(np.mean([r[2] for r in st])) if st else None
    pm["mpc_solve_time_max_ms"] = float(np.max([r[2] for r in st])) if st else None
    pm["scot_tracker_ms_mean"] = float(np.mean([r[1] for r in after(d["ms"])])) if d["ms"] else None
    stop = after(d["stop"]); pm["safety_gate_closed_msgs"] = int(sum(1 for r in stop if r[1])); pm["safety_gate_msgs"] = len(stop)
    # static channel (perception costmap -> decomp half-spaces); all arrays after GO
    fl = np.array([r for r in d["filt"] if r[0] >= t_go - 1e-6]).reshape(-1, 6)
    dc = np.array([r for r in d["decomp"] if r[0] >= t_go - 1e-6]).reshape(-1, 6)
    cm = np.array([r for r in d["costmap"] if r[0] >= t_go - 1e-6]).reshape(-1, 4)
    pm["static_channel"] = {
        "filter_frames": int(len(fl)),
        "filter_points_in_mean": float(fl[:, 2].mean()) if len(fl) else None,
        "filter_points_removed_mean": float(fl[:, 3].mean()) if len(fl) else None,
        "filter_removed_frames": int((fl[:, 3] > 0).sum()) if len(fl) else 0,
        "filter_proc_ms_mean": float(fl[:, 5].mean()) if len(fl) else None,
        "filter_proc_ms_max": float(fl[:, 5].max()) if len(fl) else None,
        "filter_latency_sim_s_mean": float((fl[:, 1] - fl[:, 0]).mean()) if len(fl) else None,     # image stamp -> filtered cloud published
        "costmap_age_at_solve_s_mean": float(cm[:, 1].mean()) if len(cm) else None,                # now - costmap publication stamp, at each planner loop
        "costmap_age_at_solve_s_max": float(cm[:, 1].max()) if len(cm) else None,
        "costmap_receive_delay_s_mean": float(cm[:, 2].mean()) if len(cm) else None,
        "costmap_lethal_cells_mean": float(cm[:, 3].mean()) if len(cm) else None,
        "decomp_updates": int(len(dc)),
        "decomp_rows_used_max": int(dc[:, 2].max()) if len(dc) else None,
        "decomp_rows_used_mean": float(dc[:, 2].mean()) if len(dc) else None,
        "decomp_rows_available_max": int(dc[:, 3].max()) if len(dc) else None,
        "decomp_truncated_updates": int((dc[:, 5] > 0).sum()) if len(dc) else None,
        "decomp_occupied_cells_mean": float(dc[:, 1].mean()) if len(dc) else None,
        "decomp_update_ms_mean": float(dc[:, 4].mean()) if len(dc) else None,
        "decomp_update_ms_max": float(dc[:, 4].max()) if len(dc) else None,
        "costmap_lethal_cells_max": float(cm[:, 3].max()) if len(cm) else None,
    }
    # reference path: straight line or the global planner's path (arena_scot_run.sh --ref-path); counters = last /scot_arena/global_path_stats message
    try:
        pm["ref_path"] = open(os.path.join(a.run_dir, "ref_path.txt")).read().strip()
    except OSError:
        pm["ref_path"] = "straight"     # runs before 2026-11-21 had only the straight line
    gp = d["gpath"][-1] if d["gpath"] else None
    pm["global_path_calls"] = int(gp[1]) if gp else None
    pm["global_path_failures"] = int(gp[3]) if gp else None
    pm["global_path_replans"] = int(gp[5]) if gp else None           # new valid plans published after the first valid one
    pm["global_path_length_m"] = float(gp[6]) if gp else None        # held path up to the goal (extension excluded) at the end of the run
    pm["global_path_straight_fallback"] = bool(gp[8]) if gp else None  # still the straight fallback at the end (no valid plan ever)
    pm["global_path_plan_ms_max"] = float(gp[9]) if gp else None
    gx = gp if gp and len(gp) >= 22 else None      # extended stats (2026-11-22): obstacle-layer clears, side flips, bend and its cause (arena_global_path.py docstring)
    pm["global_path_clears"] = int(gx[10]) if gx else None
    pm["global_path_clear_failures"] = int(gx[11]) if gx else None
    pm["global_path_clear_timeouts"] = int(gx[12]) if gx else None
    pm["global_path_side_flips"] = int(gx[13]) if gx else None       # published plans: new side of the straight start-goal line (|lateral extreme| >= 0.3 m), opposite to the last side
    pm["global_path_side_flips_raw"] = int(gx[14]) if gx else None   # same over every valid plan, published or held back
    pm["global_path_max_lat_dev_m"] = float(gx[15]) if gx else None  # max |lateral offset| from the straight start-goal line over the published plans
    pm["global_path_bent_plans"] = int(gx[16]) if gx else None       # published plans with |lateral extreme| >= 0.3 m
    pm["global_path_bent_cause"] = {"static": int(gx[17]), "ped": int(gx[18]), "other": int(gx[19]), "none": int(gx[20])} if gx else None
    pm["global_path_max_lat_dev_raw_m"] = float(gx[21]) if gx else None   # same over every valid plan
    # tracks exported / dropped by the slot budget, tentatives among the exported rows
    trr = [r for r in d["track_rows"] if r[0] >= t_go - 1e-6]
    pm["scot_track_rows"] = len(trr); pm["scot_track_rows_tentative"] = int(sum(1 for r in trr if r[2] == STATUS_TENTATIVE))
    dr = after(d["dropped"])
    pm["export_dropped_msgs"] = int(sum(1 for r in dr if r[1] > 0)); pm["export_dropped_max"] = int(max([r[1] for r in dr], default=0))
    pm["export_dropped_total_msgs"] = len(dr)    # messages observed after GO: export_dropped_msgs / this = how often the slot rule acted
    try:
        pm["selection"] = open(os.path.join(a.run_dir, "selection.txt")).read().strip()
    except OSError:
        pm["selection"] = None
    # appearance worker: requests / results / validity / latency; readiness times from the harness gate (perception_ready.txt)
    rq, rs = after(d["app_req"]), after(d["app_res"])
    pm["appearance_request_msgs"] = len(rq); pm["appearance_request_crops"] = int(sum(r[1] for r in rq))
    pm["appearance_result_msgs"] = len(rs); pm["appearance_result_crops"] = int(sum(r[1] for r in rs))
    pm["appearance_result_valid_frac"] = float(sum(r[2] for r in rs) / max(sum(r[1] for r in rs), 1)) if rs else None
    pm["appearance_result_latency_sim_s_mean"] = float(np.mean([r[3] for r in rs])) if rs else None
    pm["appearance_result_latency_sim_s_max"] = float(np.max([r[3] for r in rs])) if rs else None
    st_ = after(d["app_stats"])
    if st_:   # fields: STATS_FIELDS of appearance_worker.py (index 0 = bag time): clip_ms [3], dropped_total [7], no_rgb [8], no_depth [9]
        pm["appearance_clip_ms_mean"] = float(np.mean([r[3] for r in st_])); pm["appearance_dropped_requests"] = int(st_[-1][7])
        pm["appearance_no_rgb"] = int(st_[-1][8]); pm["appearance_no_depth"] = int(st_[-1][9])
    pm["appearance_ready_in_bag"] = bool(d["app_ready"] and d["app_ready"][-1][1])
    try:
        for line in open(os.path.join(R, "perception_ready.txt")):
            if line.startswith("ready "):
                kv = dict(x.split("=") for x in line.split()[1:])
                pm["perception_ok_wall_s"] = float(kv["perception_ok"])
                pm["appearance_ready_wall_s"] = None if kv["appearance_ready"] == "disabled" else float(kv["appearance_ready"])
    except OSError:
        pass
    raw_cmd = np.array(after(d["cmd_raw"])).reshape(-1, 3); cmd = np.array(after(d["cmd"])).reshape(-1, 3)
    pm["cmd_raw_mean_v"] = float(raw_cmd[:, 1].mean()) if len(raw_cmd) else None
    pm["cmd_gated_mean_v"] = float(cmd[:, 1].mean()) if len(cmd) else None
    pm["cmd_gated_max_v"] = float(np.abs(cmd[:, 1]).max()) if len(cmd) else None
    # ---- validity
    if pm["path_length_m"] <= 0.5: reasons.append("static")
    if pm["scot_tracks_nonempty_msgs"] == 0: reasons.append("no-scot-tracks" if a.frontend == "scot" else "no-frontend-tracks")
    if pm["planner_obstacle_nonempty_msgs"] == 0: reasons.append("no-planner-obs")
    pm["valid"] = not reasons
    pm["invalid_reasons"] = reasons

    # ---- tracking evaluation on the visible GT
    tm = {}
    lab = cam_pose = None
    try:
        # Sensing range = axial depth z measured from the DEPTH CAMERA (optical frame origin, heading of the optical axis):
        # camera_optical.csv (detection stamps) when present, else the base_link pose of camera.csv (0.18 m behind the camera).
        opt_csv = os.path.join(csv_dir, "camera_optical.csv")
        if os.path.exists(opt_csv):
            cam_t, cam_xy, cam_yaw = load_camera_csv(opt_csv)
        else:
            cam_t, cam_xy, cam_yaw = load_camera_csv(os.path.join(csv_dir, "camera.csv"))
        fov = FovParams(scn.camera.h_fov_deg, scn.camera.min_depth, scn.camera.max_depth)
        occ = [(o.id, np.array(o.polygon, float) + off) for o in scn.occluders]
        lab = label_run(gt, cam_t, cam_xy, cam_yaw, occ, fov, ped_r,
                        robot_pose=(ot, oxy), occluding_ids=occluding_ids(scn))
        tm["labels"] = labels_to_dict(lab)
        cam_pose = (cam_t, cam_xy, cam_yaw)
        def covered(ivs, pid, tt):
            m = np.zeros(len(tt), bool)
            for iv in ivs:
                if iv.ped_id == pid: m |= (tt >= iv.t0) & (tt < iv.t1)
            return m
        vis = {}
        for pid, (gt_t, gt_xy) in gt.items():
            keep = covered(lab.in_fov, pid, gt_t) & ~covered(lab.occlusions, pid, gt_t) & (gt_t >= t_go)
            if keep.sum() >= 2:
                vis[pid] = (gt_t[keep], gt_xy[keep])
        trk = load_tracker_csv(os.path.join(csv_dir, "tracker.csv"))
        cfg = EvalConfig(sigma_a=a.sigma_a, eps=a.eps)
        # status per (stamp, track) from the bag: tracker.csv has none. "published" = every track in /scot/tracks (what the adapter
        # sees, incl. TENTATIVE); "confirmed" = CONFIRMED + COASTING only (the set exported before 2026-11-07).
        status = {(round(r[0], 6), r[1]): r[2] for r in d["track_rows"]}
        n_miss = [0]
        def is_confirmed(t, i):
            st = status.get((round(t, 6), i))
            if st is None:           # tracker.csv row without a bag message: counted, kept as confirmed
                n_miss[0] += 1
                return True
            return st != STATUS_TENTATIVE
        trk_conf = filter_tracker_frames(trk, is_confirmed)
        tm["status_join_misses"] = n_miss[0]
        res = evaluate(vis, trk, cfg)
        res_c = evaluate(vis, trk_conf, cfg)
        tm["mot_all_published"] = res.mot
        tm["mot_confirmed_only"] = res_c.mot
        tm["predictive_all_published"] = summarize_predictive(res.table, cfg)
        tm["predictive_confirmed_only"] = summarize_predictive(res_c.table, cfg)
        tm["mot_visible_gt"] = tm["mot_all_published"]                # legacy keys = all published
        tm["predictive_visible_gt"] = tm["predictive_all_published"]
        # latency chain per GT pedestrian (first visible frame at/after go AND at/after the GT motion onset -> det -> track -> confirmed -> planner obstacle)
        try:
            dets = load_detections_csv(os.path.join(csv_dir, "detections.csv"))
            det_t = np.array([fr.t for fr in dets for _ in range(len(fr))])
            det_xy = np.concatenate([fr.odom[:, :2] for fr in dets if len(fr)] or [np.zeros((0, 2))])
            tr_a = np.array(d["track_rows"], dtype=float).reshape(-1, 7)
            ob_a = np.array(d["obs_rows"], dtype=float).reshape(-1, 4)
            tm["latency_chain"] = latency_chain(
                gt, (det_t, det_xy), [fr.t for fr in dets],
                dict(t=tr_a[:, 0], xy=tr_a[:, 5:7], status=tr_a[:, 2].astype(int), mover=tr_a[:, 3] > 0.5),
                (ob_a[:, 0], ob_a[:, 2:4]),
                lambda pid, tt: covered(lab.in_fov, pid, tt) & ~covered(lab.occlusions, pid, tt), t_min=t_go,
                t_onset=motion_onsets(gt))      # chain starts at max(FOV entry, GT motion onset from POSITION differences)
        except Exception:
            import traceback
            tm["latency_chain_error"] = traceback.format_exc()

        evs = [e for e in lab.events if e.t >= t_go]
        tm["events"] = [dict(vars(e)) for e in evs]
        if evs:
            msk = event_mask(res.table, evs)
            sub = res.table.select(msk)
            tm["predictive_in_event_windows"] = summarize_predictive(sub, cfg)
        tm["n_visible_gt_samples"] = {int(k): int(len(v[0])) for k, v in vis.items()}
        kind_of = {p.id: p.kind for p in scn.pedestrians}
        tm["visible_gt_by_kind"] = {k: {"n_agents": int(sum(1 for i in vis if kind_of.get(i) == k)),
                                        "n_visible_gt_samples": int(sum(len(v[0]) for i, v in vis.items() if kind_of.get(i) == k))}
                                    for k in sorted(set(kind_of.values()))}
        tm["detection_rate_by_kind"] = {
            "all_published": detection_rate_by_kind(build_frames(vis, trk, cfg)[0], res.mot["matches"], kind_of),
            "confirmed_only": detection_rate_by_kind(build_frames(vis, trk_conf, cfg)[0], res_c.mot["matches"], kind_of)}
        # which GT ids got associated to which track ids
        ass = {}
        for fr_m in res.mot.get("matches", []):
            for tid, g in fr_m.items():
                ass.setdefault(int(g), {}).setdefault(int(tid), 0)
                ass[int(g)][int(tid)] += 1
        tm["gt_to_track_frame_counts"] = ass
    except Exception as e:  # keep the planning metrics even if the tracker evaluation fails
        import traceback
        tm["error"] = traceback.format_exc()
    json.dump(jsonable(tm), open(os.path.join(R, "tracking_metrics.json"), "w"), indent=1)
    # ---- scene matrix (2026-11-21): view count, start clocks / designed events, encounter flag, static detection per class
    study = raw.get("study", {}) or {}
    try:
        from arena_scene_node import agent_groups
        of, groups = agent_groups(raw, None)
        mode = study.get("start_mode") or "time"
        try:                       # the mode the run actually used: the node's latched /scot_arena/triggers, else start_mode.txt, else the scene's
            mode = (d["triggers"][-1][1].get("mode") if d["triggers"] else open(os.path.join(R, "start_mode.txt")).read().strip().split()[0]) or mode
        except (OSError, IndexError):
            pass
        start_w, goal_w = np.array(scn.robot.start[:2], float) + off, goal_xy
        post = posthoc_triggers(ot, oxy, t_go, start_w, goal_w, groups) if groups else {}
        node_fired = {}
        if d["triggers"]:
            node_fired = {g: {"T_f": v["T_f"], "s_fire": v["s_fire"]} for g, v in d["triggers"][-1][1].get("groups", {}).items() if v.get("fired")}
        fired = node_fired if mode == "progress" else post
        pm["start_mode"] = mode
        if groups:
            pm["trigger_lag_s"] = {g: v["trigger_lag_s"] for g, v in trigger_lags(groups, fired, t_go).items()}
            pm["trigger_fired"] = {g: (g in fired) for g in groups}
            if mode == "progress":
                pm["trigger_node_minus_posthoc_s"] = {g: (node_fired[g]["T_f"] - post[g]["T_f"]) if g in node_fired and g in post else None for g in groups}
        sim_events = convert_events(study.get("events"), of, groups, fired, mode, t_go)
        view_peak = None
        ev_out = {"t_go_sim": t_go, "start_mode": mode, "groups": trigger_lags(groups, fired, t_go), "events": sim_events}
        if lab is not None and cam_pose is not None:
            c_t, c_xy, c_yaw = cam_pose
            kind_of_ = {p.id: p.kind for p in scn.pedestrians}
            persons = [i for i in gt if kind_of_.get(i, "person") == "person"]
            occ_w = [(o.id, np.array(o.polygon, float) + off) for o in scn.occluders]
            fov7 = FovParams(scn.camera.h_fov_deg, scn.camera.min_depth, VIEW_MAX_DEPTH)
            t_end = float(ot[-1])
            tt, nview = view_count_series(gt, persons, c_t, c_xy, c_yaw, occ_w, t_go, t_end, fov7)
            view_peak = peak_sustained(nview)
            pm["view_count_peak1s_realised"] = view_peak
            pm["view_count_max_realised"] = int(nview.max()) if len(nview) else 0
            pm["view_count_mean_realised"] = float(nview.mean()) if len(nview) else None
            os.makedirs(csv_dir, exist_ok=True)
            with open(os.path.join(csv_dir, "view_count.csv"), "w") as f:
                f.write("t_rel_go,n_view\n")
                f.writelines("%.3f,%d\n" % (a_ - t_go, b_) for a_, b_ in zip(tt, nview))
            ev_out["realised"] = {"occlusions": [{"ped_id": i.ped_id, "t0_rel_go": i.t0 - t_go, "t1_rel_go": i.t1 - t_go, "duration": i.duration, "by": i.by}
                                                 for i in lab.occlusions if i.t1 >= t_go],
                                  "crossings": tm.get("events", []), "view_count_peak1s": view_peak}

            vis_fn = make_vis_fn(lab)
            designed, designed_detail = encounter_flags(study.get("interactions"), mode, groups, of, fired, sim_events, t_go, ot, oxy, gt, vis_fn, cam_pose, view_peak)
            for name, v in designed_detail.items():
                ex = v.get("extra", {})
                if ex.get("occlusion_realised_s") is not None:
                    ev_out["realised"].setdefault("occlusion_realised_s", {})[name] = ex["occlusion_realised_s"]
            # encounter_happened: from the GT frame values only (encounter_from_frames); the scene-metadata result stays as encounter_designed
            happened, detail = encounter_from_frames(gt, ot, oxy, vis_fn, t_go, robot_r, ped_r)
            pm["encounter_happened"] = happened
            pm["encounter_detail"] = detail
            pm["encounter_designed"] = designed
            pm["encounter_designed_detail"] = designed_detail
            json.dump(jsonable({"encounter_happened": happened, "encounter_designed": designed, "start_mode": mode, "definition": ENC_DEFINITION,
                                "detail": detail, "designed_detail": designed_detail}), open(os.path.join(R, "encounter.json"), "w"), indent=1)
            # static detection by height class (3 Hz perception costmap vs the object footprints)
            if clutter_ents and d["costgrid"]:
                sdet, sdet_obj = static_detection_by_class(clutter_ents, off, d["costgrid"], c_t, c_xy, c_yaw, occ_w, fov7, t_go)
                tm["static_detection_by_class"] = sdet
                tm["static_detection_by_object"] = sdet_obj
                json.dump(jsonable(tm), open(os.path.join(R, "tracking_metrics.json"), "w"), indent=1)
        json.dump(jsonable(ev_out), open(os.path.join(R, "events.json"), "w"), indent=1)
    except Exception:
        import traceback
        pm["scene_matrix_error"] = traceback.format_exc()

    # ---- scene check: validator + realised crossing from the recorded GT + Gazebo actors vs GT
    sc = {}
    vkw = {"held_onset": True} if (raw.get("study") or {}).get("held_onset") else {}   # same call as arena_scene_node.py (progress-mode scenes hold the onset)
    rep = validate_scenario(scn, **vkw)
    sc["validator_ok"] = rep.ok; sc["validator"] = str(rep); sc["spec"] = jsonable(rep.achieved)
    sc["crossings"] = {}
    for name, c in scn.crossings.items():
        ids = sorted(p.id for p in scn.pedestrians if p.trajectory.get("type") == "crossing" and p.trajectory["crossing"] == name)
        if all(i in gt for i in ids):
            tg = np.arange(t_go, gt[ids[0]][0][-1], 0.02)
            p0 = np.stack([np.interp(tg, gt[ids[0]][0], gt[ids[0]][1][:, k]) for k in (0, 1)], 1)
            p1 = np.stack([np.interp(tg, gt[ids[1]][0], gt[ids[1]][1][:, k]) for k in (0, 1)], 1)
            dd = np.linalg.norm(p0 - p1, axis=1); k = int(np.argmin(dd))
            ex = rep.achieved[name]
            sc["crossings"][name] = {"gt_offset_m": float(dd[k]), "gt_t_event_s": float(tg[k] - t_go),
                                     "spec_offset_m": ex["expected_offset"], "spec_t_event_s": ex["expected_t_event"],
                                     "offset_err_m": float(dd[k] - ex["expected_offset"]),
                                     "time_err_s": float(tg[k] - t_go - ex["expected_t_event"]),
                                     "variant": c["variant"]}
    rm = {}
    for pid, (gt_t, gt_xy) in gt.items():
        nm = "ped%d" % pid
        if nm in models:
            mt = np.array(models[nm]); mm = mt[:, 0] >= t_go
            if mm.sum() > 5:
                gx = np.interp(mt[mm, 0], gt_t, gt_xy[:, 0]) + 0; gy = np.interp(mt[mm, 0], gt_t, gt_xy[:, 1])
                e = np.hypot(mt[mm, 1] - gx, mt[mm, 2] - gy)
                rm[nm] = {"gazebo_vs_gt_rmse_m": float(np.sqrt((e ** 2).mean())), "max_m": float(e.max()), "n": int(mm.sum()),
                          "kind": next((p.kind for p in scn.pedestrians if p.id == pid), "person")}
    sc["gazebo_actor_vs_gt"] = rm
    # static occluders spawned by Arena (Task A): Gazebo pose over the whole run vs the sampled scene pose (Arena must not move them)
    oc = {}
    for oid, nm in (arena.get("occluder_names", {}) or {}).items():
        q = next((x for x in (raw.get("sampled", {}) or {}).get("occluders", []) if x["id"] == oid), None)
        if nm in models and q is not None:
            mt = np.array(models[nm]); ex, ey = q["x"] + off[0], q["y"] + off[1]
            e = np.hypot(mt[:, 1] - ex, mt[:, 2] - ey)
            oc[oid] = {"gazebo_name": nm, "model": q["model"], "expected_world_xy": [ex, ey], "gazebo_median_xy": [float(np.median(mt[:, 1])), float(np.median(mt[:, 2]))],
                       "max_dev_m": float(e.max()), "n": int(len(mt)), "moved": bool(e.max() > 0.05)}
        else:
            oc[oid] = {"gazebo_name": nm, "missing_in_model_states": True}
    sc["static_occluders"] = oc
    sc["static_occluders_ok"] = all(("missing_in_model_states" not in v and not v["moved"]) for v in oc.values())
    # ---- dynamic-scene difficulty (survivability + association measures), post-run from GT with the pre-run script value alongside
    dif = difficulty_block(a.scene, scn, off, gt, t_go, oxy[0], goal_xy, omap, polys, robot_r, ped_r, csv_dir, ot, oxy)
    json.dump(jsonable(dif), open(os.path.join(R, "difficulty.json"), "w"), indent=1)
    pm["difficulty"] = {k: dif.get(k) for k in ("S", "S_norm", "difficulty_0_10", "n_cells", "n_region", "frac_cells_hit", "half_width_W", "t_max",
                                                "d_sample", "pre_run_S", "pre_minus_post_S", "error")}
    pm["difficulty"]["association"] = dif.get("association")
    json.dump(jsonable(sc), open(os.path.join(R, "scene_check.json"), "w"), indent=1)
    json.dump(jsonable(pm), open(os.path.join(R, "planning_metrics.json"), "w"), indent=1)
    print("VALID" if pm["valid"] else "INVALID " + ",".join(reasons), "coll_ped=%s (ped-induced %s, robot-moving %s) coll_static=%s" % (
        pm["collision_events_ped"], pm["collisions_ped_induced"], pm["collisions_robot_moving"], pm["collision_events_static"]),
          "path %.2f m goal_dist %.2f min_clear_ped %s min_clear_static %s survivability S=%s (%s/10)" % (
        pm["path_length_m"], pm["final_goal_distance_m"], pm["min_clearance_ped_m"], pm["min_clearance_static_m"],
        "%.2f" % dif["S"] if "S" in dif else "n/a", "%.2f" % dif["difficulty_0_10"] if "difficulty_0_10" in dif else "n/a"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
