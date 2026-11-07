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
  scene_check.json       validator report of the scenario + realised crossing (offset, time) from the recorded GT +
                         Gazebo actor poses vs GT
  csv/                   gt.csv tracker.csv camera.csv detections.csv ... (scot_bench bag_to_csv)
All times are sim times. t_go = stamp of /scot_arena/goal (start of robot goal AND pedestrian script).
"""
import argparse
import json
import math
import os
import subprocess
import sys

import numpy as np
import rosbag
import yaml

from scot_bench import geometry as geo
from scot_bench.evaluation import EvalConfig, evaluate, event_mask, summarize_predictive
from scot_bench.io_csv import (filter_tracker_frames, load_camera_csv, load_detections_csv, load_gt_csv,
                               load_tracker_csv)
from scot_bench.latency import STATUS_TENTATIVE, latency_chain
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


def read_bag(bag_path):
    d = {k: [] for k in ("odom", "goal", "tracks", "track_rows", "boxes", "obs", "obs_rows", "status", "ok", "stop", "cmd_raw",
                         "cmd", "ms", "ms_model", "dropped", "app_req", "app_res", "app_ready", "app_stats")}
    models = {}
    with rosbag.Bag(bag_path) as bag:
        t_first = bag.get_start_time()
        t_last = bag.get_end_time()
        for topic, m, t in bag.read_messages(topics=[
                "/jackal/odom", "/scot_arena/goal", "/scot/tracks", "/umap/3D_bounding_boxes", "/doa_obstacles_tmpc",
                "/mpc/status", "/scot/perception_ok", "/scot/safety_stop", "/mpc/cmd_vel_raw", "/jackal/cmd_vel",
                "/scot/tracker_ms", "/scot_arena/model_states_20hz", "/scot/export_dropped", "/scot/appearance_request",
                "/scot/appearance_result", "/scot/appearance_ready", "/appearance_worker/stats"]):
            ts = t.to_sec()
            if topic == "/jackal/odom":
                p, q = m.pose.pose.position, m.pose.pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                d["odom"].append((m.header.stamp.to_sec(), p.x, p.y, yaw, m.twist.twist.linear.x))
            elif topic == "/scot_arena/goal":
                d["goal"].append((m.header.stamp.to_sec(), m.pose.position.x, m.pose.position.y))
            elif topic == "/scot/tracks":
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
            elif topic == "/mpc/status":
                d["status"].append((ts, bool(m.success), float(m.solve_time_ms)))
            elif topic == "/scot/perception_ok":
                d["ok"].append((ts, bool(m.data)))
            elif topic == "/scot/safety_stop":
                d["stop"].append((ts, bool(m.data)))
            elif topic == "/mpc/cmd_vel_raw":
                d["cmd_raw"].append((ts, m.linear.x, m.angular.z))
            elif topic == "/jackal/cmd_vel":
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
            elif topic == "/scot/tracker_ms":
                d["ms"].append((ts, float(m.data)))
            elif topic == "/scot_arena/model_states_20hz":
                for n, pose in zip(m.name, m.pose):
                    if n.startswith("ped") or n == "jackal" or n.startswith("scot_occ"):
                        models.setdefault(n, []).append((ts, pose.position.x, pose.position.y))
    return d, models, (t_first, t_last)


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
    ap.add_argument("--camera-frame", default="jackal/rgbd_camera_link")
    ap.add_argument("--world-frame", default="odom")
    ap.add_argument("--camera-info-topic", default="/jackal/rgbd/depth/camera_info")
    a = ap.parse_args()
    R = a.run_dir
    bag_path = os.path.join(R, "raw.bag")
    scn = load_scenario(a.scene)
    raw = yaml.safe_load(open(a.scene))
    arena = raw.get("arena", {}) or {}
    off = np.array(arena.get("offset", [0.0, 0.0]), float)
    robot_r = float(scn.robot.radius)
    ped_r = {p.id: p.radius for p in scn.pedestrians}
    ped_ids = sorted(ped_r)
    goal_xy = np.array(scn.robot.goal[:2]) + off

    # ---- csv export (scot_bench)
    csv_dir = os.path.join(R, "csv")
    if not os.path.isdir(csv_dir):
        subprocess.run([sys.executable, os.path.join(os.environ.get("SCOT_BENCH_SCRIPTS", "/scot_ws/src/scot_bench/scripts"), "bag_to_csv.py"),
                        bag_path, "--out-dir", csv_dir, "--world-frame", a.world_frame,
                        "--camera-frame", a.camera_frame, "--camera-info-topic", a.camera_info_topic],
                       check=True)

    d, models, (b0, b1) = read_bag(bag_path)
    reasons = []
    if not d["goal"]:
        reasons.append("no-goal-msg")
    t_go = d["goal"][0][0] if d["goal"] else (d["odom"][0][0] if d["odom"] else b0)
    odom = np.array([o for o in d["odom"] if o[0] >= t_go - 1e-6]).reshape(-1, 5)
    pm = {"scene_id": scn.scenario_id, "export_level": a.export_level, "t_go": t_go, "bag_start": b0, "bag_end": b1,
          "sim_run_duration_s": float(odom[-1, 0] - t_go) if len(odom) else 0.0,
          "reference_velocity": a.vref, "reference_velocity_source": a.vref_source}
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
    pm["min_center_distance_ped_m"] = min(ped_min.values()) if ped_min else None
    pm["collision_events_ped"] = sum(episodes_below(ot, c, 0.0) for c in clear.values())
    polys = [(o.id, np.array(o.polygon, float) + off) for o in scn.occluders]
    for i, c in enumerate(arena.get("clutter", []) or []):
        polys.append(("clutter_%d" % i, rect_polygon(c[0] + off[0], c[1] + off[1], c[2], c[3], c[5])))
    if polys:
        sd = np.min(np.stack([geo.points_polygon_distance(oxy, p) for _, p in polys]), axis=0) - robot_r
        pm["min_clearance_static_m"] = float(sd.min()); pm["collision_events_static"] = episodes_below(ot, sd, 0.0)
    else:
        pm["min_clearance_static_m"] = None; pm["collision_events_static"] = 0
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
    pm["mpc_solve_time_mean_ms"] = float(np.mean([r[2] for r in st])) if st else None
    pm["mpc_solve_time_max_ms"] = float(np.max([r[2] for r in st])) if st else None
    pm["scot_tracker_ms_mean"] = float(np.mean([r[1] for r in after(d["ms"])])) if d["ms"] else None
    stop = after(d["stop"]); pm["safety_gate_closed_msgs"] = int(sum(1 for r in stop if r[1])); pm["safety_gate_msgs"] = len(stop)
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
    if pm["scot_tracks_nonempty_msgs"] == 0: reasons.append("no-scot-tracks")
    if pm["planner_obstacle_nonempty_msgs"] == 0: reasons.append("no-planner-obs")
    pm["valid"] = not reasons
    pm["invalid_reasons"] = reasons

    # ---- tracking evaluation on the visible GT
    tm = {}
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
                        robot_pose=(ot, oxy))
        tm["labels"] = labels_to_dict(lab)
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
        # latency chain per GT pedestrian (first visible frame after go -> det -> track -> confirmed -> planner obstacle)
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
                lambda pid, tt: covered(lab.in_fov, pid, tt) & ~covered(lab.occlusions, pid, tt), t_min=t_go)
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

    # ---- scene check: validator + realised crossing from the recorded GT + Gazebo actors vs GT
    sc = {}
    rep = validate_scenario(scn)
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
                rm[nm] = {"gazebo_vs_gt_rmse_m": float(np.sqrt((e ** 2).mean())), "max_m": float(e.max()), "n": int(mm.sum())}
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
    json.dump(jsonable(sc), open(os.path.join(R, "scene_check.json"), "w"), indent=1)
    json.dump(jsonable(pm), open(os.path.join(R, "planning_metrics.json"), "w"), indent=1)
    print("VALID" if pm["valid"] else "INVALID " + ",".join(reasons), "path %.2f m goal_dist %.2f min_clear_ped %s" % (
        pm["path_length_m"], pm["final_goal_distance_m"], pm["min_clearance_ped_m"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
