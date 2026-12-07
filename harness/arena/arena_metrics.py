#!/usr/bin/env python3
"""Post-run metrics of an Arena SCOT closed-loop run (runs in the scot-arena container, system python3).

  arena_metrics.py --run-dir RUN --scene scene.yaml --frontend FE [--map MAP] [--goal-tol 0.6] [--goal-settle 1.0] [--vref V] ...

Reads RUN/raw.bag once (load_bag) for the three readers: scot_bench bag_to_csv (csv/, skipped when csv/ exists), export_run_logs (csv/robot.csv, csv/cmd.csv,
camera_extrinsic.json) and read_bag (below), and writes
  planning_metrics.json  path length, goal, clearance/collisions vs GT pedestrians, static boxes and the static map, perception and planner
                         message counts, MPC solve time, `valid` + `invalid_reasons`, `success` (goal reached and no pedestrian collision).
                         Goal rule (2026-11-07): success = min distance to the goal <= goal_tol at ANY time (`min_goal_distance_m`,
                         `t_goal_reached_s` after go); the run ends goal_settle s after the first entry (arena_wait.py), `t_after_goal_s`
                         records what was actually left. Per kind (scene `pedestrians[].kind`; "ped" = every scripted agent): `agent_kind`,
                         `collision_events_by_kind`, `min_clearance_by_kind_m`. Also `encounter_happened` / `encounter_detail` (below) and
                         `difficulty` (summary of difficulty.json, only with --difficulty), and the run's records the script does not compute itself
                         (stamp_run_info: rtf, map, world_file, lighting, world_info, map_check, frontend, frontend_variant, pilot, ref_path_astar).
  tracking_metrics.json  on the VISIBLE GT (FOV, axial depth, not occluded): `mot_all_published` (MOTA/IDF1/IDSW over every published track,
                         incl. TENTATIVE), `detection_rate_by_kind` {all_published, confirmed_only (CONFIRMED + COASTING)}, `visible_gt_by_kind`,
                         `gt_to_track_frame_counts`, `n_visible_gt_samples`, labeller `labels` / `events`, and `latency_chain` per GT pedestrian
                         (scot_bench.latency: first visible frame -> detection -> published track -> confirmed track -> planner obstacle).
  encounter.json         `encounter_happened` + `detail` per agent (from the GT frames: some agent with min centre distance < 2.0 m and in the
                         camera view >= 1.0 s of the 5.0 s before it; per agent min_dist_m, t_closest_*, in_view_s_pre, flags); csv/view_count.csv
                         (persons in the view wedge per frame); events.json (`t_go_sim`).
  difficulty.json        only with --difficulty (off by default since 2026-12-07: the paper has no difficulty axis, and the block costs about 2 s a run):
                         dynamic-scene difficulty (survivability + association measures) from the GT, with the pre-run script value.
  scene_check.json       validator report of the scenario + realised crossings (offset, time) from the recorded GT + Gazebo actor poses vs GT.
  csv/                   gt.csv tracker.csv camera.csv detections.csv ... (bag_to_csv); mpc_status.csv (this script: one row per /mpc/status
                         message: t_rel_go, success, solve_ms, exit_flag, exit_text and the T-MPC columns).
Errors (policy (a), SCOT-exp 2026-12-02): the tracking, latency, encounter and difficulty blocks are all-or-nothing. A block that raises writes none
of its keys, appends `metrics_error:<block>: <exception>` to `invalid_reasons` (so `valid` is false), and the other blocks are still written.
All times are sim times. t_go = stamp of /scot_arena/goal (start of robot goal AND pedestrian script).
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import yaml

from scot_bench.evaluation import EvalConfig, build_frames, evaluate
from scot_bench.io_csv import filter_tracker_frames, load_camera_csv, load_detections_csv, load_gt_csv, load_tracker_csv
from scot_bench.latency import STATUS_TENTATIVE, latency_chain, motion_onsets
from scot_bench.labeler import FovParams, label_run, labels_to_dict
from scot_bench.scenario import scenario_from_dict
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


TRACKS_TOPIC = "/frontend/tracks"      # every front end (gt | dodt | dodtl | fapp | v11velrm | v11velgeo) publishes frontend_msgs/ScotTrackArray here


CSV_ARGS = ["--world-frame", "odom", "--camera-frame", "scot_disc/rgbd_camera_link", "--camera-info-topic", "/scot_disc/rgbd/depth/camera_info",
            "--tracks-topic", TRACKS_TOPIC]                                     # bag_to_csv.py arguments of an Arena run
READ_BAG_TOPICS = ["/scot_disc/odom", "/scot_arena/goal", TRACKS_TOPIC, "/umap/3D_bounding_boxes", "/doa_obstacles_tmpc", "/mpc/status", "/scot/perception_ok",
                   "/scot/safety_stop", "/mpc/cmd_vel_raw", "/scot_disc/cmd_vel", "/scot/tracker_ms", "/scot_arena/model_states_20hz", "/scot/export_dropped",
                   "/scot/static_filter_stats", "/mpc/decomp_stats", "/mpc/costmap_stats"]
BAG_TOPICS = READ_BAG_TOPICS + ["/tf", "/tf_static", "/umap/2D_bounding_boxes", "/scot_disc/rgbd/depth/camera_info", "/pedsim_simulator/simulated_agents",
                                "/scot/tracks_debug", "/scot/freespace_stats", "/scot_arena/static_costmap_3hz"]   # + what bag_to_csv.py and export_run_logs.py read


def load_bag(bag_path, topics=BAG_TOPICS):
    """One pass over the bag for every reader. Returns read, (bag start, bag end): read(sub) yields (topic, msg, t) of the topics `sub` in the order of rosbag's
    read_messages(topics=sub) (it merges the connections by time, equal times in connection order, so the messages of a subset keep their order in the merge of a
    superset). A topic that was not loaded is an error, not an empty result."""
    import rosbag.bag      # lazy: the pure functions of this module are importable (and unit-tested) without ROS
    import roslib.message
    msgs = []
    with rosbag.Bag(bag_path) as bag:
        span = (bag.get_start_time(), bag.get_end_time())
        # rosbag generates a class per message type from the definition in the bag (0.13 s, and a module per type in /tmp, which the bytecode cache would keep
        # for ever): it gets the installed class where that has the bag's definition (same md5sum)
        for c in bag._connections.values():
            cls = roslib.message.get_message_class(c.datatype) if c.topic in topics else None
            if cls is not None and cls._md5sum == c.md5sum:
                rosbag.bag._message_types.setdefault(c.md5sum, cls)
        for x in bag.read_messages(topics=topics):
            if hasattr(x[1], "mask"):
                x[1].mask = []       # BoundingBoxes3D: one image per box (2.3 MB a message, 0.8 GB a run), read by nobody here
            msgs.append(x)

    def read(sub):
        missing = set(sub) - set(topics)
        if missing:
            raise KeyError("topics not loaded from the bag (add them to BAG_TOPICS): %s" % sorted(missing))
        sub = set(sub)
        return (x for x in msgs if x[0] in sub)
    return read, span


def read_bag(read):
    d = {k: [] for k in ("odom", "goal", "tracks", "track_rows", "boxes", "obs", "obs_rows", "status", "ok", "stop", "cmd_raw",
                         "cmd", "ms", "ms_model", "dropped",
                         "filt", "decomp", "costmap")}
    models = {}
    for topic, m, t in read(READ_BAG_TOPICS):
        ts = t.to_sec()
        if topic == "/scot_disc/odom":
            p, q = m.pose.pose.position, m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            d["odom"].append((m.header.stamp.to_sec(), p.x, p.y, yaw, m.twist.twist.linear.x))
        elif topic == "/scot_arena/goal":
            d["goal"].append((m.header.stamp.to_sec(), m.pose.position.x, m.pose.position.y))
        elif topic == TRACKS_TOPIC:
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
        elif topic == "/scot/static_filter_stats":      # [cloud_stamp, publish_time, n_in, n_removed, n_centres, proc_ms]
            d["filt"].append(tuple(float(v) for v in m.data))
        elif topic == "/mpc/decomp_stats":              # [stamp, n_occupied_cells, rows_used, rows_available, update_ms, n_truncated]
            d["decomp"].append(tuple(float(v) for v in m.data))
        elif topic == "/mpc/costmap_stats":             # [now, age_at_solve_s, receive_delay_s, n_lethal_cells]
            d["costmap"].append(tuple(float(v) for v in m.data))
        elif topic == "/scot/tracker_ms":
            d["ms"].append((ts, float(m.data)))
        elif topic == "/scot_arena/model_states_20hz":
            for n, pose in zip(m.name, m.pose):
                if n.startswith("ped") or n == "scot_disc" or n.startswith("scot_occ"):
                    models.setdefault(n, []).append((ts, pose.position.x, pose.position.y))
    return d, models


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
# Static layer per height class, view count series (csv/view_count.csv), encounter flag. Pure numpy (no ROS), unit-tested in scot_bench/tests/test_static_layout.py.
# ======================================================================================================================================
VIEW_MAX_DEPTH = 7.0      # [m] depth limit of the nominal view wedge (csv/view_count.csv)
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


# ---- encounter flag from the GT frame values (2026-11-24, user decision): no scene metadata, no front end involved.
ENC_DIST_M = 2.0         # minimum horizontal robot-pedestrian CENTRE distance below which the episode counts as an encounter [m]. Provenance: approved pilot spec
                         # (.planning/2026-11-23-arena-difficulty/pilot_spec.md H3, coordinator 2026-11-24); replaces the first draft 1.2 m + r_robot + r_ped.
ENC_WINDOW_S = 5.0       # the pedestrian must have been in view in the window before its closest approach
ENC_MIN_VIEW_S = 1.0     # ... for at least this long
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


def difficulty_block(scene_path, scn, off, gt, t_go, start_xy, goal_xy, omap, polys, robot_r, ped_r, csv_dir, odom_t, odom_xy,
                     t_max=12.0, d_sample=0.5):
    """Dynamic-scene difficulty of this run (survivability, Shi/Chen et al. IROS 2024, arXiv 2404.14848 Eq. 6, with our static-free-space and
    operating-region extensions, see scot_bench/survivability.py) + our association-difficulty measures.  Post-run S uses the recorded GT with
    the time origin at t_go; pre-run S (scenario script, same cells) is reported next to it as a consistency check.  Raises on any failure:
    main() records it as `metrics_error:difficulty` (valid = false)."""
    from scot_bench import survivability as sv
    from scot_bench.difficulty import association_difficulty
    clear = sv.static_clearance_fn(omap, [p for _, p in polys])
    post = sv.score_run(gt, ped_r, start_xy, goal_xy, t_go, clear, robot_r, t_max, d_sample, None,
                        getattr(omap, "dir", None) and os.path.basename(os.path.dirname(os.path.normpath(omap.dir))) or None,
                        with_sensitivity=True)
    out = post.to_dict()
    pre = sv.score_scenario(scene_path, occ_map=omap, robot_radius=robot_r, t_max=t_max, d_sample=d_sample)
    out["pre_run_S"] = pre.S; out["pre_run_n_cells"] = pre.n_cells
    out["pre_minus_post_S"] = pre.S - post.S
    # association difficulty from the labelled run (labels recomputed here; same inputs as the tracking block)
    opt = os.path.join(csv_dir, "camera_optical.csv")
    ct, cxy, cyaw = load_camera_csv(opt if os.path.exists(opt) else os.path.join(csv_dir, "camera.csv"))
    fov = FovParams(scn.camera.h_fov_deg, scn.camera.min_depth, scn.camera.max_depth)
    occ = [(o.id, np.array(o.polygon, float) + off) for o in scn.occluders]
    lab = label_run(gt, ct, cxy, cyaw, occ, fov, ped_r, robot_pose=(odom_t, odom_xy), occluding_ids=occluding_ids(scn))
    lab.events = [e for e in lab.events if e.t >= t_go]
    out["association"] = association_difficulty(lab, duration=float(odom_t[-1] - t_go))
    return out


def load_yaml(path, _parsed={}):
    """The parsed yaml file, parsed once per content: the scene yaml (~300 kB, 0.2 s) is read under two paths, the scene and the run's copy of it."""
    b = open(path, "rb").read()
    if b not in _parsed:
        _parsed[b] = yaml.load(b, Loader=yaml.CSafeLoader)
    return _parsed[b]


def write_planning_metrics(R, pm):
    """planning_metrics.json = the metrics + the run's own records (files arena_scot_run.sh wrote into the run dir), which the metrics do not compute: rtf,
    map / world_file / lighting / world_info, map_check, frontend (the run flag), frontend_variant (gt | scot_v11velrm | scot_v11velgeo | dodt | dodt_l | fapp),
    pilot (scene.yaml pilot: block), ref_path_astar (the pre-computed A* path on the known static map). A record that cannot be read is a warning, its key stays absent."""
    pm = jsonable(pm)
    js = lambda f: json.load(open(os.path.join(R, f)))
    txt = lambda f: open(os.path.join(R, f)).read().strip()

    def world(f):
        wi = js(f)
        pm.update(map=wi["map"], world_file=wi["world_file"], lighting=wi["lighting"])
        return {k: wi.get(k) for k in ("map", "world_arg", "world_file", "variant", "lighting", "scene", "source_scene", "source_world", "world_md5", "robot_radius")}
    astar = ("length_m", "straight_m", "min_clearance_m", "plan_ms", "n_expanded", "start_moved_m", "goal_moved_m", "n_clutter_polygons", "smooth_sigma_m")
    for key, f, get in (("rtf", "rtf.json", js), ("world_info", "world_info.json", world), ("map_check", "map_check.json", js), ("frontend", "frontend.txt", txt),
                        ("frontend_variant", "frontend_variant.txt", txt),
                        ("pilot", "scene.yaml", lambda f: (load_yaml(os.path.join(R, f)) or {}).get("pilot")),
                        ("ref_path_astar", "ref_path_astar.json", lambda f: {k: js(f).get(k) for k in astar})):
        try:
            pm[key] = get(f)
        except Exception as e:
            print("WARNING: %s missing or unreadable (%s: %s); field not stamped into planning_metrics.json" % (f, type(e).__name__, e), file=sys.stderr)
    json.dump(pm, open(os.path.join(R, "planning_metrics.json"), "w"), indent=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--scene", required=True)
    ap.add_argument("--goal-tol", type=float, default=0.6)
    ap.add_argument("--goal-settle", type=float, default=1.0, help="s the run continues after the first goal entry (as arena_wait.py)")
    ap.add_argument("--vref", type=float, default=None, help="planner reference velocity of this run [m/s]")
    ap.add_argument("--vref-source", default="", help="override|yaml")
    ap.add_argument("--robot-radius", type=float, default=None,
                    help="robot disc radius [m] = planner settings.yaml robot_radius (arena_scot_run.sh passes it); default: the scene yaml robot.radius")
    ap.add_argument("--map", default="", help="Arena map name (or dir): its non-free cells enter the static clearance")
    ap.add_argument("--frontend", required=True, help="perception front end of the run (gt|dodt|dodtl|fapp|v11velrm|v11velgeo); recorded in planning_metrics.json")
    ap.add_argument("--difficulty", action="store_true", help="also compute the dynamic-scene difficulty block (difficulty.json, planning_metrics `difficulty`)")
    a = ap.parse_args()
    R = a.run_dir
    bag_path = os.path.join(R, "raw.bag")
    raw = load_yaml(a.scene)
    scn = scenario_from_dict(raw)      # (reads raw, does not change it)
    arena = raw.get("arena", {}) or {}
    off = np.array(arena.get("offset", [0.0, 0.0]), float)
    robot_r = float(a.robot_radius) if a.robot_radius is not None else float(scn.robot.radius)   # ONE robot radius (planner settings.yaml)
    scn.robot.radius = robot_r
    ped_r = {p.id: p.radius for p in scn.pedestrians}
    ped_ids = sorted(ped_r)
    goal_xy = np.array(scn.robot.goal[:2]) + off

    # ---- the bag, once; csv export (scot_bench bag_to_csv; an existing csv/ is kept) and the small logs (export_run_logs)
    read, (b0, b1) = load_bag(bag_path)
    csv_dir = os.path.join(R, "csv")
    if not os.path.isdir(csv_dir):
        sys.path.insert(0, os.environ.get("SCOT_BENCH_SCRIPTS", "/scot_ws/src/scot_bench/scripts"))
        import bag_to_csv
        bag_to_csv.main([bag_path, "--out-dir", csv_dir] + CSV_ARGS, read)
    try:
        import export_run_logs
        export_run_logs.main(R, read)
    except Exception as e:
        print("WARNING: export_run_logs failed (%s: %s)" % (type(e).__name__, e), file=sys.stderr)
    d, models = read_bag(read)
    reasons = []
    if not d["goal"]:
        reasons.append("no-goal-msg")
    t_go = d["goal"][0][0] if d["goal"] else (d["odom"][0][0] if d["odom"] else b0)
    odom = np.array([o for o in d["odom"] if o[0] >= t_go - 1e-6]).reshape(-1, 5)
    pm = {"scene_id": scn.scenario_id, "t_go": t_go, "bag_start": b0, "bag_end": b1,
          "sim_run_duration_s": float(odom[-1, 0] - t_go) if len(odom) else 0.0,
          "reference_velocity": a.vref, "reference_velocity_source": a.vref_source,
          "frontend": a.frontend, "tracks_topic": TRACKS_TOPIC}   # scot_tracks_* keys below count TRACKS_TOPIC (the front end's own output)
    if len(odom) < 2:
        pm.update(valid=False, invalid_reasons=reasons + ["no-odom"])
        write_planning_metrics(R, pm)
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
    # collision = centre distance < robot_r + GT pedestrian radius (0.25 + 0.25 = 0.5 m for scot_disc, physical sizes)
    pm["min_center_distance_ped_m"] = min(ped_min.values()) if ped_min else None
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
            omap = map_check.load(a.map)                  # Arena layout, map_check.DEFAULT_ROOT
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
    # tracks exported / dropped by the slot budget, tentatives among the exported rows
    trr = [r for r in d["track_rows"] if r[0] >= t_go - 1e-6]
    pm["scot_track_rows"] = len(trr); pm["scot_track_rows_tentative"] = int(sum(1 for r in trr if r[2] == STATUS_TENTATIVE))
    dr = after(d["dropped"])
    pm["export_dropped_msgs"] = int(sum(1 for r in dr if r[1] > 0)); pm["export_dropped_max"] = int(max([r[1] for r in dr], default=0))
    pm["export_dropped_total_msgs"] = len(dr)    # messages observed after GO: export_dropped_msgs / this = how often the slot rule acted
    try:   # harness readiness gate (perception_ready.txt)
        for line in open(os.path.join(R, "perception_ready.txt")):
            if line.startswith("ready "):
                kv = dict(x.split("=") for x in line.split()[1:])
                pm["perception_ok_wall_s"] = float(kv["perception_ok"])
    except OSError:
        pass
    raw_cmd = np.array(after(d["cmd_raw"])).reshape(-1, 3); cmd = np.array(after(d["cmd"])).reshape(-1, 3)
    pm["cmd_raw_mean_v"] = float(raw_cmd[:, 1].mean()) if len(raw_cmd) else None
    pm["cmd_gated_mean_v"] = float(cmd[:, 1].mean()) if len(cmd) else None
    pm["cmd_gated_max_v"] = float(np.abs(cmd[:, 1]).max()) if len(cmd) else None
    # ---- validity (reasons of the blocks below are added to the same list; `valid` is set after the last block)
    if pm["path_length_m"] <= 0.5: reasons.append("static")
    if pm["scot_tracks_nonempty_msgs"] == 0: reasons.append("no-frontend-tracks")
    if pm["planner_obstacle_nonempty_msgs"] == 0: reasons.append("no-planner-obs")
    pm["success"] = bool(pm["goal_success"] == 1 and pm["collision_events_ped"] == 0)   # THE success definition of the paper (next to `valid`)

    def block_error(name):
        """A metrics block raised: the run becomes invalid (reason names the block and the exception), the block's keys stay absent, the other blocks
        are still written (SCOT-exp decision 2026-12-02). Traceback to stderr (metrics.log)."""
        import traceback
        traceback.print_exc()
        e = sys.exc_info()[1]
        reasons.append("metrics_error:%s: %s: %s" % (name, type(e).__name__, str(e)[:300]))

    # ---- tracking evaluation on the visible GT. Every block below is all-or-nothing: if it raises, none of its keys is written, the reason goes to
    #      `invalid_reasons` (block_error) and the other blocks still run.
    tm = {}
    lab = cam_pose = None
    try:
        t_new = {}
        # Sensing range = axial depth z measured from the DEPTH CAMERA (optical frame origin, heading of the optical axis):
        # camera_optical.csv (detection stamps) when present, else the base_link pose of camera.csv (0.18 m behind the camera).
        opt_csv = os.path.join(csv_dir, "camera_optical.csv")
        if os.path.exists(opt_csv):
            cam_t, cam_xy, cam_yaw = load_camera_csv(opt_csv)
        else:
            cam_t, cam_xy, cam_yaw = load_camera_csv(os.path.join(csv_dir, "camera.csv"))
        fov = FovParams(scn.camera.h_fov_deg, scn.camera.min_depth, scn.camera.max_depth)
        occ = [(o.id, np.array(o.polygon, float) + off) for o in scn.occluders]
        lab_ = label_run(gt, cam_t, cam_xy, cam_yaw, occ, fov, ped_r,
                         robot_pose=(ot, oxy), occluding_ids=occluding_ids(scn))
        t_new["labels"] = labels_to_dict(lab_)
        lab, cam_pose = lab_, (cam_t, cam_xy, cam_yaw)       # (a precondition of the encounter block, not a key of this one)
        def covered(ivs, pid, tt):
            m = np.zeros(len(tt), bool)
            for iv in ivs:
                if iv.ped_id == pid: m |= (tt >= iv.t0) & (tt < iv.t1)
            return m
        vis = {}
        for pid, (gt_t, gt_xy) in gt.items():
            keep = covered(lab_.in_fov, pid, gt_t) & ~covered(lab_.occlusions, pid, gt_t) & (gt_t >= t_go)
            if keep.sum() >= 2:
                vis[pid] = (gt_t[keep], gt_xy[keep])
        trk = load_tracker_csv(os.path.join(csv_dir, "tracker.csv"))
        cfg = EvalConfig()
        res = evaluate(vis, trk, cfg)             # "published" = every track in /frontend/tracks (what the adapter sees, incl. TENTATIVE)
        t_new["mot_all_published"] = res.mot
        evs = [e for e in lab_.events if e.t >= t_go]
        t_new["events"] = [dict(vars(e)) for e in evs]
        t_new["n_visible_gt_samples"] = {int(k): int(len(v[0])) for k, v in vis.items()}
        kind_of = {p.id: p.kind for p in scn.pedestrians}
        t_new["visible_gt_by_kind"] = {k: {"n_agents": int(sum(1 for i in vis if kind_of.get(i) == k)),
                                           "n_visible_gt_samples": int(sum(len(v[0]) for i, v in vis.items() if kind_of.get(i) == k))}
                                       for k in sorted(set(kind_of.values()))}
        # "confirmed" = CONFIRMED + COASTING only; status per (stamp, track) comes from the bag (tracker.csv has none); a row with no bag message counts as confirmed
        status = {(round(r[0], 6), r[1]): r[2] for r in d["track_rows"]}
        trk_conf = filter_tracker_frames(trk, lambda t, i: status.get((round(t, 6), i)) != STATUS_TENTATIVE)
        res_c = evaluate(vis, trk_conf, cfg)
        t_new["detection_rate_by_kind"] = {
            "all_published": detection_rate_by_kind(build_frames(vis, trk, cfg)[0], res.mot["matches"], kind_of),
            "confirmed_only": detection_rate_by_kind(build_frames(vis, trk_conf, cfg)[0], res_c.mot["matches"], kind_of)}
        ass = {}                                   # which GT ids got associated to which track ids
        for fr_m in res.mot.get("matches", []):
            for tid, g in fr_m.items():
                ass.setdefault(int(g), {}).setdefault(int(tid), 0)
                ass[int(g)][int(tid)] += 1
        t_new["gt_to_track_frame_counts"] = ass
        try:
            # latency chain per GT pedestrian (first visible frame at/after go AND at/after the GT motion onset -> det -> track -> confirmed -> planner obstacle)
            dets = load_detections_csv(os.path.join(csv_dir, "detections.csv"))
            det_t = np.array([fr.t for fr in dets for _ in range(len(fr))])
            det_xy = np.concatenate([fr.odom[:, :2] for fr in dets if len(fr)] or [np.zeros((0, 2))])
            tr_a = np.array(d["track_rows"], dtype=float).reshape(-1, 7)
            ob_a = np.array(d["obs_rows"], dtype=float).reshape(-1, 4)
            t_new["latency_chain"] = latency_chain(
                gt, (det_t, det_xy), [fr.t for fr in dets],
                dict(t=tr_a[:, 0], xy=tr_a[:, 5:7], status=tr_a[:, 2].astype(int), mover=tr_a[:, 3] > 0.5),
                (ob_a[:, 0], ob_a[:, 2:4]),
                lambda pid, tt: covered(lab_.in_fov, pid, tt) & ~covered(lab_.occlusions, pid, tt), t_min=t_go,
                t_onset=motion_onsets(gt))      # chain starts at max(FOV entry, GT motion onset from POSITION differences)
        except Exception:
            block_error("latency")
        tm = t_new
    except Exception:
        block_error("tracking")
    json.dump(jsonable(tm), open(os.path.join(R, "tracking_metrics.json"), "w"), indent=1)
    # ---- encounter flag (GT frame values only), csv/view_count.csv, events.json (t_go_sim)
    try:
        if lab is None:
            raise RuntimeError("no labels (the tracking block failed before the labeller finished)")
        c_t, c_xy, c_yaw = cam_pose
        vis_fn = make_vis_fn(lab)
        happened, detail = encounter_from_frames(gt, ot, oxy, vis_fn, t_go, robot_r, ped_r)
        kind_of_ = {p.id: p.kind for p in scn.pedestrians}
        persons = [i for i in gt if kind_of_.get(i, "person") == "person"]
        occ_w = [(o.id, np.array(o.polygon, float) + off) for o in scn.occluders]
        fov7 = FovParams(scn.camera.h_fov_deg, scn.camera.min_depth, VIEW_MAX_DEPTH)
        tt, nview = view_count_series(gt, persons, c_t, c_xy, c_yaw, occ_w, t_go, float(ot[-1]), fov7)
        with open(os.path.join(csv_dir, "view_count.csv"), "w") as f:
            f.write("t_rel_go,n_view\n")
            f.writelines("%.3f,%d\n" % (a_ - t_go, b_) for a_, b_ in zip(tt, nview))
        json.dump(jsonable({"encounter_happened": happened, "definition": ENC_DEFINITION, "detail": detail}), open(os.path.join(R, "encounter.json"), "w"), indent=1)
        json.dump({"t_go_sim": t_go}, open(os.path.join(R, "events.json"), "w"), indent=1)
        pm["encounter_happened"], pm["encounter_detail"] = happened, detail
    except Exception:
        block_error("encounter")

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
    # ---- dynamic-scene difficulty (survivability + association measures), post-run from GT with the pre-run script value alongside; only with --difficulty
    dif = None
    if a.difficulty:
        try:
            dif = difficulty_block(a.scene, scn, off, gt, t_go, oxy[0], goal_xy, omap, polys, robot_r, ped_r, csv_dir, ot, oxy)
            json.dump(jsonable(dif), open(os.path.join(R, "difficulty.json"), "w"), indent=1)
            pm["difficulty"] = {k: dif.get(k) for k in ("S", "S_norm", "difficulty_0_10", "n_cells", "n_region", "frac_cells_hit", "half_width_W", "t_max",
                                                        "d_sample", "pre_run_S", "pre_minus_post_S")}
            pm["difficulty"]["association"] = dif.get("association")
        except Exception:
            dif = None
            block_error("difficulty")
    pm["valid"] = not reasons
    pm["invalid_reasons"] = reasons
    json.dump(jsonable(sc), open(os.path.join(R, "scene_check.json"), "w"), indent=1)
    write_planning_metrics(R, pm)
    dif = dif or {}
    print("VALID" if pm["valid"] else "INVALID " + ",".join(reasons), "coll_ped=%s (ped-induced %s, robot-moving %s) coll_static=%s" % (
        pm["collision_events_ped"], pm["collisions_ped_induced"], pm["collisions_robot_moving"], pm["collision_events_static"]),
          "path %.2f m goal_dist %.2f min_clear_ped %s min_clear_static %s survivability S=%s (%s/10)" % (
        pm["path_length_m"], pm["final_goal_distance_m"], pm["min_clearance_ped_m"], pm["min_clearance_static_m"],
        "%.2f" % dif["S"] if "S" in dif else "n/a", "%.2f" % dif["difficulty_0_10"] if "difficulty_0_10" in dif else "n/a"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
