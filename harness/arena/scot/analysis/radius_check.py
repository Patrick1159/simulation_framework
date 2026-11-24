#!/usr/bin/env python3
"""Per-obstacle radius check (report.md 3b): the radius a front end exports for tracks that are matched to a GT agent, per GT kind.

usage (container with rosbag; the core below is ROS-free and unit tested in test_radius_check.py):
    radius_check.py RUN_DIR [RUN_DIR ...] [--source obstacles|tracks|both] [--json out.json]
RUN_DIR = a run directory holding raw.bag, scene.yaml and frontend.txt (arena_scot_run.sh output, e.g. .../run_11).

Sources (both read from raw.bag, only messages at/after the first /scot_arena/goal = GO):
  obstacles  /doa_obstacles_tmpc, the planner's view: ObstacleGMM.radius (<= 0 = the planner config radius, taken from
             radii.txt, default 0.3). One sample per obstacle per 20 Hz message, position = pose at "now".
  tracks     the front end's own ScotTrackArray (/scot/tracks for scot, /frontend/tracks otherwise): ScotTrack.radius, position =
             mode-0 (x, y). Includes tentative tracks that the adapter may not export.
GT: /pedsim_simulator/simulated_agents (ped<N> -> id N), positions linearly interpolated to the sample time; kind from scene.yaml
(pedestrians[].kind, default person). A sample is matched to the GT agent nearest to it if that distance is <= --match-dist (0.5 m).
Output per (front end, source, kind): n samples, n distinct track ids, median, p5, p95 of the radius. Alarm (stated in report.md 3b before
the runs): for kind person, median outside [0.20, 0.40] m or p95 > 0.60 m prints ALARM (nothing is tuned because of it).
"""
import argparse
import json
import math
import os
import sys

import numpy as np

ALARM_MEDIAN = (0.20, 0.40)
ALARM_P95 = 0.60


def match_samples(samples, gt, kinds, match_dist=0.5):
    """samples: list of (t, track_id, x, y, radius); gt: {agent_id: (t array, xy array (n,2))}; kinds: {agent_id: kind}.
    Returns {kind: {"r": [radius...], "ids": set(track ids)}} over the samples whose nearest GT agent (at the sample time) is within
    match_dist; the sample counts for that agent's kind."""
    out = {}
    if not samples or not gt:
        return out
    ids = sorted(gt)
    for t, tid, x, y, r in samples:
        best, best_d = None, match_dist
        for i in ids:
            gt_t, gt_xy = gt[i]
            if t < gt_t[0] - 0.5 or t > gt_t[-1] + 0.5:
                continue
            d = math.hypot(x - float(np.interp(t, gt_t, gt_xy[:, 0])), y - float(np.interp(t, gt_t, gt_xy[:, 1])))
            if d <= best_d:
                best, best_d = i, d
        if best is not None:
            o = out.setdefault(kinds.get(best, "person"), {"r": [], "ids": set()})
            o["r"].append(float(r)); o["ids"].add(int(tid))
    return out


def summarize(matched):
    """{kind: {"n", "n_ids", "median", "p5", "p95"}} from match_samples output."""
    s = {}
    for k, v in sorted(matched.items()):
        r = np.asarray(v["r"], dtype=float)
        s[k] = {"n": int(r.size), "n_ids": len(v["ids"]), "median": float(np.median(r)), "p5": float(np.percentile(r, 5)),
                "p95": float(np.percentile(r, 95))}
    return s


def alarm_line(frontend, source, stats):
    """The report.md 3b alarm check on the person radius of one front end / source. Returns a one-line string."""
    p = stats.get("person")
    if not p or p["n"] == 0:
        return "%-5s %-9s person: no matched samples (check not possible)" % (frontend, source)
    bad = []
    if not (ALARM_MEDIAN[0] <= p["median"] <= ALARM_MEDIAN[1]):
        bad.append("median %.3f outside [%.2f, %.2f]" % (p["median"], ALARM_MEDIAN[0], ALARM_MEDIAN[1]))
    if p["p95"] > ALARM_P95:
        bad.append("p95 %.3f > %.2f" % (p["p95"], ALARM_P95))
    return "%-5s %-9s person n=%d median %.3f p5 %.3f p95 %.3f -> %s" % (
        frontend, source, p["n"], p["median"], p["p5"], p["p95"], ("ALARM: " + "; ".join(bad)) if bad else "ok")


def read_run(run_dir, source, config_radius):
    """(samples, gt, kinds, frontend) from a run dir. Needs rosbag + PyYAML."""
    import rosbag
    import yaml
    bag_path = os.path.join(run_dir, "raw.bag")
    fe_path = os.path.join(run_dir, "frontend.txt")
    frontend = open(fe_path).read().strip().split("+")[0] if os.path.exists(fe_path) else "scot"   # "<name>+diag_gtfilter" = a --diag-gtfilter run
    scene = yaml.safe_load(open(os.path.join(run_dir, "scene.yaml")))
    kinds = {int(p["id"]): str(p.get("kind", "person") or "person") for p in scene.get("pedestrians", []) or []}
    tracks_topic = "/scot/tracks" if frontend == "scot" else "/frontend/tracks"
    topic = "/doa_obstacles_tmpc" if source == "obstacles" else tracks_topic
    gt_rows, samples, t_go = {}, [], None
    with rosbag.Bag(bag_path) as bag:
        for tp, m, t in bag.read_messages(topics=["/scot_arena/goal", "/pedsim_simulator/simulated_agents", topic]):
            ts = m.header.stamp.to_sec() if hasattr(m, "header") else t.to_sec()
            if tp == "/scot_arena/goal":
                t_go = ts if t_go is None else min(t_go, ts)
            elif tp == "/pedsim_simulator/simulated_agents":
                for s in m.agent_states:
                    if s.id.startswith("ped") and s.id[3:].isdigit():
                        gt_rows.setdefault(int(s.id[3:]), []).append((ts, s.pose.position.x, s.pose.position.y))
            elif source == "obstacles":
                for o in m.obstacles:
                    r = float(getattr(o, "radius", 0.0))
                    samples.append((ts, o.id, o.pose.position.x, o.pose.position.y, r if r > 0 else config_radius))
            else:
                for k in m.tracks:
                    if k.modes:
                        samples.append((ts, k.id, k.modes[0].x[0], k.modes[0].x[1], float(k.radius)))
    if t_go is not None:
        samples = [s for s in samples if s[0] >= t_go]
    gt = {}
    for i, rows in gt_rows.items():
        a = np.array(sorted(rows))
        gt[i] = (a[:, 0], a[:, 1:3])
    return samples, gt, kinds, frontend


def config_radius_of(run_dir, default=0.3):
    p = os.path.join(run_dir, "radii.txt")
    if os.path.exists(p):
        for tok in open(p).read().split():
            if tok.startswith("obstacle_radius_planner="):
                try:
                    return float(tok.split("=")[1])
                except ValueError:
                    pass
    return default


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dirs", nargs="+")
    ap.add_argument("--source", default="both", choices=["obstacles", "tracks", "both"])
    ap.add_argument("--match-dist", type=float, default=0.5)
    ap.add_argument("--json", default=None)
    a = ap.parse_args(argv)
    res = {}
    for rd in a.run_dirs:
        for src in (["obstacles", "tracks"] if a.source == "both" else [a.source]):
            samples, gt, kinds, fe = read_run(rd, src, config_radius_of(rd))
            st = summarize(match_samples(samples, gt, kinds, a.match_dist))
            res["%s|%s|%s" % (rd, fe, src)] = st
            print("run %s frontend %s source %s: %d samples, %d GT agents" % (rd, fe, src, len(samples), len(gt)))
            for k, v in st.items():
                print("  kind %-7s n=%-5d ids=%-3d median %.3f  p5 %.3f  p95 %.3f" % (k, v["n"], v["n_ids"], v["median"], v["p5"], v["p95"]))
            print(alarm_line(fe, src, st))
    if a.json:
        json.dump(res, open(a.json, "w"), indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
