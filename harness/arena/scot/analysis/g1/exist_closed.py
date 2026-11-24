#!/usr/bin/env python3
"""Closed-loop existence evaluation E (export_variant existence) vs C (confirmed) paired per episode.
usage: exist_closed.py RUNS_ROOT TAG        runs: q-<TAG>-<map>-s<seed>-{E,C}; needs planning_metrics.json, tracking_metrics.json,
       exports.csv (bag_exports.py: /doa_obstacles_tmpc) and csv/gt.csv.
Per run: goal, time, ped / static clearance, collisions (total, ped-induced, robot-moving), MPC success, time-to-planner per pedestrian
(tracking_metrics latency_chain lat_planner_obstacle_s), false exports = exported obstacle rows with no GT pedestrian within 1.0 m (rows,
distinct episodes of >= 0.3 s, min distance to the robot at those rows is not computed here).  Output: a csv of runs + a paired summary."""
import csv, glob, json, os, sys
import numpy as np

import re
root, tag = sys.argv[1], sys.argv[2]      # tag = glob of the queue tags, e.g. 'g1p2*-20261108' (g1p2 + g1p2c reruns)
R = {}; CAND = {}
for rd in sorted(glob.glob(os.path.join(root, "q-%s-*" % tag, "data", "*", "scot_v2", "run_*"))):
    rid = rd.split(os.sep + "data" + os.sep)[0].split(os.sep)[-1]
    suf = re.sub(r"^q-g1p2c?-20261108-", "", rid)
    m = re.match(r"^(.*)-([ECR])(2?)(-retry\d)?$", suf)
    if not m:
        continue
    ep, v, two, retry = m.group(1), m.group(2), m.group(3), m.group(4)
    pmf = os.path.join(rd, "planning_metrics.json")
    ok = os.path.exists(pmf) and json.load(open(pmf)).get("valid")
    CAND.setdefault((ep, v), []).append(((0 if ok else 1, 1 if two else 0, 1 if retry else 0), rd))
for (ep, v), lst in CAND.items():
    rd = sorted(lst)[0][1]
    pm = json.load(open(os.path.join(rd, "planning_metrics.json"))) if os.path.exists(os.path.join(rd, "planning_metrics.json")) else {}
    tm = json.load(open(os.path.join(rd, "tracking_metrics.json"))) if os.path.exists(os.path.join(rd, "tracking_metrics.json")) else {}
    lc = tm.get("latency_chain") or {}
    lat = {int(k): x.get("lat_planner_obstacle_s") for k, x in lc.items()}
    gt = np.genfromtxt(os.path.join(rd, "csv", "gt.csv"), delimiter=",", names=True)
    t_go = pm.get("t_go")
    fe_rows = fe_eps = n_rows = 0; fe_dur = 0.0; min_gt_t = None
    ex_path = os.path.join(rd, "exports.csv")
    if os.path.exists(ex_path):
        ex = np.genfromtxt(ex_path, delimiter=",", names=True)
        ex = ex[np.isfinite(ex["x"])]
        if t_go is not None:
            ex = ex[ex["t"] >= t_go]
        ts = np.unique(np.round(gt["t"], 3))
        bad_t = []
        for t in np.unique(ex["t"]):
            e = ex[ex["t"] == t]
            j = np.argmin(np.abs(gt["t"] - t)) if len(gt) else 0
            g = gt[np.abs(gt["t"] - gt["t"][j]) < 1e-6]
            for r in e:
                n_rows += 1
                d = np.min(np.hypot(g["x"] - r["x"], g["y"] - r["y"])) if len(g) else 9.0
                if d > 1.0:
                    fe_rows += 1; bad_t.append(t)
        if bad_t:
            bad_t = np.array(sorted(set(bad_t))); gaps = np.diff(bad_t) > 0.5
            fe_eps = 1 + int(gaps.sum()); fe_dur = float(len(bad_t) * np.median(np.diff(np.unique(ex["t"]))) if len(np.unique(ex["t"])) > 1 else 0)
    R[(ep, v)] = dict(ep=ep, v=v, goal=pm.get("goal_success"), t_goal=pm.get("time_to_goal_s"), path=pm.get("path_length_m"),
                      clr_ped=pm.get("min_clearance_ped_m"), clr_static=pm.get("min_clearance_static_m"), coll=pm.get("collision_events_ped"),
                      coll_ind=pm.get("collisions_ped_induced"), coll_mov=pm.get("collisions_robot_moving"), coll_st=pm.get("collision_events_static"),
                      mpc=pm.get("mpc_success_frac"), valid=pm.get("valid"), lat=lat, fe_rows=fe_rows, fe_eps=fe_eps, n_rows=n_rows, fe_dur=fe_dur)
eps = sorted({k[0] for k in R})
out = os.path.join(root, "exist_closed_%s.csv" % tag)
rows = []
for e in eps:
    for v in "EC":
        r = R.get((e, v))
        if r:
            rr = {k: x for k, x in r.items() if k != "lat"}; rr["lat_med"] = float(np.nanmedian([x for x in r["lat"].values() if x is not None])) if any(x is not None for x in r["lat"].values()) else None
            rows.append(rr)
with open(out, "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); [w.writerow(r) for r in rows]
print("wrote", out, len(rows))
pairs = [(R[(e, "E")], R[(e, "C")]) for e in eps if (e, "E") in R and (e, "C") in R and R[(e, "E")]["valid"] and R[(e, "C")]["valid"]]
print("paired valid episodes: %d of %d" % (len(pairs), len(eps)))
def col(k): return np.array([[a[k] if a[k] is not None else np.nan, b[k] if b[k] is not None else np.nan] for a, b in pairs], float)
for k, lab in (("goal", "goal reached"), ("t_goal", "time to goal [s]"), ("path", "path length [m]"), ("clr_ped", "min ped clearance [m]"), ("clr_static", "min static clearance [m]"),
               ("coll", "ped collisions"), ("coll_ind", "ped-induced"), ("coll_mov", "robot-moving"), ("coll_st", "static collisions"), ("mpc", "MPC success"),
               ("fe_rows", "false-export rows"), ("fe_eps", "false-export episodes")):
    m = col(k); ok = np.isfinite(m).all(1); m = m[ok]
    if not len(m): continue
    d = m[:, 0] - m[:, 1]
    rng = np.random.default_rng(0); bs = [np.mean(d[rng.integers(0, len(d), len(d))]) for _ in range(4000)]
    print("%-26s E mean %.3f  C mean %.3f | paired diff E-C %+.3f [95%% bootstrap %+.3f,%+.3f] (n=%d, discordant %d)" % (lab, m[:, 0].mean(), m[:, 1].mean(), d.mean(), *np.percentile(bs, [2.5, 97.5]), len(d), int((np.abs(d) > 1e-9).sum())))
# time to planner per pedestrian, paired by pedestrian id
dl = []
for a, b in pairs:
    for pid in set(a["lat"]) & set(b["lat"]):
        if a["lat"][pid] is not None and b["lat"][pid] is not None:
            dl.append((a["lat"][pid], b["lat"][pid]))
if dl:
    d = np.array(dl); print("time-to-planner per pedestrian (n=%d): E median %.2f  C median %.2f  median paired diff %+.3f s; |diff| > 0.5 s in %d" % (len(d), np.median(d[:, 0]), np.median(d[:, 1]), np.median(d[:, 0] - d[:, 1]), int((np.abs(d[:, 0] - d[:, 1]) > 0.5).sum())))
# run-to-run spread reference: none available for identical conditions in this design -> report |diff| scale vs between-episode SD
for k in ("t_goal", "clr_ped"):
    m = col(k); ok = np.isfinite(m).all(1); m = m[ok]
    if len(m) > 3:
        print("%s: SD of paired differences %.3f vs SD between episodes %.3f (E)" % (k, np.std(m[:, 0] - m[:, 1], ddof=1), np.std(m[:, 0], ddof=1)))
# run-to-run spread: the 12 episodes with a repeat of E (suffix -R, same scene, same variant, new run; 'sim is not bit-exact')
sp = [(R[(e, "E")], R[(e, "R")]) for e in eps if (e, "E") in R and (e, "R") in R and R[(e, "E")]["valid"] and R[(e, "R")]["valid"]]
print("\nrun-to-run spread (E vs its own repeat R, n=%d valid pairs)" % len(sp))
for k, lab in (("goal", "goal reached"), ("t_goal", "time to goal [s]"), ("clr_ped", "min ped clearance [m]"), ("coll", "ped collisions"), ("mpc", "MPC success")):
    m = np.array([[a[k] if a[k] is not None else np.nan, b[k] if b[k] is not None else np.nan] for a, b in sp], float); m = m[np.isfinite(m).all(1)]
    if len(m): print("%-24s mean |E-R| %.3f  SD of (E-R) %.3f  discordant %d / %d" % (lab, np.abs(m[:, 0] - m[:, 1]).mean(), np.std(m[:, 0] - m[:, 1], ddof=1) if len(m) > 1 else float("nan"), int((np.abs(m[:, 0] - m[:, 1]) > 1e-9).sum()), len(m)))
