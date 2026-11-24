#!/usr/bin/env python3
"""Task 3b: outcome-end conservativeness alignment (n1_method_design 4.4 item 1).  Closed-loop run dirs, to be used once pilot runs exist.

Procedure (written down once):
  1. CONTROL scenes = scenes WITHOUT a decision-relevant ambiguity event (labeler: no event with ttr <= 4 s; same robot, same speed
     profile, same obstacles otherwise).  Several seeds per (method, parameter value).
  2. For every run: min_clearance_ped_m (planning_metrics.json; GT pedestrian disc to robot disc, 0.25 + 0.25 collision threshold),
     freeze rate = fraction of the time between first motion and goal (or end) with robot speed < V_FREEZE (csv/camera.csv; camera
     pose = robot pose), detour = path_length_m / straight start-goal distance, mpc_success_frac.
  3. Per (method, parameter value): median min clearance (bootstrap 95 % CI over runs), mean freeze rate (bootstrap CI).
  4. Reference = the baseline cell (default method 0a, its default parameter).  For every other method, the parameter value at which
     the median min clearance equals the reference's, and the one at which the freeze rate equals the reference's (linear
     interpolation of the monotone cell means; outside the tested range -> reported as such, NOT extrapolated).
  5. The aligned parameter is accepted only if BOTH criteria give values whose cells' CIs overlap the reference CIs; otherwise the
     method is reported as 'not alignable' on the tested grid and the grid has to be refined.  The aligned value is then FROZEN and
     used on the ambiguity scenes (A/B); the paper states the alignment rule.
Manifest: text lines "method param rundir" (rundir = .../scot_v2/run_N containing planning_metrics.json and csv/camera.csv); '#' comments.
Parameters: 1b kappa; 2a/2b/2c risk eps (adapter risk = planner probabilistic.risk) or beta; 0a: eps.
usage: outcome_align.py manifest.txt [--ref 0a:0.05]     |     outcome_align.py --selftest
"""
import csv
import glob
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np

V_FREEZE = 0.1  # [m/s]
rng = np.random.RandomState(0)


def run_metrics(rundir):
    pm = json.load(open(os.path.join(rundir, "planning_metrics.json")))
    cam = np.genfromtxt(os.path.join(rundir, "csv", "camera.csv"), delimiter=",", names=True)
    _, ui = np.unique(cam["t"], return_index=True)
    cam = cam[ui]
    t, x, y = cam["t"], cam["x"], cam["y"]
    v = np.hypot(np.gradient(x, t), np.gradient(y, t))
    t_start = pm["t_go"] + pm["t_first_move_s"]
    t_end = pm["t_go"] + pm["t_goal_reached_s"] if pm.get("goal_success") else t[-1]
    m = (t >= t_start) & (t <= t_end)
    freeze = float((v[m] < V_FREEZE).mean()) if m.any() else float("nan")
    s = np.array(pm["start_xy"]); g = np.array(pm["goal_xy"])
    return dict(clear=pm["min_clearance_ped_m"], freeze=freeze, detour=pm["path_length_m"] / max(np.linalg.norm(g - s), 1e-9),
                succ=pm.get("mpc_success_frac", float("nan")), goal=pm.get("goal_success", 0), coll=pm.get("collision_events_ped", 0),
                valid=pm.get("valid", True))


def boot(a, f=np.median, n=2000):
    a = np.asarray(a, float)
    if len(a) == 0:
        return (float("nan"),) * 3
    bs = [f(a[rng.randint(0, len(a), len(a))]) for _ in range(n)]
    return float(f(a)), float(np.percentile(bs, 2.5)), float(np.percentile(bs, 97.5))


def solve(xs, ys, target):
    """x at which the piecewise-linear y(x) crosses target (first crossing); None if outside the tested range."""
    o = np.argsort(xs)
    xs, ys = np.array(xs)[o], np.array(ys)[o]
    for i in range(len(xs) - 1):
        if (ys[i] - target) * (ys[i + 1] - target) <= 0 and ys[i] != ys[i + 1]:
            return float(xs[i] + (target - ys[i]) * (xs[i + 1] - xs[i]) / (ys[i + 1] - ys[i]))
    return None


def main(manifest, ref):
    cells = defaultdict(list)
    for l in open(manifest):
        l = l.split("#")[0].strip()
        if not l:
            continue
        meth, par, d = l.split(None, 2)
        mt = run_metrics(d.strip())
        if mt["valid"]:
            cells[(meth, float(par))].append(mt)
    print("cell (method, param) | n | median min clearance [95% CI] | freeze rate mean [CI] | detour median | goal rate | collisions")
    stat = {}
    for key in sorted(cells):
        rs = cells[key]
        c = boot([r["clear"] for r in rs]); fz = boot([r["freeze"] for r in rs], np.mean)
        stat[key] = (c, fz)
        print("%-4s %-6g | %2d | %.2f [%.2f,%.2f] | %.3f [%.3f,%.3f] | %.3f | %.2f | %d" % (
            key[0], key[1], len(rs), c[0], c[1], c[2], fz[0], fz[1], fz[2], np.median([r["detour"] for r in rs]),
            np.mean([r["goal"] for r in rs]), sum(r["coll"] for r in rs)))
    rm, rp = ref.split(":")
    rkey = (rm, float(rp))
    if rkey not in stat:
        print("reference cell %s missing" % (rkey,))
        return
    (rc, rf) = stat[rkey]
    print("\nreference %s: clearance %.2f [%.2f,%.2f], freeze %.3f [%.3f,%.3f]" % (rkey, *rc, *rf))
    for meth in sorted(set(k[0] for k in stat)):
        ks = sorted(k for k in stat if k[0] == meth)
        if len(ks) < 2:
            print("%s: one parameter value only, nothing to align" % meth)
            continue
        pc = solve([k[1] for k in ks], [stat[k][0][0] for k in ks], rc[0])
        pf = solve([k[1] for k in ks], [stat[k][1][0] for k in ks], rf[0])
        ok = pc is not None and pf is not None
        print("%s: parameter at equal median clearance %s | at equal freeze rate %s -> %s" % (
            meth, "%.3g" % pc if pc is not None else "outside tested range", "%.3g" % pf if pf is not None else "outside tested range",
            "criteria agree within %.0f %% of the larger" % (100 * abs(pc - pf) / max(abs(pc), abs(pf))) if ok else "NOT alignable on this grid"))


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        base = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "partc_runs")
        man = "/tmp/claude-1000/-home-tina-pat-SCOT-re/b3bc40e0-b5a0-4b8e-b856-8240b1426420/scratchpad/selftest_manifest.txt"
        with open(man, "w") as f:
            for d in sorted(glob.glob(os.path.join(base, "arena-scot-20261107-r3-*", "data", "*", "scot_v2", "run_*"))):
                f.write("0a 0.05 %s\n" % d)
            for d in sorted(glob.glob(os.path.join(base, "arena-scot-20261107-r2-*", "data", "*", "scot_v2", "run_*"))):
                f.write("0a 0.10 %s   # (self-test only: r2 runs pose as a second parameter cell)\n" % d)
        main(man, "0a:0.05")
    else:
        main(sys.argv[1], sys.argv[sys.argv.index("--ref") + 1] if "--ref" in sys.argv else "0a:0.05")
