#!/usr/bin/env python3
"""mini_summary.py <runs_dir> <expected.csv> <run-id>...: table of the mini batch, one row per episode, next to the value of the same
scene and front end in the paper's batch (expected.csv). Standard library only.

success = planning_metrics.json `success` (goal reached with zero pedestrian collisions, the batch's definition, written by arena_metrics.py); coverage = share of the frames in which a moving
pedestrian is in the camera's view (87 deg, <= 7 m) and a planner obstacle lies within 1 m of it (coverage.py); IDF1 over all published
tracks against the scripted ground truth. One episode per scene and front end is a single sample: a re-run of the same scene can
flip success when the robot passes a pedestrian at a small margin, so a single differing row is not a failed reproduction."""
import csv, glob, json, os, re, sys

runs, exp_csv, ids = sys.argv[1], sys.argv[2], sys.argv[3:]
exp = {}
if os.path.isfile(exp_csv):
    for r in csv.DictReader(l for l in open(exp_csv) if not l.startswith("#")):
        exp[(r["scene"], r["fe"])] = r


def load(p):
    return json.load(open(p)) if os.path.isfile(p) else {}


def f(x, fmt="{:.2f}"):
    return "-" if x in (None, "", "nan") else fmt.format(float(x))


rows = []
for rid in ids:
    m = re.match(r"mini-.+?-(easy|mid|hard)-(gt|scot|dodtl|dodt|fapp)(r?)$", rid)
    if not m:
        continue
    scene, fe = m.group(1), m.group(2)
    E = os.path.join(runs, rid, "episode")
    p, t, c = load(E + "/planning_metrics.json"), load(E + "/tracking_metrics.json"), load(E + "/coverage.json")
    reached = int(bool(p.get("goal_success"))); coll = int(p.get("collision_events_ped") or 0)
    cov = c["cov_n"] / c["mov_n"] if c.get("mov_n") else None
    r = dict(scene=scene, fe=fe, valid=p.get("valid"), success=int(p["success"]) if p else None, coll_ped=coll if p else None,
             min_clear_m=p.get("min_clearance_ped_m"), ttg_s=p.get("time_to_goal_s") if reached else None,
             idf1=(t.get("mot_all_published") or {}).get("idf1"), coverage=cov, run=rid)
    rows.append(r)

NAME = {"gt": "GT (camera-limited)", "scot": "SCOT", "dodt": "DODT", "dodtl": "DODT-L", "fapp": "FAPP"}
hdr = f"{'scene':6} {'front end':20} {'valid':5} {'success':>9} {'ped coll':>9} {'min clear m':>12} {'IDF1':>11} {'coverage':>11}"
print("this run (paper's batch in brackets; '-' = no value)\n" + hdr + "\n" + "-" * len(hdr))
for r in rows:
    e = exp.get((r["scene"], r["fe"]), {})
    print(f"{r['scene']:6} {NAME[r['fe']]:20} {str(r['valid']):5} "
          f"{f(r['success'], '{:.0f}'):>3} ({f(e.get('success'), '{:.0f}'):>1}) {f(r['coll_ped'], '{:.0f}'):>3} ({f(e.get('coll_ped'), '{:.0f}'):>1}) "
          f"{f(r['min_clear_m']):>5} ({f(e.get('min_clear_m')):>5}) {f(r['idf1']):>4} ({f(e.get('idf1')):>4}) {f(r['coverage']):>4} ({f(e.get('coverage')):>4})")
ok = [r for r in rows if r["valid"]]
if ok:
    print(f"\n{len(ok)}/{len(rows)} valid episodes; success {sum(r['success'] for r in ok)}/{len(ok)}")
out = os.path.join(runs, "mini_results.csv")
with open(out, "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0]) if rows else ["run"]); w.writeheader(); w.writerows(rows)
print(f"rows written to {out}")
