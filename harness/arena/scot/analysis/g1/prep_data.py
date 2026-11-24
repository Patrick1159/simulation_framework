#!/usr/bin/env python3
"""omen host: select ONE valid run per (episode, variant E|C) from the G1 phase-2 queues (g1p2 + g1p2c reruns; preference: original, retry1, rerun 2),
copy its 4 replay inputs to ~/SCOT/scratch/g1_data/csv/p2-<episode>-<E|C>/ and write runs_all.txt = old 34 streams + the selected runs.
The -R repeats (run-to-run spread) are NOT part of the G1 / existence stream set.   usage: prep_data.py"""
import glob, json, os, re, shutil
R = os.path.expanduser("~/SCOT/runs"); D = os.path.expanduser("~/SCOT/scratch/g1_data")
old = [l.split()[0] for l in open(os.path.join(D, "runs_old.txt"))] if os.path.exists(os.path.join(D, "runs_old.txt")) else sorted(d for d in os.listdir(os.path.join(D, "csv")) if not d.startswith("p2-"))
open(os.path.join(D, "runs_old.txt"), "w").write("\n".join(o + " -" for o in old) + "\n")
cand = {}
for rd in sorted(glob.glob(os.path.join(R, "q-g1p2*-20261108-*", "data", "*", "scot_v2", "run_*"))):
    rid = rd.split(os.sep + "data" + os.sep)[0].split(os.sep)[-1]
    suf = re.sub(r"^q-g1p2c?-20261108-", "", rid)
    m = re.match(r"^(.*)-([ECR])(2?)(-retry\d)?$", suf)
    if not m or m.group(2) == "R":
        continue
    ep, v, two, retry = m.group(1), m.group(2), m.group(3), m.group(4)
    try:
        pm = json.load(open(os.path.join(rd, "planning_metrics.json")))
    except Exception:
        continue
    if not pm.get("valid"):
        continue
    pref = (1 if two else 0, 1 if retry else 0)
    cand.setdefault((ep, v), []).append((pref, rid, rd))
rows = []
for (ep, v), lst in sorted(cand.items()):
    pref, rid, rd = sorted(lst)[0]
    name = "p2-%s-%s" % (ep, v)
    os.makedirs(os.path.join(D, "csv", name), exist_ok=True)
    for f in ("detections", "camera_optical", "gt", "camera"):
        shutil.copy(os.path.join(rd, "csv", f + ".csv"), os.path.join(D, "csv", name, f + ".csv"))
    rows.append("%s %s" % (name, rd))
with open(os.path.join(D, "runs_all.txt"), "w") as f:
    f.write("\n".join(o + " -" for o in old) + "\n" + "\n".join(rows) + "\n")
print("old", len(old), "new", len(rows))
