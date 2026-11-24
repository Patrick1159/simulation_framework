#!/usr/bin/env python3
"""bf_to_scorer.py <run_dir> [<run_dir> ...] [--out-root DIR]

Convert the native-logger CSVs of a replayed run (<run_dir>/baselines/{dodt,fapp}_native.csv) to the scorer format of
SCOT_re/.planning/2026-11-06-n1-impl/baseline_failrate (score.py load_baseline):
    t,track_id,x,y,vx,vy,P00..P33,published,matched,wx,wy
Output: <run_dir>/baselines/scorer/{dodt,fapp}_native.csv, or with --out-root DIR:
        DIR/tracks/{dodt,fapp}_native/<run_dir name>.csv  (the layout score.py reads from $BF_OUT)

DODT : the native CSV holds exactly the dynamic boxes getDynamicObstacles() returned -> published = 1, matched = 1
       (DODT drops unmatched histories at once, a published box is always a continuing or just-created track).
       P = nan (DODT exports no covariance).  wx, wy = box widths WITHOUT robot size (the scorer adds D_ROBOT).
FAPP : one row per tracker per callback (incl. trackers erased in that callback); published = matched (FAPP's /states only
       carries trackers updated in that callback); P = nan; wx = wy = 0 (FAPP publishes size 0).
Times are sim time (bag time), the same clock as csv/gt.csv.
"""
import argparse
import csv
import os
import sys

NAN = "nan"
PCOLS = ["P%d%d" % (i, j) for i in range(4) for j in range(4)]
HEADER = ["t", "track_id", "x", "y", "vx", "vy"] + PCOLS + ["published", "matched", "wx", "wy"]
PNAN = ",".join([NAN] * 16)


def conv_dodt(src, dst):
    n = 0
    with open(src) as f, open(dst, "w") as g:
        g.write(",".join(HEADER) + "\n")
        for r in csv.DictReader(f):
            g.write("%s,%s,%s,%s,%s,%s,%s,1,1,%s,%s\n" % (r["t"], r["track_id"], r["x"], r["y"], r["vx"], r["vy"], PNAN,
                                                          r["wx"], r["wy"]))
            n += 1
    return n


def conv_fapp(src, dst):
    n = 0
    with open(src) as f, open(dst, "w") as g:
        g.write(",".join(HEADER) + "\n")
        for r in csv.DictReader(f):
            m = int(r["matched"])
            g.write("%s,%s,%s,%s,%s,%s,%s,%d,%d,0,0\n" % (r["t"], r["track_id"], r["x"], r["y"], r["vx"], r["vy"], PNAN, m, m))
            n += 1
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--out-root", default=None)
    a = ap.parse_args()
    for rd in a.runs:
        rd = rd.rstrip("/")
        name = os.path.basename(rd)
        for sysname, fn in (("dodt", conv_dodt), ("fapp", conv_fapp)):
            src = os.path.join(rd, "baselines", sysname + "_native.csv")
            if not os.path.exists(src):
                print("skip (no %s): %s" % (sysname, rd), file=sys.stderr)
                continue
            if a.out_root:
                dst = os.path.join(a.out_root, "tracks", sysname + "_native", name + ".csv")
            else:
                dst = os.path.join(rd, "baselines", "scorer", sysname + "_native.csv")
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            print("%s %s: %d rows -> %s" % (name, sysname, fn(src, dst), dst))


if __name__ == "__main__":
    main()
