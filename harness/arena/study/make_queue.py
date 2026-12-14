#!/usr/bin/env python3
"""The queue generator of the full batch: one line per (scene, front end) for run_queue_arena_par.sh, built on make_scenes.py --args.

  python3 make_queue.py [--cell KEY,...] [--seeds 5,6] [--arms gt,scot,dodt,fapp] [--date 20261130] [--prefix fb] [--ablation box|norematch --tag nopt] > queue.txt

Replaces .planning/2026-11-30-fullbatch/make_queue_fb.py (omen scratch/fb/make_queue_fb.py). That script found scenes in the build directories on omen;
the scene set is now scenes/fb described by fb_cells.yaml (make_scenes.py), so the cells, seeds and per-scene arguments come from there. Order is the
old one: cells sorted by (family, matrix cell [+ _id]), then seed rank round-robin over the cells (rank 0 of every cell, then rank 1, ...), so a
partial batch stays balanced; per scene the arms in --arms order.
Line = "<prefix>-<cell key>-s<seed>-<arm>-<date> <run_args of make_scenes> --export-level det --ref-path astar --vref 1.2 --lighting lit <arm args> --no-process".
Arm args: gt = "--frontend gt --rec-rgb" (the 11-29 rule); scot = "--frontend scot" with NO --scot-arg list (the parameters are the launch defaults of the
SCOT tree; the old generator's 8-argument list is dropped); dodt / dodtl / fapp = "--frontend <arm>".
Ablation rows (SCOT arm only, the other args = the batch SCOT; the id gets the row tag: <prefix>-<key>-s<seed>-<tag>-scot-<date>):
  --ablation box        row 1: --scot-arg segfirst_tracker:=box --scot-arg segfirst_box_vel:=kf  (extra switches: --scot-arg K:=V, repeatable; the
                        box-tracker parameters q / r / sigma_v0 are the tuned defaults of the SCOT tree's boxtrack.py)
  --ablation norematch  row 3: --frontend scot_norematch (arena_no_rematch.yaml = the re-match arm without the re-match block)
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import make_scenes as MS  # noqa: E402

COMMON = "--export-level det --ref-path astar --vref 1.2 --lighting lit"
ARMS = {"gt": "--frontend gt --rec-rgb", "scot": "--frontend scot", "dodt": "--frontend dodt", "dodtl": "--frontend dodtl", "fapp": "--frontend fapp"}
ABLATIONS = {"box": ("--frontend scot", ["segfirst_tracker:=box", "segfirst_box_vel:=kf"]),
             "norematch": ("--frontend scot_norematch", [])}


def fam_cell(e):
    """Sort key of the old generator: (family tag, matrix cell [+ '_id'])."""
    return (e["key"].split("-")[0], e["cell"] + ("_id" if e.get("skin_mode") == "identical" else ""))


def lines(arms, date, prefix="fb", cell_keys=None, seeds=None, ablation=None, tag="", extra_args=(), set_file=MS.SET_FILE, scene_root="/scripts/scenes/fb"):
    cells, mxs, _ = MS.load_set(set_file)
    if cell_keys:
        cells = [c for c in cells if c["key"] in cell_keys]
    cells = sorted(cells, key=fam_cell)
    per = [[(e, s) for s in sorted(e["seeds"]) if not seeds or s in seeds] for e in cells]
    out, rank = [], 0
    while any(len(p) > rank for p in per):
        for p in per:
            if len(p) <= rank:
                continue
            e, s = p[rank]
            head, rest = MS.run_args(e, s, mxs, scene_root).split(" ", 1)      # "<key>-s<seed>", "--scene ..."
            if ablation:
                fe, sargs = ABLATIONS[ablation]
                sargs = list(sargs) + list(extra_args)
                a = fe + " --no-process" + "".join(" --scot-arg " + x for x in sargs)    # the order of the 12-02 ablation queues
                out.append("%s-%s-%s-scot-%s %s %s %s" % (prefix, head, tag, date, rest, COMMON, a))
                continue
            for arm in arms:
                a = ARMS[arm] + ("".join(" --scot-arg " + x for x in extra_args) if arm == "scot" else "")
                out.append("%s-%s-%s-%s %s %s %s --no-process" % (prefix, head, arm, date, rest, COMMON, a))
        rank += 1
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--arms", default="gt,scot,dodt,fapp")
    ap.add_argument("--date", default="20261130", help="date tag at the end of every run id (never reuse a run id)")
    ap.add_argument("--prefix", default="fb")
    ap.add_argument("--cell", default="", help="comma-separated cell keys (default: all)")
    ap.add_argument("--seeds", default="")
    ap.add_argument("--ablation", choices=sorted(ABLATIONS), default="")
    ap.add_argument("--tag", default="", help="ablation row tag in the run id (required with --ablation)")
    ap.add_argument("--scot-arg", action="append", default=[], help="K:=V added to every SCOT line (repeatable)")
    ap.add_argument("--set", default=MS.SET_FILE)
    a = ap.parse_args(argv)
    if a.ablation and not a.tag:
        ap.error("--ablation needs --tag")
    arms = [x for x in a.arms.split(",") if x]
    bad = [x for x in arms if x not in ARMS]
    if bad:
        ap.error("unknown arm(s): %s (known: %s)" % (",".join(bad), ",".join(ARMS)))
    keys = [k for k in a.cell.split(",") if k]
    seeds = {int(s) for s in a.seeds.split(",") if s}
    for l in lines(arms, a.date, a.prefix, keys, seeds, a.ablation, a.tag, a.scot_arg, a.set):
        print(l)
    return 0


if __name__ == "__main__":
    sys.exit(main())
