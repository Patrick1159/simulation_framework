#!/usr/bin/env python3
"""The scene generator CLI: builds the scenes/fb set (60 cells, 387 scenes) described by fb_cells.yaml.

  $SCOT_PY make_scenes.py --all --out DIR [--jobs N] [--timeout S] [--check]
  $SCOT_PY make_scenes.py --cell A4-M1I7c,base-M1I1lowS1 --out DIR [--seeds 5,6] [--check]
  $SCOT_PY make_scenes.py --args (--all | --cell KEY) [--scene-root /scripts/scenes/fb]     # per-scene arena_scot_run.sh arguments, no build

The bytes of a scene depend on the numpy major version (measured: 12 of the 118 base scenes and 19 of the 22 B scenes change between numpy 1.x
and 2.x). Each profile therefore names the numpy major its scenes are built with (fb_cells.yaml `numpy_major`): the extended cells (A, B, C) are built
inside the scot-arena:noetic image ($SCOT_PY, numpy 1.x), the base cells in a python with numpy 2.x (the build env: python 3.12, numpy 2.5.4,
scipy 1.18.1). Cells whose profile needs the other numpy are skipped with a SKIPPED line (exit 3), so the full set takes one run in each environment;
--check then proves every built file against scenes/fb/MANIFEST.md5.
Output: DIR/<key>/study1_<cell>_s<seed>[_id].yaml, the layout of scenes/fb. --out may be scenes/fb itself (the files are rewritten with the same bytes).
Each scene is one (profile, cell, cell-key overrides, seed) build job of make_study_scenes.build_job; identical-skin cells reuse the build of their
distinct twin; an S2 cell builds its S1 partner first (the S2 job reads it from disk). Jobs have no timeout by default: every job ends after its matrix
`outer_attempts`, and a timeout would only drop scenes, never change one.
"""
import os
for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_k, "1")
import argparse
import concurrent.futures as cf
import copy
import hashlib
import multiprocessing as mp
import shutil
import sys
import tempfile
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import study_common as C                     # noqa: E402
import make_study_scenes as M                # noqa: E402

SET_FILE = os.path.join(HERE, "fb_cells.yaml")
FB_DIR = os.path.join(C.SCOT, "scenes", "fb")
MANIFEST = "MANIFEST.md5"


def load_set(path=SET_FILE):
    s = yaml.safe_load(open(path))
    mxs = {k: C.load_matrix(os.path.join(os.path.dirname(path), v)) for k, v in s["profiles"].items()}
    keys = [c["key"] for c in s["cells"]]
    assert len(keys) == len(set(keys)), "duplicate cell key"
    return s["cells"], mxs, s["numpy_major"]


def file_name(e, seed):
    return "study1_%s_s%d%s.yaml" % (e["cell"], seed, "_id" if e.get("skin_mode") == "identical" else "")


def job_key(e, seed):
    """What a build depends on: profile, matrix cell id, the cell-key overrides of this seed. Identical-skin cells share their twin's job."""
    ov = {k: e[k] for k in ("n_peds", "duration_margin_s") if k in e}
    ov.update((e.get("seed_overrides") or {}).get(seed, {}))
    return (e["profile"], e["cell"], tuple(sorted(ov.items())), seed)


def matrix_for(mxs, profile, cell_id, ov):
    mx = copy.deepcopy(mxs[profile])
    cell = mx["cell_by_id"][cell_id]
    cell.update(dict(ov))
    mx["cells"] = [cell if c["id"] == cell_id else c for c in mx["cells"]]
    return mx


def build(jobs_wanted, mxs, work, n_jobs, timeout):
    """Build every job key; S1 jobs first, then S2 jobs (which read their S1 partner from the same work dir). Returns {job key: yaml text}."""
    texts, fails = {}, []
    todo = set(jobs_wanted)
    for (prof, cid, ov, seed) in list(todo):                 # an S2 scene needs its S1 partner (same overrides, same seed) on disk
        cell = mxs[prof]["cell_by_id"][cid]
        if cell["static"] == "S2":
            todo.add((prof, cell["dyn"], ov, seed))
    for phase in ("S1", "S2"):
        ph = sorted(k for k in todo if mxs[k[0]]["cell_by_id"][k[1]]["static"] == phase)
        if not ph:
            continue
        ph.sort(key=lambda k: -int(dict(k[2]).get("n_peds", 0)))                     # largest crowds first: better packing of the pool
        args = {}
        for k in ph:
            prof, cid, ov, seed = k
            wdir = os.path.join(work, "%s_%s" % (prof, hashlib.md5(repr(ov).encode()).hexdigest()[:8]))
            args[k] = (matrix_for(mxs, prof, cid, ov), cid, seed, dict(mxs[prof]["skins"]), wdir, timeout)
        with cf.ProcessPoolExecutor(max_workers=n_jobs, mp_context=mp.get_context("spawn")) as ex:
            futs = {ex.submit(M.build_job, args[k]): k for k in ph}
            for fu in cf.as_completed(futs):
                k = futs[fu]
                r = fu.result()
                print("%-3s %-22s %-28s s%-3d %s %7.1fs %s" % (k[0], k[1], dict(k[2]) or "", k[3], "ok  " if r["ok"] else "FAIL", r.get("elapsed_s", 0),
                                                              "" if r["ok"] else r.get("error", "")[:200]), flush=True)
                if not r["ok"]:
                    fails.append((k, r.get("error", "")))
                    continue
                texts[k] = r["text"]
                p = os.path.join(args[k][4], M.scene_rel(k[1], k[3]))
                os.makedirs(os.path.dirname(p), exist_ok=True)
                open(p, "w").write(r["text"])
    return texts, fails


def read_manifest(path):
    if not os.path.exists(path):
        return {}
    return {l.split()[1]: l.split()[0] for l in open(path) if l.strip()}


def run_args(e, seed, mxs, scene_root):
    """The scene-dependent arguments of arena_scot_run.sh for one fb scene (front end, ref path, vref, lighting are the batch's, not the scene's)."""
    mx = mxs[e["profile"]]
    cell = mx["cell_by_id"][e["cell"]]
    mp_ = mx["maps"][cell["map"]]
    f = os.path.join(FB_DIR, e["key"], file_name(e, seed))
    head = {}
    for l in open(f):                                         # duration / seed are top-level keys near the head of the file: no full yaml parse
        if l.startswith(("duration:", "seed:")):
            k, v = l.split(":", 1)
            head[k] = v.strip()
        if len(head) == 2:
            break
    return "%s-s%d --scene %s/%s/%s --map %s --floor-z %s --duration %s --seed %s --start-mode %s" % (
        e["key"], seed, scene_root, e["key"], file_name(e, seed), mp_["name"], mp_["floor_z"], head["duration"], head["seed"], mx["start_mode"])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--all", action="store_true", help="every cell of the set")
    g.add_argument("--cell", default="", help="comma-separated cell keys (fb dir names)")
    ap.add_argument("--args", action="store_true", help="print the per-scene run arguments of the selected cells and stop (no build)")
    ap.add_argument("--set", default=SET_FILE)
    ap.add_argument("--seeds", default="", help="restrict to these seeds (comma-separated)")
    ap.add_argument("--out", default="", help="output dir (fb layout); required unless --args")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--timeout", type=int, default=0, help="per-job wall-clock limit [s]; 0 = none (default)")
    ap.add_argument("--check", action="store_true", help="compare every written file with scenes/fb/MANIFEST.md5; exit 1 on any difference")
    ap.add_argument("--scene-root", default="/scripts/scenes/fb", help="--args: scene path prefix as the run container sees it")
    a = ap.parse_args(argv)
    cells, mxs, np_major = load_set(a.set)
    if a.cell:
        want = a.cell.split(",")
        unknown = [k for k in want if k not in {c["key"] for c in cells}]
        if unknown:
            ap.error("unknown cell key(s): %s" % ", ".join(unknown))
        cells = [c for c in cells if c["key"] in want]
    only = {int(s) for s in a.seeds.split(",")} if a.seeds else None
    plan = [(e, s) for e in cells for s in e["seeds"] if only is None or s in only]
    if a.args:
        for e, s in plan:
            print(run_args(e, s, mxs, a.scene_root))
        return 0
    if not a.out:
        ap.error("--out is required")
    here = int(np.__version__.split(".")[0])
    skipped = sorted({e["key"] for e, _ in plan if int(np_major[e["profile"]]) != here})
    plan = [(e, s) for e, s in plan if e["key"] not in skipped]
    t0 = time.time()
    work = tempfile.mkdtemp(prefix="make_scenes_")
    try:
        texts, fails = build({job_key(e, s) for e, s in plan}, mxs, work, a.jobs, a.timeout)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    ref = read_manifest(os.path.join(FB_DIR, MANIFEST)) if a.check else {}
    n_ok, bad, missing = 0, [], []
    for e, s in plan:
        k = job_key(e, s)
        rel = "%s/%s" % (e["key"], file_name(e, s))
        if k not in texts:
            missing.append(rel)
            continue
        text = M.identical_copy(texts[k]) if e.get("skin_mode") == "identical" else texts[k]
        p = os.path.join(a.out, rel)
        os.makedirs(os.path.dirname(p), exist_ok=True)
        open(p, "w").write(text)
        n_ok += 1
        if a.check and ref.get(rel) != C.md5_text(text):
            bad.append(rel)
    print("wrote %d of %d scenes into %s, build failures %d, %.0f s" % (n_ok, len(plan), a.out, len(fails), time.time() - t0))
    for rel in missing:
        print("NOT BUILT", rel)
    if a.check:
        print("check vs %s: %d identical, %d differ%s" % (MANIFEST, n_ok - len(bad), len(bad), (": " + " ".join(bad[:20])) if bad else ""))
    prof = {e["key"]: e["profile"] for e in cells}
    for k in skipped:
        print("SKIPPED %s: profile %s needs numpy %s.x, this python has numpy %s" % (k, prof[k], np_major[prof[k]], np.__version__))
    return 1 if (missing or bad) else (3 if skipped else 0)


if __name__ == "__main__":
    sys.exit(main())
