#!/usr/bin/env python3
"""Seed-selection driver of the pilot scenes (work package T): generate, per variant group and seed range, the first 3 seeds that BUILD and pass both scene rules, and stop there.

  python3 gen_pilot_seeds.py [--out DIR] [--jobs 7] [--outer-attempts 30] [--timeout 3600] [--groups P1,P3,P4,P5] [--ranges pilot,calibration] [--fresh]

Groups: P1 (P2 is its twin: same scripts, only skins differ, so it is built and judged with P1), P3, P4, P5. Ranges: pilot 1001-1010, calibration 1011-1020 (pilot_validity.RANGES).
Streams = group x range. Within a stream seeds are tried in ascending order and a new seed is started only while (valid + running) < 3, so no seed beyond the third valid one is built
(speculative parallelism is at most the deficit). A range that runs out of seeds with fewer than 3 valid ones is reported EXHAUSTED and not widened.
Every finished build is written to <out>/_base (as run_all does), judged by pilot_validity.check_scene on its P1/P3/P4/P5 variant (rule 1 FOV lead + rule 2 post-encounter),
and logged to <out>/gen_progress.log and <out>/gen_state.json (resume: finished (cell, seed) are not rebuilt unless --fresh). Afterwards run
`python3 make_pilot_scenes.py --finalize` (variant files, manifests, queues, checks, validity*.csv/md, seed selection, failures.json).
"""
import os
import sys
import json
import time
import argparse
import concurrent.futures as cf
import multiprocessing as mp

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import study_common as C                       # noqa: E402
import make_study_scenes as M                  # noqa: E402
import make_pilot_scenes as P                  # noqa: E402
import pilot_validity as V                     # noqa: E402

GROUP_CELL = {"P1": "M2_I2_low_S1", "P3": "M2_I4_low_S1", "P4": "M1_I6_mid_S1", "P5": "M1_I1_low_S1"}
ORDER = ["P1", "P4", "P3", "P5"]               # slow streams first


def log(out, msg):
    line = "%s %s" % (time.strftime("%H:%M:%S"), msg)
    print(line, flush=True)
    open(os.path.join(out, "gen_progress.log"), "a").write(line + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=P.PILOT_OUT)
    ap.add_argument("--jobs", type=int, default=7)
    ap.add_argument("--outer-attempts", type=int, default=30)
    ap.add_argument("--timeout", type=int, default=3600)
    ap.add_argument("--groups", default="P1,P3,P4,P5")
    ap.add_argument("--ranges", default="pilot,calibration")
    ap.add_argument("--fresh", action="store_true")
    a = ap.parse_args()
    out = a.out
    P.OVERRIDES["outer_attempts"] = a.outer_attempts
    mxpath = P.resolved_matrix(out)
    mx = C.load_matrix(mxpath)
    mx["job_timeout_s"] = a.timeout
    pool = list(mx["skins"]["pool"])
    base_dir = os.path.join(out, "_base")
    os.makedirs(base_dir, exist_ok=True)
    state_path = os.path.join(out, "gen_state.json")
    state = {} if (a.fresh or not os.path.exists(state_path)) else json.load(open(state_path))   # "cell:seed" -> {ok, valid, reason, elapsed_s, error}
    groups = [g for g in ORDER if g in a.groups.split(",")]
    ranges = [r for r in a.ranges.split(",")]
    streams = []
    for g in groups:
        for r in ranges:
            lo, hi = V.RANGES[r]
            streams.append({"g": g, "r": r, "seeds": list(range(lo, hi + 1)), "running": set()})

    def key(g, s):
        return "%s:%d" % (GROUP_CELL[g], s)

    def n_valid(st):
        return sum(1 for s in st["seeds"] if state.get(key(st["g"], s), {}).get("valid"))

    def next_seed(st):
        for s in st["seeds"]:
            if key(st["g"], s) not in state and s not in st["running"]:
                return s
        return None

    def summary():
        return " | ".join("%s/%s %d/3 valid, %d run, %d tried" % (st["g"], st["r"][:3], n_valid(st), len(st["running"]), sum(1 for s in st["seeds"] if key(st["g"], s) in state)) for st in streams)

    with cf.ProcessPoolExecutor(max_workers=a.jobs, mp_context=mp.get_context("spawn")) as ex:
        futs = {}

        def fill():
            while len(futs) < a.jobs:
                launched = False
                for st in streams:
                    if n_valid(st) + len(st["running"]) >= 3:
                        continue
                    s = next_seed(st)
                    if s is None:
                        continue
                    cell = GROUP_CELL[st["g"]]
                    p = os.path.join(base_dir, M.scene_rel(cell, s))
                    if os.path.exists(p):
                        os.remove(p)                     # never keep a scene of an older generator version under a seed that is rebuilt
                    fu = ex.submit(M.build_job, (mxpath, cell, s, mx["skins"], base_dir, int(a.timeout)))
                    futs[fu] = (st, s)
                    st["running"].add(s)
                    log(out, "start %s s%d (%s)" % (st["g"], s, st["r"]))
                    launched = True
                    break
                if not launched:
                    break

        fill()
        while futs:
            done, _ = cf.wait(list(futs), return_when=cf.FIRST_COMPLETED)
            for fu in done:
                st, s = futs.pop(fu)
                st["running"].discard(s)
                r = fu.result()
                cell = GROUP_CELL[st["g"]]
                ent = {"ok": bool(r["ok"]), "elapsed_s": r.get("elapsed_s"), "valid": False}
                if r["ok"]:
                    path = os.path.join(base_dir, M.scene_rel(cell, s))
                    os.makedirs(os.path.dirname(path), exist_ok=True)
                    open(path, "w").write(r.pop("text"))
                    try:
                        raw = P.make_variant(yaml.safe_load(open(path)), st["g"], s, pool)
                        res = V.check_scene(raw)
                        post = res.get("post_violations") or []
                        reasons = ["FOV lead: ped %d: %s" % (x["ped"], x["reason"]) for x in res["rows"] if not x["valid"]] + ["post-encounter: " + v["reason"] for v in post]
                        if not res["rows"]:
                            reasons.append("no interacting pedestrian")
                        ent.update(valid=bool(res["valid"]), reason="; ".join(reasons), build_attempt=r["manifest"].get("build_attempt"))
                    except Exception as e:               # a scene the checker cannot evaluate is reported, never silently valid
                        ent.update(valid=False, reason="validity check error %r" % (e,))
                else:
                    ent["error"] = (r.get("error") or "")[:600]
                state[key(st["g"], s)] = ent
                slim = {k: v for k, v in r.items() if k != "text"}
                open(M.partial_path(base_dir), "a").write(json.dumps(C.plain(slim), sort_keys=True) + "\n")
                json.dump(state, open(state_path, "w"), indent=1)
                log(out, "done  %s s%d (%s) %s %.0fs %s  [%s]" % (st["g"], s, st["r"], ("built, " + ("VALID" if ent["valid"] else "INVALID")) if ent["ok"] else "BUILD FAILED", ent["elapsed_s"] or 0,
                                                              (ent.get("reason") or ent.get("error") or "")[:230], summary()))
            fill()
    for st in streams:
        v = n_valid(st)
        log(out, "%s %s: %s with %d valid seeds %s" % (st["g"], st["r"], "COMPLETE" if v >= 3 else "EXHAUSTED", v, [s for s in st["seeds"] if state.get(key(st["g"], s), {}).get("valid")]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
