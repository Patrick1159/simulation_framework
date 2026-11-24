#!/usr/bin/env python3
"""Pilot scene generator (.planning/2026-11-23-arena-difficulty/pilot_spec.md, work package H5): 5 cell variants x dev seeds -> scenes/pilot_v1/.

  python3 make_pilot_scenes.py [--out DIR] [--variants P1,P3] [--seeds 1001,1002] [--jobs N] [--timeout S] [--resume] [--finalize]

Variants (the study cells of matrix.yaml, the study generator is reused unchanged except for the dev-seed design index and `i2_force_distinct`):
  P1 M2_I2_low_S1  distinct skins      P2 = P1 with identical skins (same seed, same scripts, same clutter; only `skin` differs)
  P3 M2_I4_low_S1  distinct            P4 M1_I6_mid_S1 distinct             P5 M1_I1_low_S1 distinct
Seeds: pilot 1001-1003, sim-calibration dev seeds 1011-1013 (SCOT v1.1 calibration only). Disjoint from the study seeds 1-10, so a test seed can never be one of them.
Skins: the 12-skin pool of skins/skin_table.yaml (final skins, not the placeholder pair).
  distinct   every person a different pool skin (without replacement, as few repeats as the pool allows; the I2 core pair is always two different skins);
  identical  every person the same skin, drawn per seed from the pool.
The skin draw has its own rng stream (crc32 'pilot_skins', P1 seed), so P2 uses the same stream position: the identical skin is a pool member drawn for the same seed.
Pilot overrides of matrix.yaml (resolved matrix written to <out>/matrix_pilot.yaml): seeds, outer_attempts, anchor_min_s M2, i2_force_distinct, job_timeout_s. Pedestrian rng =
[master, crc32(cell id), seed, attempt] as in the study; the attempt used is in manifest.jsonl (`build_attempt`). A cell x seed that does not build is reported in
failures.json, never replaced.
Output: <out>/<P>/pilot1_<P>_<cell without static level>_s<seed>.yaml, manifest.jsonl / manifest.csv, failures.json, check_report.json / .md, skins.csv (variant, seed, ped id, skin),
queue_pilot_<fe>.txt. Intermediate study-format scenes: <out>/_base/ (kept: P2 and the manifest refer to them).
"""
import os
for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_k, "1")
import argparse
import csv
import json
import sys
import zlib

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import study_common as C                      # noqa: E402
import make_study_scenes as M                 # noqa: E402
from scot_bench import study_checks as sc     # noqa: E402

PILOT_OUT = os.path.join(C.SCOT, "scenes", "pilot_v1")
SKIN_TABLE = os.path.join(C.SCOT, "skins", "skin_table.yaml")
# variant -> (study cell, skin mode, copy-of)
VARIANTS = {"P1": ("M2_I2_low_S1", "distinct", None), "P2": ("M2_I2_low_S1", "identical", "P1"), "P3": ("M2_I4_low_S1", "distinct", None),
            "P4": ("M1_I6_mid_S1", "distinct", None), "P5": ("M1_I1_low_S1", "distinct", None)}
PILOT_SEEDS = list(range(1001, 1011))            # pilot range 1001-1010 (the first 3 generated AND valid seeds per variant are used; pilot_validity.select_seeds)
CALIB_SEEDS = list(range(1011, 1021))            # sim-calibration range 1011-1020
# post_encounter_guard: the sink (route-extension) leg of a pedestrian keeps keep_m = D_ENC 2.0 + 0.5 m from the robot route the robot can still occupy; allowance_s = the robot
# lateness vs nominal measured on the final-code oracle runs of seed 1001 (r-* runs, 10 runs: P1 2.81 2.96 3.79 2.82, P2 2.92 2.76, P5 1.60 3.25 3.59 2.48 s; max 3.79 rounded up to 4.0 s)
OVERRIDES = {"outer_attempts": 8, "i2_force_distinct": True, "job_timeout_s": 900, "anchor_min_s": {"M2": 12.5}, "seeds": PILOT_SEEDS + CALIB_SEEDS,
             "post_encounter_guard": {"keep_m": 2.5, "allowance_s": 4.0},
             "skins": {"status": "final", "pool": None, "similar": {}}}


def skin_pool():
    t = yaml.safe_load(open(SKIN_TABLE))
    return [str(s) for s in t["pool"]]


def resolved_matrix(out, mxpath=None):
    mx = yaml.safe_load(open(mxpath or C.MATRIX_DEFAULT))
    for k, v in OVERRIDES.items():
        mx[k] = v
    mx["skins"] = {"status": "final", "pool": skin_pool(), "similar": {}}
    mx["pilot_variants"] = {k: list(v) for k, v in VARIANTS.items()}
    p = os.path.join(out, "matrix_pilot.yaml")
    os.makedirs(out, exist_ok=True)
    yaml.safe_dump(mx, open(p, "w"), default_flow_style=None, sort_keys=False, width=1 << 30)
    return p


def cell_short(cell):
    return cell.rsplit("_S", 1)[0]          # M2_I2_low_S1 -> M2_I2_low


def sid(variant, seed):
    return "pilot1_%s_%s_s%d" % (variant, cell_short(VARIANTS[variant][0]), seed)


def draw_skins(pool, persons_ids, seed, mode):
    """Skin per person id. distinct: a permutation of the pool, cycled when there are more persons than skins. identical: one skin, the first of the permutation."""
    rng = np.random.default_rng([zlib.crc32(b"pilot_skins"), int(seed)])
    perm = [str(x) for x in rng.permutation(pool)]
    ids = sorted(persons_ids)
    if mode == "identical":
        return {i: perm[0] for i in ids}
    seq = []
    while len(seq) < len(ids):
        seq += [str(x) for x in rng.permutation(pool)] if seq else perm
    return {i: s for i, s in zip(ids, seq)}


def make_variant(base_raw, variant, seed, pool):
    cell, mode, _ = VARIANTS[variant]
    raw = json.loads(json.dumps(base_raw))                              # deep copy (yaml scalars only)
    persons = [p for p in raw["pedestrians"] if "kind" not in p]
    sk = draw_skins(pool, [p["id"] for p in persons], seed, mode)
    for p in persons:
        p["skin"] = sk[p["id"]]
    raw["scenario_id"] = sid(variant, seed)
    st = raw["study"]
    st["variant"], st["cell_base"], st["skin_mode"], st["skins_status"] = variant, cell, mode, "final"
    st["skin_pool"], st["skin_assignment"] = list(pool), {int(k): v for k, v in sk.items()}
    st["seed_role"] = "pilot" if seed in PILOT_SEEDS else "sim_calibration_dev"
    st.setdefault("params", {})["skin_mode"] = mode
    if "skin_pair" in st["params"]:
        st["params"].pop("skin_pair")
    core = [i for i in st["params"].get("design_core_ids", [])]
    if core and st["interaction"] == "I2":
        st["params"]["skin_pair"] = [sk[i] for i in core if i in sk]
    st["params"]["similar_appearance"] = (mode == "identical")
    raw["pilot"] = {"variant": variant, "skin_mode": mode, "seed": int(seed), "seed_role": st["seed_role"], "cell_base": cell, "scenario_id": raw["scenario_id"]}   # copied into every run dir (variant.csv)
    st["repeat_count"] = len(sk) - len(set(sk.values()))              # persons beyond the number of distinct skins used (0 = no repeat; identical: n - 1)
    return raw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=PILOT_OUT)
    ap.add_argument("--variants", default="")
    ap.add_argument("--seeds", default="")
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--timeout", type=int, default=0)
    ap.add_argument("--outer-attempts", type=int, default=0, help="override the pilot value of outer_attempts (fresh pedestrian rng stream per attempt; the attempt used is in the manifest)")
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--finalize", action="store_true", help="only (re)write the variant files, manifests, checks, queues from the base scenes already built")
    a = ap.parse_args()
    out = a.out
    if a.outer_attempts:
        OVERRIDES["outer_attempts"] = a.outer_attempts
    mxpath = resolved_matrix(out)
    mx = C.load_matrix(mxpath)
    pool = list(mx["skins"]["pool"])
    if a.timeout:
        mx["job_timeout_s"] = a.timeout
    variants = a.variants.split(",") if a.variants else list(VARIANTS)
    seeds = [int(s) for s in a.seeds.split(",")] if a.seeds else list(mx["seeds"])
    base_dir = os.path.join(out, "_base")
    cells = sorted({VARIANTS[v][0] for v in variants})
    if not a.finalize:
        M.run_all(mx, mxpath, mx["skins"], base_dir, cells, seeds, a.jobs, resume=a.resume)
    rows, fails = [], []
    skin_rows = []
    pfail = M.load_partial(base_dir)[1] if os.path.isdir(base_dir) else {}       # (cell, seed) -> last failed build record
    for v in variants:
        cell = VARIANTS[v][0]
        for seed in seeds:
            bp = os.path.join(base_dir, M.scene_rel(cell, seed))
            if not os.path.exists(bp):
                pf = pfail.get((cell, seed))
                fails.append({"variant": v, "cell": cell, "seed": seed, "kind": "build" if pf else "not_attempted",
                              "error": ("generation failed (%d outer attempts, %.0f s): %s" % (len(pf.get("attempts", [])), pf.get("elapsed_s") or 0, (pf.get("error") or "")[:240])) if pf
                              else "not attempted (the range already had 3 valid seeds, or the generator was not run for it)"})
                continue
            raw = make_variant(yaml.safe_load(open(bp)), v, seed, pool)
            text = C.dump_scene(raw)
            d = os.path.join(out, v)
            os.makedirs(d, exist_ok=True)
            fn = "%s.yaml" % sid(v, seed)
            open(os.path.join(d, fn), "w").write(text)
            st = raw["study"]
            persons = [p for p in raw["pedestrians"] if "kind" not in p]
            rows.append({"variant": v, "cell": cell, "map": mx["maps"][cell.split("_")[0]]["name"], "interaction": st["interaction"], "seed": seed, "seed_role": st["seed_role"],
                         "scenario_id": raw["scenario_id"], "file": "%s/%s" % (v, fn), "md5": C.md5_text(text), "skin_mode": st["skin_mode"], "n_persons": len(persons),
                         "n_distinct_skins": len(set(p["skin"] for p in persons)), "duration_s": raw["duration"], "build_attempt": st.get("build_attempt"),
                         "layout_draw": st.get("layout_draw"), "params": st["params"], "events": st["events"]})
            for p in persons:
                skin_rows.append([v, seed, raw["scenario_id"], p["id"], p["skin"]])
    json.dump(C.plain(fails), open(os.path.join(out, "failures.json"), "w"), indent=1)
    with open(os.path.join(out, "manifest.jsonl"), "w") as f:
        for r in rows:
            f.write(json.dumps(C.plain(r), sort_keys=True) + "\n")
    with open(os.path.join(out, "manifest.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["variant", "cell", "map", "interaction", "seed", "seed_role", "scenario_id", "file", "skin_mode", "n_persons", "n_distinct_skins", "duration_s", "build_attempt", "layout_draw"])
        for r in rows:
            w.writerow([r[k] for k in ("variant", "cell", "map", "interaction", "seed", "seed_role", "scenario_id", "file", "skin_mode", "n_persons", "n_distinct_skins", "duration_s",
                                       "build_attempt", "layout_draw")])
    with open(os.path.join(out, "skins.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["variant", "seed", "scenario_id", "ped_id", "skin"])
        w.writerows(skin_rows)
    n_bad = check_all(mx, out, rows)
    import pilot_validity                                   # scene rules (FOV lead + post-encounter re-approach): valid/validity_reason columns, failures.json, validity*.csv/md, seed selection
    srows, sel = pilot_validity.finalize_hook(out, jobs=a.jobs)
    for role, tag in (("pilot", "pilot"), ("calibration", "calib")):       # queues: only the selected seeds (first 3 generated AND valid per variant and range)
        write_queues(mx, out, [r for r in rows if r["seed"] in sel.get("%s/%s" % (r["variant"], role), {}).get("selected", [])], tag)
    print("variants built %d, build failures %d, check failures %d" % (len(rows), len(fails), n_bad))
    return 0 if not fails and not n_bad else 1


def write_queues(mx, out, rows, tag="pilot"):
    """One queue line per scene and front end: `<suffix> <arena_scot_run.sh args>`. Front ends: gt, v11 (SCOT v1.1, appearance on), v11geo (appearance LLR off), dodt, fapp. All with --ref-path astar and --videos (run with RUNS_DIR=/data/scot_pilot/runs)."""
    fe_args = {"gt": "--frontend gt --export-level det", "v11": "--frontend v11 --export-level det", "v11geo": "--frontend v11 --no-v11-appearance --export-level det",
               "dodt": "--frontend dodt --export-level det", "fapp": "--frontend fapp --export-level det"}
    for fe, args in fe_args.items():
        lines = []
        for r in sorted(rows, key=lambda r: (r["seed"], r["variant"])):
            mp = mx["maps"][r["cell"].split("_")[0]]
            lines.append("%s-s%d-%s --scene /scripts/scenes/pilot_v1/%s --map %s --floor-z %s --duration %s --seed %d --start-mode %s %s %s" % (
                r["variant"], r["seed"], fe, r["file"], mp["name"], mp["floor_z"], ("%.2f" % r["duration_s"]).rstrip("0").rstrip("."), r["seed"], mx["start_mode"], args, "--ref-path astar --vref 1.2 --lighting lit --videos"))
        open(os.path.join(out, "queue_%s_%s.txt" % (tag, fe)), "w").write("# pilot_v1 %s queue, selected seeds only (make_pilot_scenes.py): one run per line, <suffix> <arena_scot_run.sh args>; the ref path is the run script default\n" + "\n".join(lines) + "\n")


def check_all(mx, out, rows):
    """The study checks (validator with held onset, progress-mode checks, density band, skins, static counts, ...) + map_check of every written pilot scene."""
    import map_check
    bad = 0
    report = []
    for r in rows:
        raw = yaml.safe_load(open(os.path.join(out, r["file"])))
        cell = mx["cell_by_id"][r["cell"]]
        b = C.bundle(mx["maps"][cell["map"]]["name"], mx)
        chk = sc.check_scene(raw, clearance_fn=C.clearance_fn_for(b, raw["arena"]["clutter"]), static_spec=raw["study"].get("static_spec"))
        fails = ["%s: %s" % (c.name, c.detail[:200]) for c in chk if not c.ok]
        raw["_path"] = os.path.join(out, r["file"])
        mc = map_check.check_scene(map_check.load(b.name, C.WORLDS), raw, 0.25)
        if not mc["ok"]:
            fails.append("map_check not ok: route_free=%s pedestrians_free=%s" % (mc["route_free"], mc["pedestrians_free"]))
        report.append({"scenario_id": r["scenario_id"], "ok": not fails, "fails": fails, "checks": {c.name: bool(c.ok) for c in chk},
                       "map_check": {"route_min_clearance": mc["route_min_clearance"], "ok": bool(mc["ok"])}})
        if fails:
            bad += 1
            print("CHECK FAIL %s: %s" % (r["scenario_id"], "; ".join(fails)[:300]))
    json.dump(C.plain(report), open(os.path.join(out, "check_report.json"), "w"), indent=1)
    lines = ["# pilot_v1 laptop check", "", "%d scenes, %d failing." % (len(rows), bad), "", "| scenario | ok | skin mode | persons | distinct skins | route min clearance (m) | failing checks |", "|---|---|---|---|---|---|---|"]
    byid = {r["scenario_id"]: r for r in rows}
    for x in report:
        r = byid[x["scenario_id"]]
        lines.append("| %s | %s | %s | %d | %d | %.2f | %s |" % (x["scenario_id"], "yes" if x["ok"] else "NO", r["skin_mode"], r["n_persons"], r["n_distinct_skins"], x["map_check"]["route_min_clearance"], "; ".join(x["fails"])[:120]))
    open(os.path.join(out, "check_report.md"), "w").write("\n".join(lines) + "\n")
    return bad


if __name__ == "__main__":
    sys.exit(main())
