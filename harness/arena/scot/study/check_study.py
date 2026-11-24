#!/usr/bin/env python3
"""Laptop validation of the study scene set (scene_build_plan.md 7.2): every manifest scene through
  1 validate_scenario(held_onset) + all study checks (progress-mode checks included), with the map + clutter clearance function,
  2 map_check against its study map, 3 survivability score, 4 complete static report, 5 file md5 == manifest md5, 6 queue --duration == scene duration.
Writes <out>/check_report.json and check_report.md (per-cell table). Exit 1 when anything fails or a cell x seed is missing.
  python3 check_study.py [--out DIR] [--matrix matrix.yaml] [--cells ..] [--seeds ..] [--jobs N]
(Item 6 of the plan, byte-identical regeneration, is `make_study_scenes.py --check`; item 7, the scot_bench suite, is pytest.)"""
import os
for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_k, "1")
import argparse
import concurrent.futures as cf
import json
import multiprocessing as mp
import sys
import time
from collections import Counter, defaultdict

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import study_common as C                                       # noqa: E402
from scot_bench import study_checks as sc                      # noqa: E402
import map_check                                               # noqa: E402

STATIC_KEYS = ("counts", "coverage_region", "coverage_map", "min_gap_objects_m", "min_gap_wall_m", "route_min_clearance_m", "S", "difficulty_0_10")


def check_one(args):
    mxpath, out, row, partner_path = args
    mx = C.load_matrix(mxpath)
    path = os.path.join(out, row["file"])
    text = open(path).read()
    raw = yaml.safe_load(text)
    cell = mx["cell_by_id"][row["cell"]]
    b = C.bundle(mx["maps"][cell["map"]]["name"], mx)
    res = {"cell": row["cell"], "seed": row["seed"], "fails": []}
    if C.md5_text(text) != row["md5"]:
        res["fails"].append("md5 differs from manifest")
    s1 = yaml.safe_load(open(partner_path)) if partner_path else None
    chk = sc.check_scene(raw, clearance_fn=C.clearance_fn_for(b, raw["arena"]["clutter"]), static_spec=raw["study"].get("static_spec"), s1_partner=s1)
    res["checks"] = {c.name: bool(c.ok) for c in chk}
    res["fails"] += ["%s: %s" % (c.name, c.detail[:200]) for c in chk if not c.ok]
    raw["_path"] = path
    mc = map_check.check_scene(map_check.load(b.name, C.WORLDS), raw, 0.25)
    res["map_check"] = {"ok": bool(mc["ok"]), "route_min_clearance": mc["route_min_clearance"], "ped_min_clearance": min([v["min_clearance"] for k, v in mc["pedestrians"].items() if k != "_error"] or [None])}
    if not mc["ok"]:
        res["fails"].append("map_check not ok: route_free=%s pedestrians_free=%s" % (mc["route_free"], mc["pedestrians_free"]))
    st = C.static_report(raw, b)
    res["static"] = st
    miss = [k for k in STATIC_KEYS if st.get(k) is None]
    if miss:
        res["fails"].append("static report incomplete: %s" % miss)
    cnt = st["counts"]
    spec = raw["study"].get("static_spec") or {}
    if any(cnt.get(k) != v for k, v in spec.items()):
        res["fails"].append("static counts %s != spec %s" % (cnt, spec))
    res["ok"] = not res["fails"]
    return res


def table(mx, rows, results, fails):
    by = defaultdict(list)
    for r in rows:
        by[r["cell"]].append(r)
    res_by = {(r["cell"], r["seed"]): r for r in results}
    L = ["| cell | built | pass | density (in-view level min/med/max, band) | persons | occlusion / design | static (counts mean l/m/t/p, cover % med, min gap m, S med) | MB |",
         "|---|---|---|---|---|---|---|---|"]
    for c in mx["cells"]:
        rs = sorted(by.get(c["id"], []), key=lambda r: r["seed"])
        n = len(rs)
        ok = sum(1 for r in rs if res_by.get((r["cell"], r["seed"]), {}).get("ok"))
        if n:
            lv = [r["density_level_nominal"] for r in rs]
            band = rs[0]["density_band"]
            dens = "%d/%d/%d [%d-%d]" % (min(lv), np.median(lv), max(lv), band[0], band[1])
            npers = "%d-%d" % (min(r["n_persons"] for r in rs), max(r["n_persons"] for r in rs))
            I = c["int"]
            occ = ""
            if I in ("I4", "I9"):
                key = "occlusion_designed_s" if I == "I4" else "blocked_designed_s"
                dv = [r["params"].get(key) for r in rs if r["params"].get(key) is not None]
                lev = Counter(r["params"].get("occlusion_level") for r in rs)
                occ = "%s s %.2f/%.2f/%.2f; %s" % (key[:5], min(dv), np.median(dv), max(dv), dict(lev)) if dv else ""
            elif I == "I2":
                occ = "delta/theta %s; similar %d/distinct %d" % (sorted({(r["params"]["delta_m"], r["params"]["theta_deg"]) for r in rs}), sum(1 for r in rs if r["params"]["similar_appearance"]), sum(1 for r in rs if not r["params"]["similar_appearance"]))
                occ = "%d (d,th) combos; sim %d/dist %d" % (len({(r["params"]["delta_m"], r["params"]["theta_deg"]) for r in rs}), sum(1 for r in rs if r["params"]["similar_appearance"]), sum(1 for r in rs if not r["params"]["similar_appearance"]))
            elif I == "I10":
                occ = "cross %d / headon %d" % (sum(1 for r in rs if r["seed"] % 2) if c["int"] == "I10" and "kind" in c else 0, sum(1 for r in rs if not r["seed"] % 2))
            elif I == "I6":
                occ = "flow total %s" % sorted(r["params"].get("flow_total") for r in rs)
            elif I == "I5":
                occ = "modes %s" % dict(Counter((r["params"]["i5_mode"], r["params"]["approach"]) for r in rs))
            elif I == "I3":
                occ = "size %s mode %s" % (dict(Counter(r["params"]["group_size"] for r in rs)), dict(Counter(r["params"]["mode"] for r in rs)))
            sts = [r["static"] for r in rs]
            mean_c = [np.mean([s["counts"][k] for s in sts]) for k in ("low", "mid", "tall", "pole")]
            cov = np.median([(s.get("coverage_region") or 0) * 100 for s in sts])
            gap = min((s.get("min_gap_objects_m") if s.get("min_gap_objects_m") is not None else 99) for s in sts)
            Sm = np.median([s.get("S") for s in sts if s.get("S") is not None] or [np.nan])
            stat = "%.1f/%.1f/%.1f/%.1f; %.1f%%; %.2f; %.1f" % (*mean_c, cov, gap, Sm)
            mb = sum(r["bytes"] for r in rs) / 1e6
        else:
            dens = npers = occ = stat = "-"
            mb = 0
        L.append("| %s | %d/10 | %d | %s | %s | %s | %s | %.2f |" % (c["id"], n, ok, dens, npers, occ, stat, mb))
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=C.OUT_DEFAULT)
    ap.add_argument("--matrix", default=C.MATRIX_DEFAULT)
    ap.add_argument("--cells", default="")
    ap.add_argument("--seeds", default="")
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    mx = C.load_matrix(a.matrix)
    rows = [json.loads(l) for l in open(os.path.join(a.out, "manifest.jsonl"))]
    fails = json.load(open(os.path.join(a.out, "failures.json"))) if os.path.exists(os.path.join(a.out, "failures.json")) else []
    if a.cells:
        import fnmatch
        pats = a.cells.split(",")
        rows = [r for r in rows if any(fnmatch.fnmatch(r["cell"], p) for p in pats)]
    if a.seeds:
        sd = {int(s) for s in a.seeds.split(",")}
        rows = [r for r in rows if r["seed"] in sd]
    byk = {(r["cell"], r["seed"]): r for r in rows}
    todo = []
    for r in rows:
        partner = None
        if r["static_level"] == "S2":
            pr = byk.get((r["cell_dyn"], r["seed"]))
            partner = os.path.join(a.out, pr["file"]) if pr else os.path.join(a.out, "%s/study1_%s_s%d.yaml" % (r["cell_dyn"], r["cell_dyn"], r["seed"]))
        todo.append((a.matrix, a.out, r, partner))
    t0 = time.time()
    results = []
    with cf.ProcessPoolExecutor(max_workers=a.jobs, mp_context=mp.get_context("spawn")) as ex:
        for res in ex.map(check_one, todo, chunksize=1):
            results.append(res)
            if not res["ok"]:
                print("FAIL %s s%d: %s" % (res["cell"], res["seed"], "; ".join(res["fails"])[:300]), flush=True)
    # queue duration == scene duration
    dur_bad = []
    qa = os.path.join(a.out, "queue_study1_all.txt")
    if os.path.exists(qa):
        rowd = {(r["cell"], r["seed"]): r["duration_s"] for r in rows}
        for l in open(qa):
            if l.startswith("#") or not l.strip():
                continue
            tok = l.split()
            sfx = tok[0]
            import re
            mm = re.match(r"^(.*)-s(\d+)-(gt|scot|dodt|fapp)$", sfx)
            cell, seed = mm.group(1), int(mm.group(2))
            d = float(tok[tok.index("--duration") + 1])
            if (cell, seed) in rowd and abs(rowd[(cell, seed)] - d) > 1e-6:
                dur_bad.append(sfx)
    n_ok = sum(r["ok"] for r in results)
    expected = len(mx["cells"]) * len(mx["seeds"]) if not (a.cells or a.seeds) else len(rows) + len(fails)
    summary = {"expected": expected, "built": len(rows), "failed_to_build": len(fails), "checked": len(results), "pass": n_ok, "fail": len(results) - n_ok, "queue_duration_mismatch": dur_bad,
               "total_yaml_bytes": int(sum(r["bytes"] for r in rows)), "elapsed_s": round(time.time() - t0, 1), "generator": C.git_sha()}
    checks_total = Counter()
    for r in results:
        for k, v in r["checks"].items():
            checks_total[k + (":pass" if v else ":FAIL")] += 1
    summary["check_counts"] = dict(checks_total)
    json.dump({"summary": summary, "results": C.plain(results), "build_failures": C.plain(fails)}, open(os.path.join(a.out, "check_report.json"), "w"), indent=1)
    md = ["# study_v1 laptop check", "", "```", json.dumps(summary, indent=1), "```", "", table(mx, rows, results, fails), ""]
    if fails:
        md += ["## build failures", ""] + ["- %s s%d: %s" % (f["cell"], f["seed"], (f["error"] or "")[:300]) for f in fails]
    open(os.path.join(a.out, "check_report.md"), "w").write("\n".join(md) + "\n")
    print(json.dumps(summary))
    return 0 if (n_ok == len(results) and not fails and not dur_bad and len(rows) == expected) else 1


if __name__ == "__main__":
    sys.exit(main())
