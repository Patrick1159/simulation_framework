#!/usr/bin/env python3
"""Generate ONE debug scene with the unchanged pilot / study generator (run inside the scot-arena image with /opt/arena_venv/bin/python3).

  scot_debug_gen.py --sf <SF tree> --out <dir> --map M2 --interaction auto --density low --peds 6 --seed 1011 --skin-mode distinct

Writes <out>/scene.yaml (pilot-format scene, variant "G", seed_role "debug"), <out>/gen_report.json (persons, skins, validity) and prints the verdict.
No generator file is edited: the new cell is appended to a COPY of the resolved pilot matrix, and for --peds >= 3 the in-process density band of a private level name
is set to [peds, peds+2] (the study generator adds one-person flow candidates until the in-view level reaches the band floor). The scene is a debug scene, never a study scene.
"""
import argparse
import json
import os
import sys
import tempfile


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sf", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--map", default="M2")
    ap.add_argument("--interaction", default="auto")
    ap.add_argument("--density", default="low")
    ap.add_argument("--peds", type=int, default=0)
    ap.add_argument("--seed", type=int, default=1011)
    ap.add_argument("--skin-mode", default="distinct")
    ap.add_argument("--retries", type=int, default=12)
    ap.add_argument("--timeout", type=int, default=600, help="wall-clock limit [s] of ONE build try (the generator default is 900)")
    a = ap.parse_args()
    study = os.path.join(a.sf, "harness", "arena", "scot", "study")
    sys.path.insert(0, study)
    import yaml
    import study_common as C
    import make_study_scenes as M
    import make_pilot_scenes as P
    import pilot_validity as PV
    from scot_bench import study_primitives as sp

    inter, dens, peds = a.interaction, a.density, a.peds
    if inter == "auto":
        inter = "I1" if peds == 1 else "I2" if peds == 2 else "I6" if peds >= 3 else "I2"
    if peds >= 3 and inter != "I6":
        print("PEDS >= 3 needs interaction I6 (flow); got %s" % inter, file=sys.stderr)
        return 2
    os.makedirs(a.out, exist_ok=True)
    tmp = tempfile.mkdtemp(prefix="dbggen_", dir=a.out)
    base_mx = yaml.safe_load(open(P.resolved_matrix(tmp)))
    if peds >= 3:
        dens = "n%d" % peds
        sp.BANDS_DENSITY[dens] = (peds, peds + 2)
        base_mx.setdefault("density_bands", {})[dens] = [peds, peds + 2]
    elif peds in (1, 2):
        dens = "low"
    cell_id = "%s_%s_%s_S1" % (a.map, inter, dens)
    if a.map not in base_mx["maps"]:
        print("unknown map %s (valid: %s)" % (a.map, ", ".join(base_mx["maps"])), file=sys.stderr)
        return 2
    P.VARIANTS["G"] = (cell_id, a.skin_mode, None)
    best, tried = None, []
    for k in range(max(1, a.retries if peds >= 3 else 1)):
        mx = json.loads(json.dumps(base_mx))
        mx["job_timeout_s"] = a.timeout
        mx["master_seed"] = int(mx["master_seed"]) + 7919 * k           # deterministic fresh pedestrian rng stream per retry
        mx["cells"] = list(mx["cells"]) + [{"id": cell_id, "map": a.map, "int": inter, "dens": dens, "static": "S1"}]
        mxp = os.path.join(tmp, "matrix_debug_%d.yaml" % k)
        yaml.safe_dump(mx, open(mxp, "w"), default_flow_style=None, sort_keys=False, width=1 << 30)
        mxl = C.load_matrix(mxp)
        rec = M.build_job((mxp, cell_id, a.seed, mxl["skins"], tmp, int(mxl["job_timeout_s"])))
        if not rec["ok"]:
            tried.append({"retry": k, "ok": False, "error": rec.get("error", "")[:400]})
            print("build %d failed: %s" % (k, rec.get("error", "")[:300]), flush=True)
            continue
        raw = P.make_variant(yaml.safe_load(rec["text"]), "G", a.seed, list(mxl["skins"]["pool"]))
        n = len([p for p in raw["pedestrians"] if "kind" not in p])
        tried.append({"retry": k, "ok": True, "n_persons": n})
        print("build %d: %d persons" % (k, n), flush=True)
        if best is None or abs(n - peds) < abs(len([p for p in best[0]["pedestrians"] if "kind" not in p]) - peds):
            best = (raw, k)
        if peds < 3 or n == peds:
            best = (raw, k)
            break
    if best is None:
        print("GEN_FAILED: no scene could be built for %s seed %d" % (cell_id, a.seed), file=sys.stderr)
        json.dump({"cell": cell_id, "tried": tried, "ok": False}, open(os.path.join(a.out, "gen_report.json"), "w"), indent=1)
        return 3
    raw, k = best
    raw["study"]["seed_role"] = raw["pilot"]["seed_role"] = "debug"
    raw["pilot"]["debug_cell"] = cell_id
    text = C.dump_scene(raw)
    sp_path = os.path.join(a.out, "scene.yaml")
    open(sp_path, "w").write(text)
    persons = [p for p in raw["pedestrians"] if "kind" not in p]
    try:
        v = PV.check_scene(sp_path)
        valid, reason = bool(v["valid"]), "; ".join([r["reason"] for r in v["rows"] if r["reason"]] + [str(x) for x in v["post_violations"]])
    except Exception as e:                                                # noqa: BLE001
        valid, reason = None, "pilot_validity failed: %s: %s" % (type(e).__name__, e)
    rep = {"ok": True, "cell": cell_id, "map": mx["maps"][a.map]["name"], "floor_z": mx["maps"][a.map]["floor_z"], "interaction": inter, "seed": a.seed, "skin_mode": a.skin_mode,
           "requested_peds": peds, "n_persons": len(persons), "retry_used": k, "tried": tried, "duration_s": raw["duration"],
           "persons": [{"id": p["id"], "skin": p["skin"]} for p in persons], "valid": valid, "validity_reason": reason}
    json.dump(rep, open(os.path.join(a.out, "gen_report.json"), "w"), indent=1)
    print("GEN_OK scene=%s map=%s persons=%d (requested %s) duration=%s" % (sp_path, rep["map"], len(persons), peds or "n/a", raw["duration"]))
    print("GEN_VALIDITY %s %s" % ("valid" if valid else ("INVALID" if valid is False else "UNKNOWN"), reason))
    if peds >= 3 and len(persons) != peds:
        print("GEN_WARN: generated %d persons, not the requested %d (closest of %d tries)" % (len(persons), peds, len(tried)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
