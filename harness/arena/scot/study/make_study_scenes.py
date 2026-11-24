#!/usr/bin/env python3
"""Study scene generator (scene_build_plan.md 7.1, phase 2): 36 cells x 10 seeds -> harness/arena/scot/scenes/study_v1/.

  python3 make_study_scenes.py [--matrix matrix.yaml] [--out DIR] [--cells ID,ID|glob] [--seeds 1,2] [--skins skins.json] [--jobs N] [--check] [--queues-only]

Output (DIR): <cell>/study1_<cell>_s<seed>.yaml, manifest.jsonl, manifest.csv, failures.json, queue_study1_<fe>.txt (4) and queue_study1_all.txt.
Deterministic from master_seed: pedestrian stream rng = [master, crc32(dyn cell id), seed, attempt], static stream = layout_rng(master, id, seed) (separate),
skins from a third stream (crc32("skins")) applied AFTER the build, so a new skin table changes skin fields only, never a trajectory.
A cell x seed that cannot be built is a reported failure (failures.json, with the rejection counters); it is never silently resampled beyond the
`outer_attempts` listed in the manifest. --check regenerates into a temp dir and compares md5s with the manifest. --queues-only rewrites the queue files
from the manifest (switching start mode or front-end flags needs no scene rebuild).
"""
import os
for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_k, "1")          # one thread per worker (fork + threaded BLAS hung in a test)
import argparse
import multiprocessing as mp
import concurrent.futures as cf
import copy
import csv
import fnmatch
import json
import math
import os
import signal
import sys
import tempfile
import time
import traceback
import zlib

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import study_common as C                                      # noqa: E402
from study_common import sp, ss                               # noqa: E402
from scot_bench import static_layout as sl                    # noqa: E402
from scot_bench import study_checks as sc                     # noqa: E402

# THE SCOT argument set of the study queues (one variable; the coordinator sets the final SCOT config, e.g. GLRT vs voting / coasting rule, before the matrix):
# today's SCOT-v2 default of the library queue. Regenerate the queues with --queues-only after changing it. matrix.yaml frontend_args.scot is ignored.
SCOT_ARGS = "--frontend scot --export-level 0a"

I2_GRID = [(0.3, 60), (0.6, 90), (1.0, 120), (0.6, 60), (1.0, 90), (0.3, 120), (1.0, 60), (0.3, 90), (0.6, 120)]     # seeds 1-9 (3x3, fixed permutation); seed 10 = (0.6, 90)
I2_SIMILAR = {0.3: [True, False, True], 0.6: [True, False, True, False], 1.0: [False, True, False]}                 # 5 similar / 5 distinct, balanced over delta
I10_MIX = [("robot", "cart"), ("box", "cart"), ("box", "robot")]          # (crossing kind, head-on kind): a cart only ever goes head-on in M3
I5_VARIANTS = [("stop", "headon"), ("turn_back", "headon"), ("stop", "cross"), ("turn_back", "cross")]


class Timeout(Exception):
    pass


def _alarm(sig, frm):
    raise Timeout("job timeout")


def design_index(seed):
    """Index 1..10 into the I2 design grid. Study seeds 1-10 map to themselves; dev seeds (pilot: 1001-1003 pilot, 1011-1013 calibration) map to 1-3 / 4-6
    (block = tens digit, j = unit digit), so a dev seed set covers different (delta, theta) designs and the test seeds 1-10 stay as they were."""
    if seed <= 10:
        return seed
    return ((seed % 100) // 10 * 3 + seed % 10 - 1) % 9 + 1


def i2_design(seed):
    k0 = design_index(seed)
    d, th = I2_GRID[k0 - 1] if k0 <= 9 else (0.6, 90)
    idx = [k for k in range(1, 11) if (I2_GRID[k - 1][0] if k <= 9 else 0.6) == d].index(k0)
    return d, th, I2_SIMILAR[d][idx]


def bands_of(mx):
    c = dict(mx["occlusion"]["coast_s"])
    if mx["occlusion"].get("long_lower", "scot_min") == "scot_min":
        c = dict(c, scot_max=c["scot_min"])
    return ss.occlusion_bands(c)


def plan(cell, seed, mx, b, rng):
    """(interaction, builder, builder kwargs, density level name, extra info) of a cell x seed."""
    I, dens = cell["int"], cell["dens"]
    bands = bands_of(mx)
    anch = b.anchors() if cell["map"] in mx["anchored_crossing_maps"] else []
    smin = float(mx.get("anchor_min_s", {}).get(cell["map"], 0.0))
    anch = [a for a in anch if a["s"] >= smin]
    if I == "I1":
        return "I1", sp.build_i1, {}
    if I == "I2":
        d, th, sim = i2_design(seed)
        if mx.get("i2_force_distinct"):     # pilot: the skin factor is applied to every person by make_pilot_scenes.py, not by the I2 design
            sim = False
        kw = dict(delta=d, theta=th, similar=sim)
        opn = b.open_anchors(mx.get("open_crossing", {}).get(cell["map"], []))
        if opn:        # 3-4 m passages: the crossing sits where the geometry allows a real crossing (M3 lobby, M4 junction), with the pockets / doors / stem as alternatives
            pool = opn if cell["map"] in mx.get("open_only_maps", []) else opn + anch
            a = pool[int(rng.integers(len(pool)))]
            if a.get("open"):
                kw.update(s_y=float(rng.uniform(*a["s_range"])), side=float(rng.choice([-1.0, 1.0])), exit_along=cell["map"] in mx.get("open_exit_along_maps", []))
            else:
                kw.update(s_y=a["s"], side=a["side"], exit_along=cell["map"] in mx["exit_along_maps"])
        elif anch:
            a = anch[int(rng.integers(len(anch)))]
            kw.update(s_y=a["s"], side=a["side"], exit_along=cell["map"] in mx["exit_along_maps"])
        if "s_y" in kw and mx.get("anchored_lead_m"):
            kw["lead_range"] = tuple(mx["anchored_lead_m"])
        return "I2", sp.build_i2, kw
    if I == "I3":
        modes = mx["i3_modes"].get(cell["map"], ["against", "across"])
        return "I3", sp.build_i3, dict(size=2 if seed % 2 else 3, mode=modes[((seed - 1) // 2) % len(modes)])
    if I == "I4":
        return "I4", sp.build_i4, dict(level=("short", "medium", "long")[(seed - 1) % 3] if False else ["short", "medium", "long"][(seed - 1) % 3], bands=bands)
    if I == "I5":
        mode, appr = I5_VARIANTS[(seed - 1) % 4]
        kw = dict(mode=mode, approach=appr)
        if appr == "cross" and anch:
            a = anch[int(rng.integers(len(anch)))]
            kw.update(anchor_s=a["s"], side=a["side"], exit_along=cell["map"] in mx["exit_along_maps"])
        return "I5", sp.build_i5, kw
    if I == "I6":
        return "I6", sp.build_i6, dict(dens=dens, accept_below=(dens == "high"))
    if I == "I9":
        return "I9", sp.build_i9, dict(level=cell["level"], bands=bands)
    if I == "I10":
        kw = dict(kind=cell["kind"], mode="cross" if (seed % 2 and cell["kind"] != "cart") else "headon")      # a cart only ever goes head-on (decision 2026-11-21/22)
        if kw["mode"] == "cross" and anch:
            a = anch[int(rng.integers(len(anch)))]
            kw.update(s_y=a["s"], side=a["side"], exit_along=cell["map"] in mx["exit_along_maps"])
        return "I10", sp.build_i10, kw
    if I == "I10mixed":
        return "I10", sp.build_i10_mixed, dict(kinds=I10_MIX[(seed - 1) % 3])
    raise ValueError(I)


def interactions_of(scn):
    """``study.interactions`` for the metrics' encounter flag (scene_B_report.md): [{name, type, ids (core agents), designed_min_dist_m (I1/I5/I10: the nominal
    robot's closest approach to the core agent), junction_xy (I9: the core agent's position at its designed emergence), band_lo (I6)}]. I6 lists every person
    (every sync group must fire) and band_lo is the designed band floor, or the achieved nominal level where the band is not strict (I6 high)."""
    from scot_bench.trajectory import Trajectory
    st = scn["study"]
    I = st["interaction"]
    peds = {int(p["id"]): p for p in scn["pedestrians"]}
    nom = ss.Nominal.from_scene(scn)

    def traj(i):
        xy = np.asarray(peds[i]["trajectory"]["xy"], float)
        return Trajectory(float(peds[i]["trajectory"]["dt"]) * np.arange(len(xy)), xy)

    def dmin(i):
        return round(float(ss.closest_to_robot(traj(i), nom)["dist"]), 3)
    core = [int(i) for i in st.get("params", {}).get("design_core_ids", [])]
    out = []
    if I in ("I1", "I5"):
        out.append({"name": "%s_%d" % (I, core[0]), "type": I, "ids": core[:1], "designed_min_dist_m": dmin(core[0])})
    elif I in ("I2", "I3", "I4"):
        out.append({"name": "%s_%s" % (I, "_".join(map(str, core))), "type": I, "ids": core})
    elif I == "I9":
        em = [e for e in st["events"] if e["kind"] == "emergence"]
        jx = None
        if em:
            t, xy = float(em[0]["t"]), np.asarray(peds[core[0]]["trajectory"]["xy"], float)
            k = min(max(int(round(t / float(peds[core[0]]["trajectory"]["dt"]))), 0), len(xy) - 1)
            jx = [round(float(xy[k][0]), 3), round(float(xy[k][1]), 3)]
        out.append({"name": "I9_%d" % core[0], "type": "I9", "ids": core[:1], "junction_xy": jx})
    elif I == "I10":
        for e in st["events"]:
            if e["kind"] in ("agent_cross", "agent_headon_closest"):
                i = int(e["ids"][0])
                out.append({"name": "I10_%d" % i, "type": "I10_cross" if e["kind"] == "agent_cross" else "I10_headon", "ids": [i], "designed_min_dist_m": dmin(i)})
    elif I == "I6":
        dn = st["density"]
        lo = int(dn["band"][0]) if dn.get("strict", True) else int(dn["level_nominal"])
        out.append({"name": "I6", "type": "I6", "ids": sorted(i for i, p in peds.items() if "kind" not in p), "band_lo": lo})
    return out


def route_keepout(mx):
    return dict(mx["static"]["route_keepout_m"])


_POLY_DIST = sl.poly_distance


def _poly_distance_fast(a, b):
    """Exact polygon distance, but pairs whose bounding boxes are >= 0.75 m apart return the bounding-box distance (a lower bound, so every comparison against
    the layout thresholds 0.05 / 0.6 m gives the same answer). Used only while sampling a layout (2 ms -> 20 us for most pairs)."""
    gap = np.maximum(0.0, np.maximum(a.min(0) - b.max(0), b.min(0) - a.max(0)))
    d = float(np.hypot(gap[0], gap[1]))
    return d if d >= 0.75 else _POLY_DIST(a, b)


_PP_DIST = sl.polyline_polygon_distance


def _polyline_distance_fast(path, poly):
    """Pedestrian paths are sampled every 0.2 s (<= 0.28 m apart): point-to-polygon distance of the samples (vectorised) instead of segment-to-polygon;
    over-estimates the true distance by < 0.14 m, which ``path_clear`` = 0.6 (0.45 required) absorbs. The 2-point route segment keeps the exact function."""
    path = np.asarray(path, float)
    if len(path) <= 2:
        return _PP_DIST(path, poly)
    lo, hi = poly.min(0), poly.max(0)
    g = np.hypot(np.maximum(0.0, np.maximum(lo[0] - path[:, 0], path[:, 0] - hi[0])), np.maximum(0.0, np.maximum(lo[1] - path[:, 1], path[:, 1] - hi[1])))
    if float(g.min()) >= 0.75:                  # every layout threshold is <= 0.6 m: the box distance (a lower bound) gives the same answer
        return float(g.min())
    return float(np.min(sl.geo.points_polygon_distance(path[g < 0.75 + 0.3], poly)))


def make_layout(mx, cell_id, seed, attempt, b, counts, preplaced=(), id_prefix="S1", near=True, avoid_paths=(), near_range=None):
    """Static layout (plan 3.2). Two stages so the route keepout can differ per class: stage 1 the occluding classes (tall, pole; keepout 0.9 m), stage 2 the
    others (low, mid; keepout 0 = may sit on the route). The 2 designated near-route objects (1 low, 1 pole) are drawn in their stage. Returns entries."""
    rng = sl.layout_rng(mx["master_seed"], cell_id if attempt == 0 else "%s#%d" % (cell_id, attempt), seed)
    ko = route_keepout(mx)
    nr = dict(mx["static"]["near_route"]) if near else {}
    mc = b.occ.signed_clearance
    out = list(preplaced)
    for stage, classes in ((1, ("tall", "pole")), (2, ("low", "mid"))):
        cnt = {c: int(counts.get(c, 0)) for c in classes}
        if not any(cnt.values()):
            continue
        sl.poly_distance, sl.polyline_polygon_distance = _poly_distance_fast, _polyline_distance_fast
        try:
            ents, _log = sl.sample_layout(rng, b.route2, cnt, map_clear=mc, near_route_range=tuple(near_range or mx["static"]["near_route_range_m"]), keepouts=b.keepouts, preplaced=out, id_prefix=id_prefix + "s%d" % stage,
                                          min_route_clear=float(max(ko[c] for c in classes)), near_route={c: nr.get(c, 0) for c in classes},
                                          avoid_paths=avoid_paths, path_clear=0.6, reach=b.reach, half_width=3.0,
                                          tries_per_object=int(mx["static"]["layout_tries_per_object"]), max_layout_attempts=int(mx["static"]["layout_max_attempts"]))
        finally:
            sl.poly_distance, sl.polyline_polygon_distance = _POLY_DIST, _PP_DIST
        out = out + ents
    return out


def entries_yaml(ents):
    return [sl.entry_to_yaml(e) for e in ents]


def assign_skins(raw, skins, seed, cell_id):
    """Skins after the build (stream crc32('skins')): persons without replacement from the pool (cycling when exhausted); the I2 core pair as designed
    (similar: skin + its similar partner; distinct: two different skins)."""
    rng = np.random.default_rng([zlib.crc32(b"skins"), zlib.crc32(cell_id.encode()), int(seed)])
    pool = list(skins["pool"])
    sim = skins.get("similar", {})
    st = raw["study"]
    persons = sorted([p for p in raw["pedestrians"] if "kind" not in p], key=lambda p: p["id"])
    core = [i for i in st["params"].get("design_core_ids", []) if i in {p["id"] for p in persons}] if st["interaction"] == "I2" else []
    by_id = {p["id"]: p for p in persons}
    used = []
    if core:
        if st["params"].get("similar_appearance"):
            base = str(rng.choice(pool))
            pair = (base, sim.get(base, base))
        else:
            pair = tuple(str(x) for x in rng.choice(pool, 2, replace=False))
        for i, s_ in zip(core, pair):
            by_id[i]["skin"] = s_
        used = list(pair)
        st["params"]["skin_pair"] = list(pair)
    rest = [p for p in persons if p["id"] not in core]
    seq = []
    while len(seq) < len(rest):
        seq += [str(x) for x in rng.permutation(pool)]
    for p, s_ in zip(rest, seq):
        p["skin"] = s_
    st["skin_pool"] = pool
    st["skins_status"] = skins.get("status", "final")
    return raw


def sid_of(cell_id, seed):
    return "study1_%s_s%d" % (cell_id, seed)


def scene_rel(cell_id, seed):
    return "%s/%s.yaml" % (cell_id, sid_of(cell_id, seed))


def _with_clutter(mx, cell, seed, b, base, preplaced, counts_add, static_spec, id_prefix, near, partner=None, draws=20):
    """Pedestrians first, clutter second (plan 3.2 order 3 turned around, because straight hidden-source walks need free lanes): draw layouts whose objects
    keep every pedestrian path >= 0.45 m away (``avoid_paths``), copy the occluding objects into ``occluders``, and run the full study checks on the result
    (density band, occlusion interval, events, validator, keepouts, counts, S1 pairing); a draw that fails any check is rejected and a new one is made."""
    paths = [np.array(p["trajectory"]["xy"], float)[::4] for p in base["pedestrians"]]       # every 0.2 s (<= 0.28 m of path); path_clear 0.6 below = 0.45 + that gap
    pre = sl.clutter_entries({"clutter": [dict(e) for e in preplaced]}) if preplaced else []
    last, log = "", []
    for k in range(draws):
        try:
            relaxed = near and k >= int(mx["static"].get("near_relax_after_draws", 6))     # pedestrians that walk along the route leave no spot within 0.6 m of it: widen, and say so
            allx = make_layout(mx, cell["id"], seed, k, b, counts_add, preplaced=pre, id_prefix=id_prefix, near=near, avoid_paths=paths,
                               near_range=mx["static"]["near_route_range_relaxed_m"] if relaxed else None)
        except sl.LayoutError as e:
            last = "layout: " + str(e)[:300]
            log.append(last)
            continue
        scn = copy.deepcopy(base)
        scn["arena"]["clutter"] = entries_yaml(allx)
        occl = [o for o in scn["occluders"] if not str(o["id"]).startswith("clu_")]
        occl += [{"id": "clu_%s" % e["id"], "polygon": np.round(sl.entry_polygon(e), 4).tolist()} for e in allx if e.get("occludes")]
        scn["occluders"] = occl
        st_ = scn["study"]
        st_["static_spec"] = dict(static_spec)
        st_["static_level"] = cell["static"]
        st_["cell"] = cell["id"]
        scn["scenario_id"] = sid_of(cell["id"], seed)
        st_["layout_draw"] = k
        st_["near_route_range_m"] = list(mx["static"]["near_route_range_relaxed_m"] if relaxed else mx["static"]["near_route_range_m"])
        st_["near_route_relaxed"] = bool(relaxed)
        text = C.dump_scene(scn)
        rt = yaml.safe_load(text)
        res = sc.check_scene(rt, clearance_fn=C.clearance_fn_for(b, rt["arena"]["clutter"]), static_spec=static_spec, s1_partner=partner)
        bad = [c for c in res if not c.ok]
        if bad:
            last = "; ".join("%s: %s" % (c.name, c.detail) for c in bad)[:300]
            log.append(last)
            continue
        return text, rt, k, log
    raise sp.BuildFailed("clutter: %d layout draws failed; reasons %s" % (draws, sorted({l[:90] for l in log})[:6]))


def build_job(args):
    """Worker: one cell x seed. Returns a record dict (ok, text of the yaml, manifest fields) or a failure record. S2 cells need their S1 partner file on disk."""
    mxpath, cell_id, seed, skins, out_dir, timeout = args
    mx = C.load_matrix(mxpath)
    sp.SKINS = tuple(skins["pool"])
    cell = mx["cell_by_id"][cell_id]
    b = C.bundle(mx["maps"][cell["map"]]["name"], mx)
    t0 = time.time()
    rec = {"cell": cell_id, "seed": seed, "ok": False, "attempts": []}
    signal.signal(signal.SIGALRM, _alarm)
    signal.alarm(int(timeout))
    try:
        if cell["static"] == "S2":
            return _build_s2(mx, cell, seed, skins, out_dir, b, rec, t0)
        dyn_id = cell.get("dyn", cell_id)
        counts = mx["static"]["counts"][cell["map"]]
        for attempt in range(int(mx["outer_attempts"])):
            ar = {"attempt": attempt}
            rec["attempts"].append(ar)
            ctx = None
            try:
                rng = np.random.default_rng([mx["master_seed"], zlib.crc32(dyn_id.encode()), seed, attempt])
                first = cell["int"] in mx["clutter_first_interactions"]       # I4: its occluders are tall S1 objects, so the layout exists before the script
                lay0 = make_layout(mx, cell_id, seed, attempt, b, counts) if first else []
                ctx = sp.StudyCtx(rng, occ=b.occ, structure=b.structure, clutter=entries_yaml(lay0), map_name=mx["maps"][cell["map"]]["name"], duration=b.duration,
                                  vref=mx["vref"], t_lag=mx["t_lag"])
                ctx.min_exit = float(mx["min_exit_m"][cell["map"]])
                ctx.route_extension = mx.get("route_extension", "retrace")
                ctx.ext_guard = mx.get("post_encounter_guard")      # pilot: {keep_m, allowance_s}; absent (study matrix) = the unguarded sink leg
                ctx.d_in = float(mx.get("d_in_m", {}).get(cell["map"], 2.0))
                bg = mx.get("background", {})
                ctx.bg_max_cand, ctx.bg_t_in_min, ctx.bg_lanes = int(bg.get("max_cand", 200)), float(bg.get("t_in_min", 0.0)), bool(bg.get("lanes", False))
                ctx.bg_window_s = bg.get("window_s")
                ctx.bg_axis_only = bool(bg.get("axis_only", False))
                ctx.i6_max_cand = int(bg.get("i6_max_cand", {}).get(cell["dens"], 300))
                if mx.get("fast_clearance", False):
                    ctx.use_fast_clearance(mx["maps"][cell["map"]]["name"])
                high = cell["int"] == "I6" and cell["dens"] == "high"
                shift = mx["robustness"]["i6_high_shift_set_s"] if high else mx["robustness"]["default_shift_set_s"]
                if high:
                    ctx.rel_shifts = tuple(sorted({float(a - c) for a in shift for c in shift}))
                inter, builder, kw = plan(cell, seed, mx, b, rng)
                extra = {"shift_set_s": list(shift), "route_keepout_m": route_keepout(mx), "cell_dyn": dyn_id, "build_attempt": attempt,
                         "frontend_coast_s": dict(mx["occlusion"]["coast_s"]), "occlusion_bands_s": {k: list(v) for k, v in bands_of(mx).items()}}
                if high:
                    extra["density_strict"] = False
                scn = sp.make_scene(ctx, inter, builder, sid_of(cell_id, seed), seed, cell["dens"], attempts=int(mx["inner_attempts_mid"] if cell["dens"] != "low" and "inner_attempts_mid" in mx else mx["inner_attempts"]), cell=cell_id,
                                    start_mode=mx["start_mode"], extra_study=extra, **kw)
                scn = assign_skins(scn, skins, seed, cell_id)
                scn["study"]["interactions"] = interactions_of(scn)
                base = yaml.safe_load(C.dump_scene(scn))
                if first:
                    base["study"]["static_spec"], base["study"]["layout_draw"] = dict(counts), attempt
                    text = C.dump_scene(base)
                    rt = yaml.safe_load(text)
                    bad = [c for c in sc.check_scene(rt, clearance_fn=C.clearance_fn_for(b, rt["arena"]["clutter"]), static_spec=counts) if not c.ok]
                    if bad:
                        raise sp.BuildFailed("clutter-first checks: " + "; ".join("%s: %s" % (c.name, c.detail) for c in bad)[:500])
                    k = attempt
                else:
                    text, rt, k, _log = _with_clutter(mx, cell, seed, b, base, [], counts, counts, "S1", True)
                st = C.static_report(rt, b)
                rec.update(ok=True, text=text, md5=C.md5_text(text), static=st, elapsed_s=round(time.time() - t0, 1), counters=dict(ctx.stats))
                rec["manifest"] = manifest_row(mx, cell, seed, rt, st, rec["md5"], attempt, text)
                rec["manifest"]["layout_draw"] = k
                return rec
            except (sp.BuildFailed, sl.LayoutError) as e:
                ar["error"] = str(e)[:900]
                ar["counters"] = dict(getattr(ctx, "stats", {})) if ctx is not None else {}
        rec["error"] = "; ".join("attempt %d: %s" % (a["attempt"], a.get("error", "")[:300]) for a in rec["attempts"])
    except Timeout:
        rec["error"] = "timeout after %ds (attempts %s)" % (timeout, [a.get("error", "running")[:200] for a in rec["attempts"]])
    except Exception as e:                                           # noqa: BLE001  (a failed job is reported, never swallowed)
        rec["error"] = "EXC %s: %s" % (type(e).__name__, traceback.format_exc()[-900:])
    finally:
        signal.alarm(0)
    rec["elapsed_s"] = round(time.time() - t0, 1)
    return rec


def _build_s2(mx, cell, seed, skins, out_dir, b, rec, t0):
    """S2 = S1 partner scene (same pedestrians, byte-identical block) + as many extra objects of the same class mix, every pedestrian path >= 0.45 m away;
    the full study checks (density band, occlusion interval, events, S1 pairing) must still pass, else a new extra draw."""
    partner_id = cell["dyn"]
    ppath = os.path.join(out_dir, scene_rel(partner_id, seed))
    if not os.path.exists(ppath):
        rec["error"] = "S1 partner scene missing: %s" % ppath
        return rec
    s1 = yaml.safe_load(open(ppath))
    counts = mx["static"]["counts"][cell["map"]]
    f = int(mx["static"]["s2_factor"])
    add = {c: int(counts[c]) * (f - 1) for c in counts}
    spec = {c: int(counts[c]) * f for c in counts}
    s1_ents = sl.clutter_entries(s1["arena"])
    try:
        text, rt, k, _ = _with_clutter(mx, cell, seed, b, s1, s1_ents, add, spec, "S2", False, partner=s1)
    except (sp.BuildFailed, sl.LayoutError) as e:
        rec["error"] = "S2: %s" % str(e)[:600]
        rec["elapsed_s"] = round(time.time() - t0, 1)
        return rec
    rt["study"]["cell_dyn"], rt["study"]["build_attempt"] = partner_id, k
    stt = C.static_report(rt, b)
    rec.update(ok=True, text=text, md5=C.md5_text(text), static=stt, elapsed_s=round(time.time() - t0, 1), counters={})
    rec["manifest"] = manifest_row(mx, cell, seed, rt, stt, rec["md5"], k, text)
    return rec


def manifest_row(mx, cell, seed, scn, stat, md5, attempt, text):
    st = scn["study"]
    prm = st.get("params", {})
    d = {"cell": cell["id"], "map": mx["maps"][cell["map"]]["name"], "interaction": cell["int"], "density_band_name": cell["dens"], "density_band": st["density"]["band"],
         "density_level_nominal": st["density"]["level_nominal"], "density_max_in_view": st["density"]["max_in_view"], "n_persons": st["density"]["n_persons"],
         "static_level": cell["static"], "seed": seed, "scenario_id": scn["scenario_id"], "file": scene_rel(cell["id"], seed), "md5": md5, "bytes": len(text.encode()),
         "duration_s": scn["duration"], "start_mode": st["start_mode"], "build_attempt": attempt, "cell_dyn": st.get("cell_dyn", cell["id"]),
         "n_agents": len(scn["pedestrians"]), "skins_status": st.get("skins_status"), "params": prm, "events": st["events"], "sync_groups": st["sync_groups"],
         "static": stat, "frontend_coast_s": st.get("frontend_coast_s"), "route_length_m": st["route_length_m"], "t_goal_nominal_s": st["t_goal_nominal_s"]}
    return d


def write_queues(mx, out_dir, rows):
    ca, fa = mx["common_args"], dict(mx["frontend_args"], scot=SCOT_ARGS)
    d_in = mx["scene_dir_in_container"]
    fes = list(mx["frontends"])
    lines = {fe: [] for fe in fes}
    allq = []
    order = {c["id"]: i for i, c in enumerate(mx["cells"])}
    rows = sorted(rows, key=lambda r: (r["seed"], order[r["cell"]]))                # seed-major, then cell (D15)
    for k, r in enumerate(rows):
        mp = mx["maps"][[m for m in mx["maps"] if mx["maps"][m]["name"] == r["map"]][0]]
        dur = r["duration_s"]
        def line(fe):
            return "%s-s%d-%s --scene %s/%s --map %s --floor-z %s --duration %s --seed %d --start-mode %s %s %s" % (
                r["cell"], r["seed"], fe, d_in, r["file"], r["map"], mp["floor_z"], ("%.2f" % dur).rstrip("0").rstrip("."), r["seed"], mx["start_mode"], fa[fe], ca)
        rot = fes[k % len(fes):] + fes[:k % len(fes)]                                   # per-scene rotated front-end order
        for fe in rot:
            allq.append(line(fe))
        for fe in fes:
            lines[fe].append(line(fe))
    hdr = ("# study_v1 queue, generated by make_study_scenes.py (matrix %s). Run 1-up for formal results: FORMAL=1 run_queue_arena_par.sh <tag> <file>.\n"
           "# One run per line: <suffix> <arena_scot_run.sh args>. Scene durations include the 3 s progress-mode slack.\n")
    for fe in fes:
        open(os.path.join(out_dir, "queue_study1_%s.txt" % fe), "w").write(hdr % "matrix.yaml" + "\n".join(lines[fe]) + "\n")
    open(os.path.join(out_dir, "queue_study1_all.txt"), "w").write(hdr % "matrix.yaml" + "# order: seed-major, then cell, then the 4 front ends rotated per scene\n" + "\n".join(allq) + "\n")
    return len(allq)


def write_manifest(out_dir, rows, fails):
    rows = sorted(rows, key=lambda r: (r["cell"], r["seed"]))
    with open(os.path.join(out_dir, "manifest.jsonl"), "w") as f:
        for r in rows:
            f.write(json.dumps(C.plain(r), sort_keys=True) + "\n")
    cols = ["cell", "map", "interaction", "density_band_name", "density_level_nominal", "density_max_in_view", "n_persons", "static_level", "seed", "file", "md5", "bytes",
            "duration_s", "build_attempt", "n_agents", "skins_status", "n_objects", "cnt_low", "cnt_mid", "cnt_tall", "cnt_pole", "coverage_region", "min_gap_objects_m",
            "min_gap_wall_m", "S", "difficulty_0_10", "level_or_kind", "params"]
    with open(os.path.join(out_dir, "manifest.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for r in rows:
            s_, p_ = r["static"], r["params"]
            lk = p_.get("occlusion_level") or p_.get("agent_kind") or (p_.get("agent_kinds") and "+".join(p_["agent_kinds"])) or ""
            w.writerow([r["cell"], r["map"], r["interaction"], r["density_band_name"], r["density_level_nominal"], r["density_max_in_view"], r["n_persons"], r["static_level"],
                        r["seed"], r["file"], r["md5"], r["bytes"], r["duration_s"], r["build_attempt"], r["n_agents"], r["skins_status"], s_["n_objects"],
                        s_["counts"]["low"], s_["counts"]["mid"], s_["counts"]["tall"], s_["counts"]["pole"], s_.get("coverage_region"), s_.get("min_gap_objects_m"),
                        s_.get("min_gap_wall_m"), s_.get("S"), s_.get("difficulty_0_10"), lk, json.dumps(C.plain(p_), sort_keys=True)])
    json.dump(C.plain(fails), open(os.path.join(out_dir, "failures.json"), "w"), indent=1, sort_keys=True)


def select(mx, cells_arg, seeds_arg):
    ids = [c["id"] for c in mx["cells"]]
    if cells_arg:
        pats = cells_arg.split(",")
        ids = [i for i in ids if any(fnmatch.fnmatch(i, p) or i == p for p in pats)]
    seeds = [int(s) for s in seeds_arg.split(",")] if seeds_arg else list(mx["seeds"])
    return ids, seeds


def partial_path(out_dir):
    return os.path.join(out_dir, "manifest.partial.jsonl")


def load_partial(out_dir):
    rows, fails = {}, {}
    pp = partial_path(out_dir)
    if os.path.exists(pp):
        for l in open(pp):
            r = json.loads(l)
            k = (r["cell"], r["seed"])
            if r["ok"]:
                rows[k] = r["manifest"]
                fails.pop(k, None)
            else:
                fails[k] = r
                rows.pop(k, None)
    return rows, fails


def run_all(mx, mxpath, skins, out_dir, ids, seeds, jobs, resume=False, log_partial=True):
    os.makedirs(out_dir, exist_ok=True)
    recs = []
    timeout = int(mx["job_timeout_s"])
    done = load_partial(out_dir)[0] if resume else {}
    for phase in ("S1", "S2"):                       # S2 jobs read their S1 partner's file
        todo = [(mxpath, i, s, skins, out_dir, timeout) for i in ids if mx["cell_by_id"][i]["static"] == phase for s in seeds if (i, s) not in done]
        if not todo:
            continue
        with cf.ProcessPoolExecutor(max_workers=jobs, mp_context=mp.get_context("spawn")) as ex:
            futs = {ex.submit(build_job, a): a for a in todo}
            for fu in cf.as_completed(futs):
                r = fu.result()
                print("%-26s s%-2d %s %6.1fs %s" % (r["cell"], r["seed"], "ok  " if r["ok"] else "FAIL", r.get("elapsed_s", 0), "" if r["ok"] else r.get("error", "")[:160]), flush=True)
                if r["ok"]:
                    p = os.path.join(out_dir, scene_rel(r["cell"], r["seed"]))
                    os.makedirs(os.path.dirname(p), exist_ok=True)
                    open(p, "w").write(r.pop("text"))
                recs.append(r)
                if log_partial:
                    slim = {k: v for k, v in r.items() if k != "text"}
                    with open(partial_path(out_dir), "a") as f:
                        f.write(json.dumps(C.plain(slim), sort_keys=True) + "\n")
    return recs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--matrix", default=C.MATRIX_DEFAULT)
    ap.add_argument("--out", default=C.OUT_DEFAULT)
    ap.add_argument("--cells", default="")
    ap.add_argument("--seeds", default="")
    ap.add_argument("--skins", default="", help="skin table json {status, pool, similar}; default: matrix.yaml skins (placeholder)")
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--timeout", type=int, default=0, help="per-job wall-clock limit [s]; default: matrix job_timeout_s")
    ap.add_argument("--check", action="store_true", help="regenerate into a temp dir and compare md5 with the manifest in --out")
    ap.add_argument("--queues-only", action="store_true")
    ap.add_argument("--resume", action="store_true", help="skip cell x seed pairs already built (manifest.partial.jsonl); failed pairs are retried")
    ap.add_argument("--finalize", action="store_true", help="write manifest, failures and queues from manifest.partial.jsonl and stop")
    a = ap.parse_args()
    mx = C.load_matrix(a.matrix)
    skins = C.load_skins(mx, a.skins or None)
    if a.timeout:
        mx["job_timeout_s"] = a.timeout
    ids, seeds = select(mx, a.cells, a.seeds)
    if a.queues_only:
        rows = [json.loads(l) for l in open(os.path.join(a.out, "manifest.jsonl"))]
        print("queue lines:", write_queues(mx, a.out, rows))
        return 0
    if a.check:
        old = {}
        for l in open(os.path.join(a.out, "manifest.jsonl")):
            r = json.loads(l)
            old[(r["cell"], r["seed"])] = r["md5"]
        tmp = tempfile.mkdtemp(prefix="study_regen_")
        # S2 cells need their S1 partners: copy the partner files that exist
        recs = run_all(mx, a.matrix, skins, tmp, ids, seeds, a.jobs)
        bad = [(r["cell"], r["seed"]) for r in recs if not r["ok"] or old.get((r["cell"], r["seed"])) != r.get("md5")]
        print("regenerated %d, md5 mismatches/failures: %d %s" % (len(recs), len(bad), bad[:10]))
        return 1 if bad else 0
    t0 = time.time()
    recs = [] if a.finalize else run_all(mx, a.matrix, skins, a.out, ids, seeds, a.jobs, resume=a.resume)
    rows, pf = load_partial(a.out)
    fails = {k: {"cell": v["cell"], "seed": v["seed"], "error": v.get("error"), "attempts": v.get("attempts"), "elapsed_s": v.get("elapsed_s")} for k, v in pf.items()}
    write_manifest(a.out, list(rows.values()), list(fails.values()))
    nq = write_queues(mx, a.out, list(rows.values()))
    print("built %d/%d, failed %d, queue lines %d, %.0fs" % (sum(r["ok"] for r in recs), len(recs), sum(not r["ok"] for r in recs), nq, time.time() - t0))
    return 0


if __name__ == "__main__":
    sys.exit(main())
