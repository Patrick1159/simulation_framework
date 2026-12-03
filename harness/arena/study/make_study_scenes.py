"""Scene generator core (library): one (cell, seed) -> one scene yaml. The CLI is make_scenes.py next to it, which builds the scenes/fb set from fb_cells.yaml.

Matrices: matrix.yaml (study_v1 / base family) and matrix_v2.yaml (scenes round, families A, B, C). A matrix holds every value that changes a scene.
Deterministic from master_seed: pedestrian stream rng = [master, crc32(dyn cell id), seed, attempt], static stream = layout_rng(master, id, seed) (separate),
skins from a third stream (crc32("skins")) applied AFTER the build, so a new skin table changes skin fields only, never a trajectory. A cell x seed that
cannot be built within `outer_attempts` is a reported failure; it is never silently resampled. No wall-clock value enters a scene: a job timeout only
decides whether a scene is built, never what it contains.
Byte identity holds in the scot-arena:noetic image ($SCOT_PY, numpy 1.26); another numpy / CPU can move I4 candidate choices and floats (round 3 report).
"""
import os
for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_k, "1")          # one thread per worker (fork + threaded BLAS hung in a test)
import copy
import os
import signal
import sys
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


def bg_conf(mx, cell):
    """Background configuration of a cell: matrix ``background`` overridden by the cell's ``background`` (keys of the crowd background: mode walkers|crowd,
    routes any|axis, clutter_first). Absent ``mode`` = walkers (old behaviour)."""
    c = dict(mx.get("background", {}))
    c.update(cell.get("background", {}) or {})
    if c.get("mode") == "crowd" and "routes" not in c:
        c["routes"] = "axis" if cell.get("int") == "I6" else "any"
    return c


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
        if bg_conf(mx, cell).get("mode") == "crowd":      # scenes round WP-E: no designed core, the crowd supplies all N persons
            from scot_bench import crowd_sim
            return "I6", crowd_sim.build_i6_crowd, {}
        return "I6", sp.build_i6, dict(dens=dens, accept_below=(dens == "high"))
    if I == "I7":     # scenes round: group crossing the route, then splitting; level cycles with the seed (as I4), size by seed parity (as I3) unless the cell has i7_size
        kw = dict(level=["short", "medium", "long"][(seed - 1) % 3], bands=bands, size=int(cell["i7_size"]) if cell.get("i7_size") else (2 if seed % 2 else 3), mode=cell.get("i7_mode", "across"))
        opn = b.open_anchors(mx.get("open_crossing", {}).get(cell["map"], []))
        if opn:        # M3 lobby / M4 junction: the crossing point is drawn inside the open region
            kw["s_range"] = tuple(opn[int(rng.integers(len(opn)))]["s_range"])
        return "I7", sp.build_i7, kw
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


BUILD_SKINS = ("arena_actor1", "arena_actor2")      # build-time placeholder skins (= study_primitives default); never the matrix pool, see build_job


def assign_skins(raw, skins, seed, cell_id):
    """Skins after the build (stream crc32('skins')): persons without replacement from the pool (cycling when exhausted); the I2 core pair as designed
    (similar: skin + its similar partner; distinct: two different skins). With a final skin table the I2 persons outside the core pair draw from the pool
    without the pair's skins, so skins stay pairwise distinct while N <= pool (a placeholder table keeps the old draw: its 2-skin pool has nothing left)."""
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
    avail = [x for x in pool if x not in set(used)] if (core and skins.get("status") == "final") else pool
    if not avail:
        avail = pool
    seq = []
    while len(seq) < len(rest):
        seq += [str(x) for x in rng.permutation(avail)]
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


def _set_layout(ctx, entries):
    """Replace the static clutter of a built StudyCtx (exactly what ``StudyCtx.__init__`` derives from it): polygons, occluders, clearance field, waypoint graph."""
    from scot_bench.survivability import static_clearance_fn
    from scot_bench.waypoint_graph import WaypointGraph, free_bounds
    ctx.clutter = sp.clutter_entries(entries)
    ctx.clutter_polys = [sp.clutter_polygon(e) for e in ctx.clutter]
    ctx.occluders = ctx.structure.occluding() + [("clu_%s" % e["id"], q) for e, q in zip(ctx.clutter, ctx.clutter_polys) if e.get("occludes")]
    ctx.clear_fn = static_clearance_fn(ctx.occ, ctx.structure.all_polys() + ctx.clutter_polys)
    ctx.exact_clear_fn = ctx.clear_fn
    ctx.graph = WaypointGraph.build(ctx.clear_fn, free_bounds(ctx.occ), clear=ctx._graph_clear)
    ctx._hidden = None
    ctx.fast_clear = False
    if ctx.__dict__.get("_fast_key"):
        ctx.use_fast_clearance(ctx._fast_key)


def _layout_after_core(builder, mx, cell_id, seed, attempt, b, counts):
    """Crowd cells (scenes round WP-E): the core builder runs on the empty map, then a layout is drawn that keeps every core path >= 0.45 m away, then the crowd is
    simulated among the objects (``make_scene`` calls ``add_crowd`` after the builder). A layout that cannot be drawn is a BuildFailed (a fresh core is tried)."""
    state = {"k": 0}

    def wrapped(ctx, **kw):
        built = builder(ctx, **kw)
        paths = [np.asarray(a.xy, float)[::4] for a in built.agents]
        k = state["k"]
        state["k"] += 1
        try:
            ents = make_layout(mx, cell_id, seed, attempt * 1000 + k, b, counts, avoid_paths=paths)
        except sl.LayoutError as e:
            raise sp.BuildFailed("layout after core: %s" % str(e)[:200])
        _set_layout(ctx, entries_yaml(ents))
        return built
    return wrapped


def build_job(args):
    """Worker: one cell x seed. Returns a record dict (ok, text of the yaml, manifest fields) or a failure record. S2 cells need their S1 partner file on disk."""
    mxsrc, cell_id, seed, skins, out_dir, timeout = args
    mx = mxsrc if isinstance(mxsrc, dict) else C.load_matrix(mxsrc)     # a matrix path, or a loaded matrix with per-cell overrides (make_scenes.py)
    sp.SKINS = BUILD_SKINS       # skin-neutral build: the build-time skins are placeholders (the final skins come from assign_skins below, matrix pool); module default = old behaviour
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
                margin_s = float(cell.get("duration_margin_s", mx.get("duration_margin_s", 12.0)))
                duration_s = b.duration_for(margin_s)
                bgc = bg_conf(mx, cell)
                crowd = bgc.get("mode") == "crowd"
                first = cell["int"] in mx["clutter_first_interactions"]       # I4: its occluders are tall S1 objects, so the layout exists before the script
                after_core = crowd and not first and bgc.get("layout", "after_core") == "after_core"       # crowd cells: core script, then the layout around the core paths, then the crowd (it walks around the objects; a layout drawn around 12-16 crowd paths does not exist)
                lay0 = make_layout(mx, cell_id, seed, attempt, b, counts) if first else []
                ctx = sp.StudyCtx(rng, occ=b.occ, structure=b.structure, clutter=entries_yaml(lay0), map_name=mx["maps"][cell["map"]]["name"], duration=duration_s,
                                  vref=b.nom_vref, t_lag=b.nom_t_lag,             # nominal robot of the map (matrix nominal_robot; absent = global vref / t_lag)
                                  allow_hidden_dwell=bool(mx.get("occlusion", {}).get("allow_hidden_dwell", False)))      # WP-C: I4 long by walk - dwell - walk in a shadow (key absent = off, old scenes unchanged)
                ctx.min_exit = float(mx["min_exit_m"][cell["map"]])
                ctx.route_extension = mx.get("route_extension", "retrace")
                ctx.ext_guard = mx.get("post_encounter_guard")      # pilot: {keep_m, allowance_s}; absent (study matrix) = the unguarded sink leg
                ctx.d_in = float(mx.get("d_in_m", {}).get(cell["map"], 2.0))
                bg = mx.get("background", {})
                ctx.bg_max_cand, ctx.bg_t_in_min, ctx.bg_lanes = int(bg.get("max_cand", 200)), float(bg.get("t_in_min", 0.0)), bool(bg.get("lanes", False))
                ctx.bg_window_s = bg.get("window_s")
                ctx.bg_axis_only = bool(bg.get("axis_only", False))
                ctx.bg_mode = "crowd" if crowd else "walkers"           # scenes round WP-E: background persons from an offline social-force simulation (crowd_sim.add_crowd)
                ctx.crowd_routes = bgc.get("routes", "any")
                ctx.clock = cell.get("clock", mx.get("clock", "person"))              # scenes round: "scene" = one sync group / trigger for every person of the scene (absent: study_v1 behaviour)
                npd = cell.get("n_peds", mx.get("n_peds"))      # total persons (core + background); make_scenes.py sets the cell key for the A family (N = 4/8/12/16)
                ctx.n_peds = None if npd in (None, "") else int(npd)
                ctx.person_occ_stats = bool(mx.get("person_occlusion_stats", False))
                ctx.i6_max_cand = int(bg.get("i6_max_cand", {}).get(cell["dens"], 300))
                if mx.get("fast_clearance", False):
                    ctx.use_fast_clearance(mx["maps"][cell["map"]]["name"])
                    ctx._fast_key = mx["maps"][cell["map"]]["name"]
                high = cell["int"] == "I6" and cell["dens"] == "high"
                shift = mx["robustness"]["i6_high_shift_set_s"] if high else mx["robustness"]["default_shift_set_s"]
                if high:
                    ctx.rel_shifts = tuple(sorted({float(a - c) for a in shift for c in shift}))
                inter, builder, kw = plan(cell, seed, mx, b, rng)
                if after_core:
                    builder = _layout_after_core(builder, mx, cell_id, seed, attempt, b, counts)
                extra = {"shift_set_s": list(shift), "route_keepout_m": route_keepout(mx), "cell_dyn": dyn_id, "build_attempt": attempt,
                         "frontend_coast_s": dict(mx["occlusion"]["coast_s"]), "occlusion_bands_s": {k: list(v) for k, v in bands_of(mx).items()}}
                if high:
                    extra["density_strict"] = False
                scn = sp.make_scene(ctx, inter, builder, sid_of(cell_id, seed), seed, cell["dens"], attempts=int(mx["inner_attempts_mid"] if cell["dens"] != "low" and "inner_attempts_mid" in mx else mx["inner_attempts"]), cell=cell_id,
                                    start_mode=mx["start_mode"], extra_study=extra, **kw)
                if crowd:                                           # what the crowd simulation did (study.params): mode, parameter set, repair iterations, achieved in-view level
                    ci = dict(getattr(ctx, "crowd_info", {}))
                    scn["study"]["bg_mode"] = "crowd"
                    scn["study"]["params"].update(ci)
                if margin_s != 12.0:                                # default margin: key absent, so older scenes stay byte-identical
                    scn["study"]["params"]["duration_margin_s"] = margin_s
                scn = assign_skins(scn, skins, seed, cell_id)
                scn["study"]["interactions"] = interactions_of(scn)
                base = yaml.safe_load(C.dump_scene(scn))
                if first or after_core:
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


def draw_skins(pool, persons_ids, seed, mode):
    """Skin per person id. distinct: a permutation of the pool, cycled when there are more persons than skins. identical: one skin, the first of the permutation.
    Own rng stream (crc32 'pilot_skins', seed): the pilot variants and the identical-skin copies of the A family draw from it."""
    rng = np.random.default_rng([zlib.crc32(b"pilot_skins"), int(seed)])
    perm = [str(x) for x in rng.permutation(pool)]
    ids = sorted(persons_ids)
    if mode == "identical":
        return {i: perm[0] for i in ids}
    seq = []
    while len(seq) < len(ids):
        seq += [str(x) for x in rng.permutation(pool)] if seq else perm
    return {i: s for i, s in zip(ids, seq)}


def identical_copy(text):
    """Identical-skin copy of a built scene (A family I7c cells, `_id`): same geometry, every person the same skin (draw_skins mode 'identical' over the
    scene's skin pool), scenario_id + '_id'. Removes appearance as a cue; the original is the 'distinct' variant. Only `skin:` of person entries and the skin
    metadata change. (Was wpF/wpG mk_identical.py of the scenes round, 2026-11-26.)"""
    raw = yaml.safe_load(text)
    seed = int(raw["study"]["seed"])
    pool = list(raw["study"]["skin_pool"])
    persons = [p for p in raw["pedestrians"] if "kind" not in p]
    sk = draw_skins(pool, [p["id"] for p in persons], seed, "identical")
    for p in persons:
        p["skin"] = sk[p["id"]]
    raw["scenario_id"] = raw["scenario_id"] + "_id"
    st = raw["study"]
    st["skin_mode"] = "identical"
    st["skin_assignment"] = {int(k): v for k, v in sk.items()}
    st["repeat_count"] = len(sk) - len(set(sk.values()))
    st.setdefault("params", {})["skin_mode"] = "identical"
    st["params"]["similar_appearance"] = True
    return C.dump_scene(raw)
