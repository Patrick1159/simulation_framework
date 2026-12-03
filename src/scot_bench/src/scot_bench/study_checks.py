"""Study-scene checks (plan scene_build_plan.md sec. 4.5, run after ``validate_scenario``).

:func:`check_scene` takes the scene dict (as written by ``study_primitives.assemble_scene``: top-level ``study``, ``design``, ``arena`` blocks, per-agent
``start`` blocks) and returns a list of :class:`Check`. Every check is recomputed from the scene alone (nominal robot, occluders in the scene, trajectories);
nothing is trusted from the designed numbers in ``study`` except to compare against them.

Checks (name: rule):
  validator                       ``validate_scenario(..., held_onset=study.held_onset)`` is clean
  progress_compatible             every agent has a ``start`` block, tau* <= onset, no pre-roll, no crossing primitives, sync groups cover pairs
  held_invisible_until_trigger    the held pose is invisible for all nominal poses up to s_on + 1 (time mode) and s* + 2 (progress mode), +-0.5 m lateral
  shift_robust                    independent +-3 s group shifts keep undesignated pairs >= PED_GAP_MARGIN apart
  density_band                    recomputed 1-s sustained in-view person level is in the band and equals the designed one (scenes with study.n_peds: N equals the request, levels are labels)
  occlusion_level                 I7: longest person-person run of a core member (all agents occlude) in the band; I4: visible -> blocked -> visible pattern with blocked time in the level band; I9: blocked time before first view in band
  events_consistent               every designed event matches the recomputed one (+-0.1 s)
  duration_cover                  scene duration >= queue duration (or nominal t_goal + 12 s)
  speed_band                      persons 1.0-1.4 m/s, I10 agents 0.3-1.0 m/s (designed cruise speed ``meta.v``)
  skins                           distinct skins among persons while the pool allows, except a flagged similar pair
  crowd_background                (study.bg_mode == "crowd") every person outside the designed core is a crowd person (tag "crowd") with the one scene sync group,
                                  and every standing interval after its onset lies inside a "yield" dwell (the simulated motion program)
  static_ped_clear                agent paths keep >= radius + 0.2 m from every clutter polygon
  static_route_keepout            clutter keeps >= 0.9 m from the route except role ``near_route``
  static_counts (optional)        clutter counts per class equal ``static_spec``
  s2_pairing (optional)           pedestrian blocks equal the S1 partner scene's (md5)
"""
import hashlib
import json
import math
from dataclasses import dataclass
from typing import Dict, List, Optional

import numpy as np

from . import geometry as geo
from . import scene_stats as ss
from .scenario import scenario_from_dict
from .validator import PED_GAP_MARGIN, standing_intervals, validate_scenario


@dataclass
class Check:
    name: str
    ok: bool
    detail: str = ""

    def __str__(self):
        return "%s %s %s" % ("PASS" if self.ok else "FAIL", self.name, self.detail)


def _peds_md5(raw: dict) -> str:
    return hashlib.md5(json.dumps(raw["pedestrians"], sort_keys=True).encode()).hexdigest()


def check_scene(raw: dict, clearance_fn=None, queue_duration: Optional[float] = None, s1_partner: Optional[dict] = None, static_spec: Optional[dict] = None,
                n_shift: int = 20, skip=()) -> List[Check]:
    scn = scenario_from_dict(raw)
    nom = ss.Nominal.from_scene(raw)
    st = raw.get("study", {}) or {}
    trajs = ss.trajs_of(scn)
    polys = ss.static_polys(scn)
    ped = {p.id: p for p in scn.pedestrians}
    raw_ped = {p["id"]: p for p in raw["pedestrians"]}
    out: List[Check] = []

    def add(name, ok, detail=""):
        if name not in skip:
            out.append(Check(name, bool(ok), detail))

    rep = validate_scenario(scn, trajs=trajs, clearance_fn=clearance_fn, held_onset=bool(st.get("held_onset", False)))
    add("validator", rep.ok, str(rep))

    # ---- progress compatibility
    probs = []
    groups = {pid: None for pid in ped}
    for g, ids in (st.get("sync_groups") or {}).items():
        for i in ids:
            groups[i] = g
    for pid, p in ped.items():
        s = raw_ped[pid].get("start")
        tr = p.trajectory
        if not s:
            probs.append("ped %d has no start block" % pid)
            continue
        on = trajs[pid].onset
        if s["tau_trigger_s"] > on + 1e-6:
            probs.append("ped %d tau* %.2f > onset %.2f" % (pid, s["tau_trigger_s"], on))
        if tr.get("type") != "timed" or tr.get("t0", 0.0) < -1e-9:
            probs.append("ped %d has pre-roll / non-timed trajectory" % pid)
        if groups.get(pid) != s["sync_group"]:
            probs.append("ped %d sync group mismatch" % pid)
        if abs(s["tau_trigger_s"] - (nom.t_lag + s["s_trigger_m"] / nom.vref)) > 1e-3:
            probs.append("ped %d tau* != t_lag + s*/vref" % pid)
    for pr in scn.pairs:
        if len({groups.get(i) for i in pr["ids"]}) != 1:
            probs.append("pair %s spans sync groups" % (pr["ids"],))
    add("progress_compatible", not probs, "; ".join(probs[:4]))

    # ---- held pose invisible, both modes
    probs = []
    for pid, p in ped.items():
        s = raw_ped[pid].get("start")
        if not s:
            continue
        on = trajs[pid].onset
        s_on = ss.s_on_of(on, nom.vref, nom.t_lag)
        for mode, lim in (("time", s_on + 1.0), ("progress", max(s["s_trigger_m"] + ss.S_EXTRA, s_on + 1.0))):
            if ss.held_visible(trajs[pid].xy[0], p.radius, nom, polys, lim):
                probs.append("ped %d held pose visible in %s mode (progress <= %.1f m)" % (pid, mode, lim))
    add("held_invisible_until_trigger", not probs, "; ".join(probs[:4]))

    # ---- shift robustness
    des = [frozenset(pr["ids"]) for pr in scn.pairs]
    tau = {}
    for pid in ped:
        s = raw_ped[pid].get("start")
        if s:
            tau[groups[pid]] = s["tau_trigger_s"]
    if len(set(groups.values())) <= 1:        # one scene clock (study.clock == "scene") or a single designed group: all relative timing is fixed, nothing to shift against
        add("shift_robust", True, "single sync group: nominal timing only (validator ped_overlap / ped_proximity)")
    else:
        sr = ss.shift_robust(trajs, groups, {i: p.radius for i, p in ped.items()}, tau, des, PED_GAP_MARGIN, n_shift,
                             shift_set=tuple(st.get("shift_set_s") or ss.SHIFT_SET))
        add("shift_robust", sr["ok"], "worst gap %s over %d draws; %s" % (None if sr["worst_gap"] is None else round(sr["worst_gap"], 2), sr["n_draws"], sr["bad"][:2]))

    # ---- density band
    dens = ss.density_level(trajs, scn, nom, polys)
    lo, hi = st.get("density", {}).get("band", [0, 99])
    dd = st.get("density", {})
    if "n_peds" in st:       # scenes round: N is the input, the band is a label; check N and that the recorded labels are the recomputed ones
        dpo = ss.density_level(trajs, scn, nom, polys, person_occlusion=True)
        nper = sum(1 for p in scn.pedestrians if p.is_person)
        ok = (nper == st["n_peds"] and dens["level"] == dd.get("level_nominal", dens["level"]) and dd.get("level_static_only", dens["level"]) == dens["level"]
              and dd.get("level_person_occl", dpo["level"]) == dpo["level"])
        add("density_band", ok, "N %d (requested %s), in-view level static-only %d, with person occlusion %d (label, no band required)" % (nper, st["n_peds"], dens["level"], dpo["level"]))
        dd = None
    elif dd.get("strict", True):
        ok = lo <= dens["level"] <= hi and dens["level"] == dd.get("level_nominal", dens["level"])
    else:       # I6 high (coordinator 2026-11-22): the label is kept, the achieved level is reported; only consistency and the upper bound are checked
        ok = dens["level"] <= hi and dens["level"] == dd.get("level_nominal", dens["level"])
    if dd is not None:
        add("density_band", ok, "level %d (max in view %d), band [%d, %d], designed %s" % (dens["level"], dens["max"], lo, hi, st.get("density", {}).get("level_nominal")))

    # ---- occlusion level + events
    inter = st.get("interaction")
    prm = st.get("params", {})
    core = prm.get("design_core_ids", [])
    ev_probs = []
    t_grid, vis = ss.nominal_visibility(trajs, nom, polys, ids=[p.id for p in scn.pedestrians])
    if inter in ("I4", "I9"):
        lo_o, hi_o = prm["occlusion_band_s"]
        pid = core[0]
        if inter == "I4":
            pat = ss.i4_pattern(vis[pid], t_grid)
            ok = pat is not None and lo_o - 1e-9 <= pat["dur"] < hi_o and abs(pat["dur"] - prm["occlusion_designed_s"]) <= 0.1
            add("occlusion_level", ok, "recomputed %s, band [%.2f, %.2f), designed %s" % (None if pat is None else round(pat["dur"], 2), lo_o, hi_o, prm["occlusion_designed_s"]))
        else:
            em = ss.emergence(vis[pid], t_grid, nom, trajs[pid].xy)
            ok = em is not None and lo_o - 1e-9 <= em["blocked_s"] < hi_o and abs(em["blocked_s"] - prm["blocked_designed_s"]) <= 0.1
            add("occlusion_level", ok, "recomputed %s, band [%.2f, %.2f), designed %s" % (None if em is None else round(em["blocked_s"], 2), lo_o, hi_o, prm["blocked_designed_s"]))
    if inter == "I7":
        lo_o, hi_o = prm["occlusion_band_s"]
        po = ss.person_occlusion(trajs, nom, polys, ids=[p.id for p in scn.pedestrians if p.is_person])
        dur = max([x["dur"] for i in core for x in po.get(i, [])], default=0.0)
        ok = lo_o - 1e-9 <= dur < hi_o and abs(dur - prm["person_occlusion_designed_s"]) <= 0.1
        add("occlusion_level", ok, "person-person recomputed %.2f, band [%.2f, %.2f), designed %s" % (dur, lo_o, hi_o, prm["person_occlusion_designed_s"]))
    for e in st.get("events", []):
        k, ids, t_e = e["kind"], e["ids"], e["t"]
        if k in ("stop_start", "stop_end", "turn_back"):
            dws = ped[ids[0]].trajectory["meta"].get("dwells", [])
            tt = t_e if k != "stop_end" else t_e
            hit = [d for d in dws if abs((d[1] if k == "stop_end" else d[0]) - tt) <= 0.1]
            if not hit:
                ev_probs.append("%s t=%.2f not in dwells %s" % (k, t_e, dws))
            elif k == "turn_back" and hit[0][2] != "reverse":
                ev_probs.append("turn_back dwell is a %s" % hit[0][2])
        elif k == "crossing":
            pc = ss.pair_closest(trajs[ids[0]], trajs[ids[1]])
            if abs(pc["t"] - t_e) > 0.1:
                ev_probs.append("crossing t=%.2f vs recomputed %.2f" % (t_e, pc["t"]))
            pr = [q for q in scn.pairs if set(q["ids"]) == set(ids)]
            if not pr:
                ev_probs.append("crossing without a designated pair")
        elif k in ("robot_closest", "agent_cross", "agent_headon_closest"):
            i0 = e["params"].get("centre_agent", ids[0])
            cl = ss.closest_to_robot(trajs[i0], nom)
            if abs(cl["t"] - t_e) > 0.1:
                ev_probs.append("%s t=%.2f vs recomputed %.2f" % (k, t_e, cl["t"]))
        elif k in ("occlusion_start", "occlusion_end"):
            pat = ss.i4_pattern(vis[ids[0]], t_grid)
            tt = None if pat is None else (pat["t0"] if k == "occlusion_start" else pat["t1"])
            if tt is None or abs(tt - t_e) > 0.1:
                ev_probs.append("%s t=%.2f vs recomputed %s" % (k, t_e, tt))
        elif k == "emergence":
            em = ss.emergence(vis[ids[0]], t_grid, nom, trajs[ids[0]].xy)
            if em is None or abs(em["t_emerge"] - t_e) > 0.1:
                ev_probs.append("emergence t=%.2f vs recomputed %s" % (t_e, em))
    add("events_consistent", not ev_probs, "; ".join(ev_probs[:4]))

    # ---- duration, speeds, skins
    need = nom.t_goal + 12.0 - 1e-6 if queue_duration is None else queue_duration
    add("duration_cover", scn.duration >= need, "duration %.2f, needs %.2f" % (scn.duration, need))
    probs = []
    for pid, p in ped.items():
        v = p.trajectory["meta"].get("v")
        lo_v, hi_v = (1.0, 1.4) if p.is_person else (0.3, 1.0)
        if v is None or not (lo_v - 0.02 <= v <= hi_v + 0.02):
            probs.append("ped %d cruise speed %s outside [%.1f, %.1f]" % (pid, v, lo_v, hi_v))
    add("speed_band", not probs, "; ".join(probs[:3]))
    persons = [p for p in scn.pedestrians if p.is_person]
    pool = st.get("skin_pool", [])
    skins = [p.skin for p in persons]
    sim = prm.get("similar_appearance", False) or st.get("skin_mode") == "identical"   # pilot P2: every person the same skin by design
    distinct = len(set(skins)) == len(skins) if len(skins) <= len(pool) else len(set(skins)) >= min(len(pool), len(skins))
    add("skins", distinct or sim, "skins %s pool %d similar=%s" % (skins, len(pool), sim))

    # ---- crowd background (scenes round WP-E): only what the simulated persons need to pass honestly; no rule is relaxed for the other agents
    if st.get("bg_mode") == "crowd":
        probs = []
        core_ids = set(core)
        for pid, p in ped.items():
            if not p.is_person or pid in core_ids:
                continue
            meta = p.trajectory["meta"]
            if "crowd" not in meta.get("tags", []):
                probs.append("ped %d is neither core nor crowd" % pid)
            if groups.get(pid) != next(iter(set(groups.values()))) or len(set(groups.values())) != 1:
                probs.append("ped %d not on the one scene clock" % pid)
            dw = [(a, b) for a, b, k in meta.get("dwells", []) if k == "yield"]
            for a, b in standing_intervals(trajs[pid]):
                if a > trajs[pid].onset + 0.3 and not any(a >= da - 0.3 and b <= db + 0.3 for da, db in dw):
                    probs.append("ped %d stands [%.2f, %.2f] outside a yield dwell" % (pid, a, b))
        add("crowd_background", not probs, "; ".join(probs[:3]) or "%d crowd persons" % sum(1 for p in ped.values() if p.is_person and p.id not in core_ids))

    # ---- static clutter
    clut = (raw.get("arena", {}) or {}).get("clutter", []) or []
    from .study_primitives import clutter_entries, clutter_polygon
    ents = clutter_entries(clut)
    cpolys = [clutter_polygon(e) for e in ents]
    probs = []
    for pid, p in ped.items():
        for e, cp in zip(ents, cpolys):
            d = float(np.min(geo.points_polygon_distance(trajs[pid].xy[::2], cp)))
            if d < p.radius + 0.2 - 1e-6:
                probs.append("ped %d passes %.2f m from clutter %s" % (pid, d, e["id"]))
                break
    add("static_ped_clear", not probs, "; ".join(probs[:3]))
    probs = []
    keep = st.get("route_keepout_m", 0.9)           # None: objects may sit on the route (the reference path comes from the global planner)
    for e, cp in zip(ents, cpolys):
        kp = keep.get(e["cls"], 0.9) if isinstance(keep, dict) else keep        # dict: per height class (study matrix)
        if e.get("role") == "near_route" or kp is None:
            continue
        keep_e = kp
        pts = nom.route_points(0.1)
        d = float(np.min(geo.points_polygon_distance(pts, cp)))
        if d < keep_e - 1e-6:
            probs.append("clutter %s %.2f m from the route" % (e["id"], d))
    add("static_route_keepout", not probs, "; ".join(probs[:3]))
    if static_spec is not None:
        cnt = {}
        for e in ents:
            cnt[e["cls"]] = cnt.get(e["cls"], 0) + 1
        add("static_counts", all(cnt.get(k, 0) == v for k, v in static_spec.items()), "counts %s vs spec %s" % (cnt, static_spec))
    if s1_partner is not None:
        add("s2_pairing", _peds_md5(raw) == _peds_md5(s1_partner), "pedestrian block md5 %s vs partner %s" % (_peds_md5(raw)[:8], _peds_md5(s1_partner)[:8]))
    return out


def summarize(checks: List[Check]) -> str:
    return "\n".join(str(c) for c in checks)
