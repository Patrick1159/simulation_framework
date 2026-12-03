"""Shared helpers of the study-scene generator and checker (phase 2): paths, matrix, map bundles (structure + occupancy map + keepouts), scene dump, static report."""
import hashlib
import json
import math
import os
import subprocess
import sys
from functools import lru_cache

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SCOT = os.path.dirname(HERE)                                   # harness/arena/scot
SF = os.path.abspath(os.path.join(SCOT, "..", "..", ".."))     # simulation_framework tree
for _p in (os.path.join(SF, "src", "scot_bench", "src"), SCOT):
    if _p not in sys.path:
        sys.path.insert(0, _p)
WORLDS = os.path.join(SCOT, "worlds")
MATRIX_DEFAULT = os.path.join(HERE, "matrix.yaml")

from scot_bench import scene_stats as ss            # noqa: E402
from scot_bench import study_primitives as sp       # noqa: E402
from scot_bench.survivability import load_map, static_clearance_fn   # noqa: E402


def load_matrix(path=None):
    mx = yaml.safe_load(open(path or MATRIX_DEFAULT))
    mx["cell_by_id"] = {c["id"]: c for c in mx["cells"]}
    return mx


def nominal_params(mx, map_ref):
    """(vref, t_lag) of the NOMINAL robot that scenes on a map are designed against (design / visibility / duration only; the planner's commanded
    vref is common_args --vref and is not changed). Matrix key ``nominal_robot: {M1: {vref: .., t_lag: ..}, ...}``; ``map_ref`` is the map key (M1) or the
    map name (scot_m1_corridor). Absent key or absent field = the global ``vref`` / ``t_lag`` (old behaviour, byte-identical scenes)."""
    nr = mx.get("nominal_robot") or {}
    key = map_ref if map_ref in mx.get("maps", {}) else next((k for k, v in mx.get("maps", {}).items() if v.get("name") == map_ref), map_ref)
    e = nr.get(key) or {}
    return float(e.get("vref", mx["vref"])), float(e.get("t_lag", mx["t_lag"]))


def load_skins(mx, path=None):
    if path:
        t = json.load(open(path))
        t.setdefault("status", "final")
        return t
    return dict(mx["skins"])


def md5_text(s):
    return hashlib.md5(s.encode()).hexdigest()


def plain(o):
    if isinstance(o, dict):
        return {str(k): plain(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [plain(v) for v in o]
    if isinstance(o, np.ndarray):
        return plain(o.tolist())
    if isinstance(o, np.generic):
        return o.item()
    return o


def dump_scene(d) -> str:
    return yaml.safe_dump(plain(d), default_flow_style=None, width=1 << 30, sort_keys=False)


def git_sha():
    try:
        sha = subprocess.check_output(["git", "-C", SF, "rev-parse", "--short", "HEAD"], stderr=subprocess.DEVNULL).decode().strip()
        dirty = subprocess.check_output(["git", "-C", SF, "status", "--porcelain"], stderr=subprocess.DEVNULL).decode().strip()
        return sha + ("+dirty" if dirty else "")
    except Exception:
        return "unknown"


def _box_poly(b, inflate=0.0):
    x0, y0, x1, y1 = b
    x0, y0, x1, y1 = x0 - inflate, y0 - inflate, x1 + inflate, y1 + inflate
    return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], float)


class MapBundle(object):
    """One study map: structure.json, occupancy map, free area, clutter keepouts (hidden regions, door mouths), reach points, route anchors."""

    def __init__(self, name, mx):
        self.name = name
        self.dir = os.path.join(WORLDS, name)
        raw = json.load(open(os.path.join(self.dir, "structure.json")))
        self.raw = raw
        self.structure = sp.Structure.from_dict(raw)
        self.occ = load_map(name, WORLDS)
        self.floor_z = float(raw.get("floor_z", 0.0))
        inf_r = float(mx["static"]["keepout_inflate_regions_m"])
        inf_d = float(mx["static"]["keepout_inflate_doors_m"])
        hidden = [r for r in raw.get("regions", []) if r.get("hidden")]
        self.hidden_regions = hidden
        self.keepouts = [_box_poly(r["box"], inf_r) for r in hidden] + [_box_poly(d["box"], inf_d) for d in raw.get("doors", [])]
        self.reach = [[0.5 * (r["box"][0] + r["box"][2]), 0.5 * (r["box"][1] + r["box"][3])] for r in hidden]
        self.res = float(raw.get("resolution", 0.05))
        self.nom_vref, self.nom_t_lag = nominal_params(mx, name)
        self.nom = ss.Nominal(self.structure.start, self.structure.goal, self.nom_vref, self.nom_t_lag, None)
        self.slack_s = float(mx["duration_slack_s"])
        self.duration = self.duration_for(12.0)
        self._anchors = None

    def duration_for(self, margin_s=12.0):
        """Scene length [s] = ceil((nominal route time + margin) / 0.05) * 0.05 + slack. ``margin_s`` 12.0 (matrix key ``duration_margin_s``, top level or per cell;
        crowd cells of matrix_v2 use 25.0 so that a robot slowed by the crowd is not scored as a timeout) is the D14 rule of every older scene."""
        base = math.ceil((self.nom.t_goal + float(margin_s)) / 0.05 - 1e-9) * 0.05
        return round(base + self.slack_s, 2)

    @property
    def route2(self):
        return [self.structure.start[:2], self.structure.goal[:2]]

    def anchors(self):
        """(s, side, region id): points of the route in front of a hidden region (side pocket, aisle, room door) and the walking side (+-1 along the route
        normal) that brings a pedestrian from the region onto the route. s = progress of the route point nearest to the region, lateral offset >= 1 m."""
        if self._anchors is None:
            nom = self.nom
            ds = 0.1
            ss_ = np.arange(0.0, nom.L + 1e-9, ds)
            rp = nom.point(ss_)
            out = []
            for r in self.hidden_regions:
                x0, y0, x1, y1 = r["box"]
                gx, gy = np.meshgrid(np.arange(x0 + 0.1, x1, 0.25), np.arange(y0 + 0.1, y1, 0.25))
                P = np.stack([gx.ravel(), gy.ravel()], 1)
                if not len(P):
                    continue
                D = np.linalg.norm(P[:, None, :] - rp[None, :, :], axis=2)         # (n_region_pts, n_route_pts)
                dm = D.min(axis=1)
                d_min = float(dm.min())
                near = dm <= d_min + 0.3                                            # the region's edge facing the route (the mouth)
                k = int(np.median(np.argmin(D[near], axis=1)))
                q = P[near][int(np.argmin(np.abs(np.argmin(D[near], axis=1) - k)))]
                s = float(ss_[k])
                lat = float((q - rp[k]) @ nom.normal(s))
                if d_min < 1.0 or d_min > 4.5 or not (7.5 <= s <= nom.L - 1.5):
                    continue
                out.append({"s": round(s, 2), "side": -1.0 if lat > 0 else 1.0, "region": r["id"], "dist_m": round(d_min, 2)})
            self._anchors = out
        return self._anchors

    def open_anchors(self, region_ids):
        """Crossing ranges inside OPEN (non-hidden) regions of the map (M3 lobby, M4 junction): the part of the route inside the region box, shrunk by 1 m at both
        ends, progress >= 7.5 m. Returns [{"s_range": [lo, hi], "region": id, "open": True}]; the side (towards the pedestrians' source) is drawn by the caller."""
        nom = self.nom
        ss_ = np.arange(0.0, nom.L + 1e-9, 0.1)
        P = nom.point(ss_)
        out = []
        for r in self.raw.get("regions", []):
            if r["id"] not in region_ids:
                continue
            x0, y0, x1, y1 = r["box"]
            ins = (P[:, 0] >= x0) & (P[:, 0] <= x1) & (P[:, 1] >= y0) & (P[:, 1] <= y1)
            if not ins.any():
                continue
            lo, hi = max(7.5, float(ss_[ins].min()) + 1.0), min(nom.L - 1.5, float(ss_[ins].max()) - 1.0)
            if hi > lo:
                out.append({"s_range": [round(lo, 2), round(hi, 2)], "region": r["id"], "open": True})
        return out

    def free_area(self):
        g = self.occ
        return float(g.free.sum() * g.res ** 2) if hasattr(g, "free") else None


_BUNDLES = {}


def bundle(name, mx):
    """Map bundle, cached per map AND per the matrix values a bundle depends on (nominal robot, slack, keepout inflation), so one process can build
    cells of different matrices (make_scenes.py: matrix.yaml and matrix_v2.yaml in one worker pool)."""
    key = (name, nominal_params(mx, name), float(mx["duration_slack_s"]), float(mx["static"]["keepout_inflate_regions_m"]),
           float(mx["static"]["keepout_inflate_doors_m"]))
    if key not in _BUNDLES:
        _BUNDLES[key] = MapBundle(name, mx)
    return _BUNDLES[key]


def clearance_fn_for(b: MapBundle, clutter_entries):
    polys = b.structure.all_polys() + [sp.clutter_polygon(e) for e in sp.clutter_entries(clutter_entries)]
    return static_clearance_fn(b.occ, polys)


def static_report(raw, b: MapBundle, with_surv=True):
    """Per-scene static report (scenes_spec): count per height class, footprint coverage, min gaps, survivability."""
    from scot_bench import static_layout as sl
    arena = raw.get("arena", {}) or {}
    rep = sl.layout_stats(arena, occ_map=b.occ, route=[raw["robot"]["start"][:2], raw["robot"]["goal"][:2]])
    out = {"counts": rep["counts"], "counts_by_role": rep["counts_by_role"], "n_objects": rep["n_objects"],
           "coverage_region": rep.get("coverage_region"), "coverage_map": rep.get("coverage_map"),
           "min_gap_objects_m": rep.get("min_gap_objects_m"), "min_gap_wall_m": rep.get("min_gap_wall_m"),
           "route_min_clearance_m": rep.get("route_min_clearance_m"), "route_min_clearance_objects_m": rep.get("route_min_clearance_objects_m"),
           "n_objects_in_region": rep.get("n_objects_in_region")}
    if with_surv:
        from scot_bench.survivability import score_scenario
        s = score_scenario(raw, map_name=b.name, maps_root=WORLDS, occ_map=b.occ)
        out.update(S=float(s.S), S_norm=float(s.S_norm), difficulty_0_10=float(s.difficulty_0_10), frac_cells_hit=float(s.frac_cells_hit))
    return out
