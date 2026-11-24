"""Calibration of the SCOT tracker's perception parameters from simulation ground truth.

  python -m scot_bench.calibrate --run-dir RUN [--run-dir RUN2 ...] --out-dir OUT [options]

Inputs per run directory (written by scripts/bag_to_csv.py): gt.csv, detections.csv,
camera_optical.csv, optional meta.json (fx) and scenario.yaml (occluder polygons, pedestrian radii).
Outputs in OUT: calibration.yaml (block for scot_tracker.yaml), calibration.json (all numbers),
calibration_report.md, p_d.png, residuals.png, clutter.png.

What is estimated (all against the planar GT pedestrian centres):

  P_D(depth)   fraction of frames in which a GT pedestrian that is inside the FOV and not occluded by
               a known polygon / another pedestrian has a detection within ``match_gate``; binned
               over AXIAL depth z (distance along the optical axis, not Euclidean range), adjacent bins merged until ``pd_min_count`` samples, Wilson 95 % CI;
               exported as a piecewise-linear table (constant beyond the end points).
  lambda_fa    detections that match no GT pedestrian and lie in the FOV, per frame and per
               m^2 of FOV area tan(fov/2)*(z_max^2 - z_min^2) (axial depth limits); Poisson (Garwood) 95 % CI.
  noise model  residual (detection - GT) decomposed in camera axes (lateral = optical x, right
               positive; depth = optical z projected on the plane), fitted jointly by Gaussian
               maximum likelihood to the model of DOA umap/scot/cv_filter.h::measurementCovariance
                   var_lat(z) = (z*sigma_px/fx)^2 + sigma_body^2
                   var_dep(z) = (depth_quad*z^2)^2 + sigma_body^2
               with z the GT depth along the optical axis. Bootstrap CI over (run, time-block) clusters.
               ``bias_mode='include'`` fits second moments about 0 (R then also covers the mean
               offset, which the tracker does not subtract); ``'remove'`` fits about the mean and the
               offsets are reported as ``bias_lat`` / ``bias_dep``.

Caveats written into the report: frames are correlated (CIs optimistic for P_D and lambda_fa);
occluders that are not in the scenario / world info count as missed detections; planar GT means the
camera pitch is ignored (|pitch| is reported); lambda_fa counts clutter only, not new-target births.
"""
import argparse
import json
import math
import os
import sys
from dataclasses import dataclass, field, asdict
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import minimize
from scipy.stats import chi2

from . import plots
from .detmatch import match_run
from .io_csv import (CameraTrack, DetFrame, GT, load_camera_optical_csv, load_detections_csv, load_gt_csv)
from .labeler import FovParams, fov_mask, ped_visibility
from .stats import block_ids, bootstrap_blocks, poisson_ci, wilson_ci


@dataclass
class CalibConfig:
    fov_deg: float = 86.0            # [deg] full horizontal FOV (tracker: fov_half_angle_deg * 2)
    min_depth: float = 0.3           # [m] axial depth z (optical axis), tracker: fov_min_depth
    max_depth: float = 7.0           # [m] axial depth z (optical axis), tracker: fov_max_depth
    fov_margin_deg: float = 2.0      # [deg] P_D only counts GT this far inside each FOV edge
    range_margin: float = 0.1        # [m] ... and this far inside the depth limits
    match_gate: float = 0.75         # [m] detection <-> GT association gate
    min_obstacle_z: float = 0.1      # [m] tracker ground filter (odom z of the centroid)
    ped_radius: float = 0.25         # [m] disc radius for pedestrian-on-pedestrian occlusion
    pd_bin_width: float = 0.5        # [m] initial P_D bin width
    pd_min_count: int = 50           # samples per (merged) P_D bin
    clutter_band_width: float = 1.0  # [m] axial-depth bands of the clutter density plot
    fx: float = 554.38               # [px] focal length if no meta.json / camera_info
    bias_mode: str = "include"       # 'include' | 'remove'
    residuals_include_occluded: bool = False
    n_boot: int = 100
    block_s: float = 2.0             # [s] bootstrap block length
    seed: int = 0
    max_cam_gap: float = 0.05        # [s] max |frame stamp - camera pose stamp|


@dataclass
class RunData:
    run_id: str
    gt: GT
    frames: List[DetFrame]
    cam: CameraTrack
    occluders: List[Tuple[str, np.ndarray]] = field(default_factory=list)
    ped_radius: object = 0.25
    fx: Optional[float] = None


def load_run(run_dir: str, scenario: Optional[str] = None, run_id: Optional[str] = None) -> RunData:
    meta = {}
    mp = os.path.join(run_dir, "meta.json")
    if os.path.exists(mp):
        meta = json.load(open(mp))
    occ, rad = [], 0.25
    sp = scenario or (os.path.join(run_dir, "scenario.yaml") if os.path.exists(os.path.join(run_dir, "scenario.yaml")) else None)
    if sp:
        from .scenario import load_scenario
        scn = load_scenario(sp)
        occ = [(o.id, np.array(o.polygon, float)) for o in scn.occluders]
        rad = {p.id: p.radius for p in scn.pedestrians}
    return RunData(run_id or os.path.basename(os.path.normpath(run_dir)),
                   load_gt_csv(os.path.join(run_dir, "gt.csv")),
                   load_detections_csv(os.path.join(run_dir, "detections.csv")),
                   load_camera_optical_csv(os.path.join(run_dir, "camera_optical.csv")),
                   occ, rad, meta.get("fx"))


# ------------------------------------------------------------------ per-run collection
def _ped_rad(rad, g):
    return float(rad[g]) if isinstance(rad, dict) and g in rad else (0.25 if isinstance(rad, dict) else float(rad))


def collect_run(run: RunData, cfg: CalibConfig, run_idx: int = 0) -> Dict:
    """Raw samples of one run: P_D trials, clutter counts, matched residuals."""
    fov_full = FovParams(cfg.fov_deg, cfg.min_depth, cfg.max_depth)
    fov_in = FovParams(cfg.fov_deg - 2.0 * cfg.fov_margin_deg, cfg.min_depth + cfg.range_margin,
                       cfg.max_depth - cfg.range_margin)
    ci = [run.cam.index(fr.t, cfg.max_cam_gap) for fr in run.frames]
    keep = [k for k, c in enumerate(ci) if c >= 0]
    frames = [run.frames[k] for k in keep]
    ci = np.array([ci[k] for k in keep], dtype=int)
    out = {"run_idx": run_idx, "n_frames": len(frames), "n_frames_no_pose": len(run.frames) - len(frames),
           "n_det_nonfinite": 0,
           "pd": {"range": [], "hit": [], "t": []},
           "clutter": {"range": [], "t": []},
           "res": {"z": [], "x": [], "e_lat": [], "e_dep": [], "t": [], "cz_ratio": []},
           "pitch_abs_max": float(np.max(np.abs(run.cam.pitch[ci]))) if len(ci) else 0.0}
    if not frames:
        return out
    ft = np.array([fr.t for fr in frames])
    cxy, cyaw = run.cam.xy[ci], run.cam.yaw[ci]
    rad = run.ped_radius
    vis_in = ped_visibility(run.gt, ft, cxy, cyaw, run.occluders, fov_in, rad)
    vis_full = ped_visibility(run.gt, ft, cxy, cyaw, run.occluders, fov_full, rad)
    matches = match_run(run.gt, frames, cfg.match_gate, cfg.min_obstacle_z)
    from .io_csv import gt_at
    gids = sorted(run.gt)
    gpos = {g: gt_at(run.gt, g, ft, 1e9) for g in gids}
    for k, fr in enumerate(frames):
        m = matches[k]
        matched_gt = {g: i for i, g in m.items()}
        u = np.array([math.cos(cyaw[k]), math.sin(cyaw[k])])
        nr = np.array([math.sin(cyaw[k]), -math.cos(cyaw[k])])
        for g in gids:
            p = gpos[g][k]
            if np.isnan(p).any():
                continue
            infov, blocked, _ = vis_in[g]
            if infov[k] and not blocked[k]:
                out["pd"]["range"].append(float(u @ (p - cxy[k])))   # axial depth z, as the tracker's pd_table
                out["pd"]["hit"].append(g in matched_gt)
                out["pd"]["t"].append(fr.t)
        finite = np.isfinite(fr.odom).all(axis=1)
        out["n_det_nonfinite"] += int((~finite).sum())
        good = finite & (fr.odom[:, 2] >= cfg.min_obstacle_z)
        if len(fr):
            insec = np.zeros(len(fr), dtype=bool)
            idx = np.nonzero(good)[0]
            if len(idx):
                insec[idx] = fov_mask(cxy[k], cyaw[k], fr.odom[idx, :2], fov_full)
        else:
            insec = np.zeros(0, dtype=bool)
        for i in np.nonzero(insec)[0]:
            if i not in m:
                out["clutter"]["range"].append(float(u @ (fr.odom[i, :2] - cxy[k])))
                out["clutter"]["t"].append(fr.t)
        for i, g in m.items():
            infov, blocked, _ = vis_full[g]
            if not infov[k] or (blocked[k] and not cfg.residuals_include_occluded):
                continue
            rel = gpos[g][k] - cxy[k]
            e = fr.odom[i, :2] - gpos[g][k]
            zg = float(rel @ u)
            out["res"]["z"].append(zg)
            out["res"]["x"].append(float(rel @ nr))
            out["res"]["e_dep"].append(float(e @ u))
            out["res"]["e_lat"].append(float(e @ nr))
            out["res"]["t"].append(fr.t)
            out["res"]["cz_ratio"].append(float(fr.cam[i, 2] / zg) if zg > 0.1 else float("nan"))
    return out


# ------------------------------------------------------------------ estimators
def estimate_pd(rng_: np.ndarray, hit: np.ndarray, cfg: CalibConfig) -> Dict:
    """Binned P_D(axial depth z) with adjacent bins merged until pd_min_count samples each."""
    rng_ = np.asarray(rng_, float)
    hit = np.asarray(hit, bool)
    edges = np.arange(cfg.min_depth, cfg.max_depth + 1e-9, cfg.pd_bin_width)
    if edges[-1] < cfg.max_depth - 1e-9:
        edges = np.append(edges, cfg.max_depth)
    groups = []
    cur = None
    for b in range(len(edges) - 1):
        m = (rng_ >= edges[b]) & (rng_ < edges[b + 1] + (1e-9 if b == len(edges) - 2 else 0.0))
        if cur is None:
            cur = {"lo": edges[b], "hi": edges[b + 1], "mask": m.copy()}
        else:
            cur["hi"] = edges[b + 1]
            cur["mask"] |= m
        if cur["mask"].sum() >= cfg.pd_min_count:
            groups.append(cur)
            cur = None
    if cur is not None:
        if groups:   # leftover far end: merge into the previous bin
            groups[-1]["hi"] = cur["hi"]
            groups[-1]["mask"] |= cur["mask"]
        elif cur["mask"].sum() > 0:
            groups.append(cur)
    bins = []
    for gp in groups:
        m = gp["mask"]
        n, k = int(m.sum()), int(hit[m].sum())
        lo, hi = wilson_ci(k, n)
        bins.append({"lo": float(gp["lo"]), "hi": float(gp["hi"]), "range": float(rng_[m].mean()), "n": n,
                     "hits": k, "p_d": k / n, "ci_lo": lo, "ci_hi": hi})
    n_all, k_all = int(len(hit)), int(hit.sum())
    lo, hi = wilson_ci(k_all, n_all)
    return {"bins": bins, "n": n_all, "hits": k_all, "p_d_overall": (k_all / n_all) if n_all else float("nan"),
            "ci_overall": (lo, hi)}


def fov_area(fov_deg: float, d0: float, d1: float) -> float:
    """Area [m^2] of the part of the FOV with axial depth in [d0, d1]: |lateral| <= z tan(fov/2), so
    the integral of 2 z tan(fov/2) dz = tan(fov/2) (d1^2 - d0^2). (Before 2026-11-07 the FOV was an
    annular sector in Euclidean range.)"""
    return math.tan(0.5 * math.radians(fov_deg)) * (d1 * d1 - d0 * d0)


sector_area = fov_area   # legacy name


def estimate_clutter(clutter_range: np.ndarray, n_frames: int, cfg: CalibConfig) -> Dict:
    area = fov_area(cfg.fov_deg, cfg.min_depth, cfg.max_depth)
    n = int(len(clutter_range))
    lo, hi = poisson_ci(n)
    den = max(n_frames, 1) * area
    edges = np.arange(cfg.min_depth, cfg.max_depth + 1e-9, cfg.clutter_band_width)
    if edges[-1] < cfg.max_depth - 1e-9:
        edges = np.append(edges, cfg.max_depth)
    bands = []
    for b in range(len(edges) - 1):
        m = (clutter_range >= edges[b]) & (clutter_range < edges[b + 1] + (1e-9 if b == len(edges) - 2 else 0.0))
        kb = int(m.sum())
        a = fov_area(cfg.fov_deg, edges[b], edges[b + 1])
        l2, h2 = poisson_ci(kb)
        d = max(n_frames, 1) * a
        bands.append({"lo": float(edges[b]), "hi": float(edges[b + 1]), "count": kb,
                      "lambda": kb / d, "ci_lo": l2 / d, "ci_hi": h2 / d})
    return {"lambda_fa": n / den, "ci": (lo / den, hi / den), "count": n, "n_frames": int(n_frames),
            "fov_area_m2": area, "sector_area_m2": area, "bands": bands}   # sector_area_m2: legacy key


def _noise_nll(theta, z, el, ed):
    a, q, b = np.exp(theta)
    z2 = z * z
    vl = a * a * z2 + b * b
    vd = (q * z2) ** 2 + b * b
    nll = 0.5 * np.sum(np.log(vl) + el * el / vl + np.log(vd) + ed * ed / vd)
    gl = 0.5 * (1.0 / vl - el * el / vl ** 2)
    gd = 0.5 * (1.0 / vd - ed * ed / vd ** 2)
    grad = np.array([np.sum(gl * 2.0 * a * a * z2), np.sum(gd * 2.0 * (q * z2) ** 2),
                     np.sum((gl + gd) * 2.0 * b * b)])
    return nll, grad


_BOUNDS = [(math.log(1e-6), math.log(0.05)), (math.log(1e-6), math.log(0.1)), (math.log(1e-3), math.log(1.0))]


def fit_noise_model(z, e_lat, e_dep, fx: float, starts: Optional[Sequence] = None) -> Dict:
    """ML fit of (sigma_px, depth_quad, sigma_body) to residuals about zero; see module docstring."""
    z, el, ed = (np.asarray(v, float) for v in (z, e_lat, e_dep))
    if len(z) < 10:
        return {"ok": False, "n": int(len(z))}
    s_rms = math.sqrt(max(0.5 * (np.mean(el ** 2) + np.mean(ed ** 2)), 1e-8))
    cand = list(starts or [])
    cand += [[math.log(1.0 / fx), math.log(0.005), math.log(0.1)],
             [math.log(0.5 / fx), math.log(0.002), math.log(max(0.5 * s_rms, 2e-3))],
             [math.log(3.0 / fx), math.log(0.01), math.log(0.03)]]
    best = None
    for th0 in cand:
        th0 = np.clip(th0, [b[0] for b in _BOUNDS], [b[1] for b in _BOUNDS])
        r = minimize(_noise_nll, th0, args=(z, el, ed), jac=True, method="L-BFGS-B", bounds=_BOUNDS)
        if best is None or r.fun < best.fun:
            best = r
    a, q, b = np.exp(best.x)
    return {"ok": True, "n": int(len(z)), "sigma_px": float(a * fx), "depth_quad": float(q),
            "sigma_body": float(b), "nll": float(best.fun), "theta": best.x.tolist(), "fx": float(fx)}


def noise_variances(z, fit: Dict):
    z = np.asarray(z, float)
    a = fit["sigma_px"] / fit["fx"]
    return (a * z) ** 2 + fit["sigma_body"] ** 2, (fit["depth_quad"] * z * z) ** 2 + fit["sigma_body"] ** 2


def residual_bins(z, e_lat, e_dep, fit: Optional[Dict], cfg: CalibConfig, min_count: int = 20) -> List[Dict]:
    z, el, ed = (np.asarray(v, float) for v in (z, e_lat, e_dep))
    edges = np.arange(cfg.min_depth, cfg.max_depth + 1e-9, 1.0)
    if edges[-1] < cfg.max_depth - 1e-9:
        edges = np.append(edges, cfg.max_depth)
    bins = []
    for b in range(len(edges) - 1):
        m = (z >= edges[b]) & (z < edges[b + 1] + (1e-9 if b == len(edges) - 2 else 0.0))
        n = int(m.sum())
        if n < min_count:
            continue
        rec = {"lo": float(edges[b]), "hi": float(edges[b + 1]), "z": float(z[m].mean()), "n": n,
               "bias_lat": float(el[m].mean()), "bias_dep": float(ed[m].mean()),
               "bias_lat_se": float(el[m].std(ddof=1) / math.sqrt(n)),
               "bias_dep_se": float(ed[m].std(ddof=1) / math.sqrt(n)),
               "rms_lat": float(np.sqrt(np.mean(el[m] ** 2))), "rms_dep": float(np.sqrt(np.mean(ed[m] ** 2))),
               "std_lat": float(el[m].std(ddof=1)), "std_dep": float(ed[m].std(ddof=1)),
               "corr_lat_dep": float(np.corrcoef(el[m], ed[m])[0, 1])}
        if fit and fit.get("ok"):
            vl, vd = noise_variances(z[m], fit)
            rec["model_std_lat"] = float(np.sqrt(vl.mean()))
            rec["model_std_dep"] = float(np.sqrt(vd.mean()))
            nis = el[m] ** 2 / vl + ed[m] ** 2 / vd     # chi2(2) if calibrated
            rec["nis_per_dof"] = float(nis.mean() / 2.0)
            rec["nis_per_dof_ci"] = (float(chi2.ppf(0.025, 2 * n) / (2 * n)), float(chi2.ppf(0.975, 2 * n) / (2 * n)))
        bins.append(rec)
    return bins


def estimate_noise(res: Dict, cfg: CalibConfig, fx: float) -> Dict:
    z, el, ed = (np.asarray(res[k], float) for k in ("z", "e_lat", "e_dep"))
    ok = np.isfinite(z) & np.isfinite(el) & np.isfinite(ed) & (z > 0.05)
    z, el, ed = z[ok], el[ok], ed[ok]
    t = np.asarray(res["t"], float)[ok]
    run = np.asarray(res["run"], int)[ok]
    bias = (float(el.mean()), float(ed.mean())) if len(z) else (float("nan"), float("nan"))
    if cfg.bias_mode == "remove" and len(z):
        el, ed = el - bias[0], ed - bias[1]
    fit = fit_noise_model(z, el, ed, fx)
    out = {"n": int(len(z)), "bias_mode": cfg.bias_mode, "bias_lat": bias[0], "bias_dep": bias[1], "fit": fit,
           "fx": fx}
    if not fit["ok"]:
        out["bins"] = []
        return out
    out["bins"] = residual_bins(z, el, ed, fit, cfg)
    vl, vd = noise_variances(z, fit)
    nis = el ** 2 / vl + ed ** 2 / vd
    out["nis_per_dof_overall"] = float(nis.mean() / 2.0)
    out["corr_lat_dep"] = float(np.corrcoef(el, ed)[0, 1])
    # cluster bootstrap
    rng = np.random.RandomState(cfg.seed)
    groups = block_ids(t, run, cfg.block_s)
    boots = []
    for _ in range(cfg.n_boot):
        idx = bootstrap_blocks(rng, groups)
        if len(idx) < 10:
            continue
        f = fit_noise_model(z[idx], el[idx], ed[idx], fx, starts=[fit["theta"]])
        if f["ok"]:
            boots.append([f["sigma_px"], f["depth_quad"], f["sigma_body"]])
    if boots:
        b = np.array(boots)
        out["ci95"] = {k: (float(np.percentile(b[:, i], 2.5)), float(np.percentile(b[:, i], 97.5)))
                       for i, k in enumerate(("sigma_px", "depth_quad", "sigma_body"))}
        out["n_boot_ok"] = int(len(b))
    return out


# ------------------------------------------------------------------ driver
@dataclass
class CalibrationResult:
    run_ids: List[str]
    config: CalibConfig
    n_frames: int
    n_frames_no_pose: int
    n_det_nonfinite: int
    pitch_abs_max_deg: float
    p_d: Dict
    clutter: Dict
    noise: Dict
    cz_ratio_median: float


def calibrate(runs: Sequence[RunData], cfg: Optional[CalibConfig] = None) -> CalibrationResult:
    cfg = cfg or CalibConfig()
    cols = {"pd_r": [], "pd_h": [], "cl_r": [], "res": {k: [] for k in ("z", "x", "e_lat", "e_dep", "t", "run", "cz_ratio")}}
    nf = nnp = nnf = 0
    pitch = 0.0
    for ri, run in enumerate(runs):
        c = collect_run(run, cfg, ri)
        nf += c["n_frames"]
        nnp += c["n_frames_no_pose"]
        nnf += c["n_det_nonfinite"]
        pitch = max(pitch, c["pitch_abs_max"])
        cols["pd_r"] += c["pd"]["range"]
        cols["pd_h"] += c["pd"]["hit"]
        cols["cl_r"] += c["clutter"]["range"]
        for k in ("z", "x", "e_lat", "e_dep", "t", "cz_ratio"):
            cols["res"][k] += c["res"][k]
        cols["res"]["run"] += [ri] * len(c["res"]["z"])
    fxs = [r.fx for r in runs if r.fx]
    fx = float(fxs[0]) if fxs else cfg.fx
    pd = estimate_pd(np.array(cols["pd_r"]), np.array(cols["pd_h"], dtype=bool), cfg)
    cl = estimate_clutter(np.array(cols["cl_r"]), nf, cfg)
    noise = estimate_noise(cols["res"], cfg, fx)
    czr = np.array(cols["res"]["cz_ratio"], float)
    czr = czr[np.isfinite(czr)]
    return CalibrationResult([r.run_id for r in runs], cfg, nf, nnp, nnf, math.degrees(pitch), pd, cl, noise,
                             float(np.median(czr)) if len(czr) else float("nan"))


# ------------------------------------------------------------------ outputs
def _f(x, nd=4):
    return "null" if x is None or not np.isfinite(x) else repr(round(float(x), nd))


def to_yaml(res: CalibrationResult) -> str:
    """Block to merge into scot_tracker.yaml (keys: lambda_fa, p_d_table_range/value, noise.*)."""
    cfg = res.config
    L = ["# Calibration block for scot_tracker.yaml (generated by scot_bench.calibrate).",
         "# run ids: %s" % ", ".join(res.run_ids),
         "# GT association gate %.2f m; FOV %.0f deg, axial depth %.1f-%.1f m; %d frames, bias_mode=%s" % (
             cfg.match_gate, cfg.fov_deg, cfg.min_depth, cfg.max_depth, res.n_frames, cfg.bias_mode)]
    cl = res.clutter
    L.append("lambda_fa: %s          # [1/m^2 per frame] 95%% CI %s .. %s (%d unmatched detections)" % (
        _f(cl["lambda_fa"], 6), _f(cl["ci"][0], 6), _f(cl["ci"][1], 6), cl["count"]))
    bins = res.p_d["bins"]
    if bins:
        L.append("# P_D(depth): piecewise linear through (axial depth z, value), constant beyond the end points")
        L.append("p_d_table_range: [%s]   # [m] axial depth z (tracker pd_table/range)" % ", ".join(_f(b["range"], 3) for b in bins))
        L.append("p_d_table_value: [%s]   # [-]" % ", ".join(_f(b["p_d"], 4) for b in bins))
    L.append("p_d: %s            # [-] overall visible-pedestrian detection rate (info; use the table)" % _f(res.p_d["p_d_overall"]))
    nz = res.noise
    if nz.get("fit", {}).get("ok"):
        f = nz["fit"]
        ci = nz.get("ci95", {})
        L.append("noise:")
        L.append("  fx: %s          # [px] focal length that sigma_px refers to" % _f(nz["fx"], 3))
        for key, unit in (("sigma_px", "[px]"), ("depth_quad", "[1/m]"), ("sigma_body", "[m]")):
            c = ci.get(key)
            L.append("  %s: %s    # %s 95%% CI %s" % (key, _f(f[key], 5), unit,
                     "%s .. %s" % (_f(c[0], 5), _f(c[1], 5)) if c else "n/a"))
        if cfg.bias_mode == "remove":
            L.append("# fitted about the mean: subtract the bias from the measurement (lateral %s m, depth %s m)"
                     % (_f(nz["bias_lat"]), _f(nz["bias_dep"])))
        else:
            L.append("# bias (right/forward positive, NOT subtracted by the tracker, included in the fit): lateral %s m, depth %s m"
                     % (_f(nz["bias_lat"]), _f(nz["bias_dep"])))
    L.append("calibration:")
    L.append("  run_ids: [%s]" % ", ".join(res.run_ids))
    L.append("  n_frames: %d" % res.n_frames)
    L.append("  match_gate: %s" % _f(cfg.match_gate, 3))
    return "\n".join(L) + "\n"


def result_to_dict(res: CalibrationResult) -> Dict:
    d = {"run_ids": res.run_ids, "config": asdict(res.config), "n_frames": res.n_frames,
         "n_frames_no_pose": res.n_frames_no_pose, "n_det_nonfinite": res.n_det_nonfinite,
         "pitch_abs_max_deg": res.pitch_abs_max_deg, "p_d": res.p_d, "clutter": res.clutter, "noise": res.noise,
         "cz_ratio_median": res.cz_ratio_median}
    return json.loads(json.dumps(d, default=lambda o: o.tolist() if isinstance(o, np.ndarray) else float(o)))


def plot_all(res: CalibrationResult, out_dir: str) -> List[str]:
    plt = plots.get_plt()
    if plt is None:
        return []
    files = []
    bins = res.p_d["bins"]
    if bins:
        fig, ax = plt.subplots(figsize=(6, 3.6))
        r = np.array([b["range"] for b in bins])
        p = np.array([b["p_d"] for b in bins])
        ax.errorbar(r, p, yerr=[p - [b["ci_lo"] for b in bins], [b["ci_hi"] for b in bins] - p], fmt="o-", capsize=3)
        for b in bins:
            ax.annotate("n=%d" % b["n"], (b["range"], b["ci_lo"]), fontsize=6, ha="center", va="top")
        ax.set_xlabel("axial depth z [m]")
        ax.set_ylabel("P_D (visible GT pedestrians)")
        ax.set_ylim(0, 1.05)
        ax.grid(alpha=0.3)
        ax.set_title("P_D(depth z), %s" % ", ".join(res.run_ids)[:60], fontsize=8)
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, "p_d.png"), dpi=130)
        plt.close(fig)
        files.append("p_d.png")
    nz = res.noise
    if nz.get("bins"):
        fig, axs = plt.subplots(1, 2, figsize=(9, 3.6))
        b = nz["bins"]
        z = [x["z"] for x in b]
        axs[0].plot(z, [x["std_lat"] for x in b], "o", label="lateral (empirical)")
        axs[0].plot(z, [x["std_dep"] for x in b], "s", label="depth (empirical)")
        zz = np.linspace(min(z), max(z), 50)
        vl, vd = noise_variances(zz, nz["fit"])
        axs[0].plot(zz, np.sqrt(vl), "-", label="lateral (model)")
        axs[0].plot(zz, np.sqrt(vd), "-", label="depth (model)")
        axs[0].set_xlabel("GT depth z [m]")
        axs[0].set_ylabel("residual std [m]")
        axs[0].legend(fontsize=7)
        axs[0].grid(alpha=0.3)
        axs[1].errorbar(z, [x["bias_lat"] for x in b], yerr=[x["bias_lat_se"] for x in b], fmt="o-", label="lateral")
        axs[1].errorbar(z, [x["bias_dep"] for x in b], yerr=[x["bias_dep_se"] for x in b], fmt="s-", label="depth")
        axs[1].axhline(0, color="k", lw=0.5)
        axs[1].set_xlabel("GT depth z [m]")
        axs[1].set_ylabel("mean residual (bias) [m]")
        axs[1].legend(fontsize=7)
        axs[1].grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, "residuals.png"), dpi=130)
        plt.close(fig)
        files.append("residuals.png")
    cb = res.clutter["bands"]
    if cb:
        fig, ax = plt.subplots(figsize=(6, 3.2))
        mid = np.array([(x["lo"] + x["hi"]) / 2 for x in cb])
        lam = np.array([x["lambda"] for x in cb])
        ax.errorbar(mid, lam, yerr=[lam - [x["ci_lo"] for x in cb], [x["ci_hi"] for x in cb] - lam], fmt="o-", capsize=3)
        ax.axhline(res.clutter["lambda_fa"], color="r", ls="--", label="pooled lambda_fa")
        ax.set_xlabel("axial depth z [m]")
        ax.set_ylabel("clutter density [1/m^2/frame]")
        ax.legend(fontsize=7)
        ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, "clutter.png"), dpi=130)
        plt.close(fig)
        files.append("clutter.png")
    return files


def report_md(res: CalibrationResult, pngs: Sequence[str]) -> str:
    cfg = res.config
    nz = res.noise
    L = ["# SCOT perception calibration", "", "Runs: %s" % ", ".join("`%s`" % r for r in res.run_ids), "",
         "Frames used: %d (no camera pose: %d; non-finite detections skipped: %d). Association gate %.2f m, "
         "FOV %.0f deg, axial depth %.1f-%.1f m, P_D margin %.1f deg / %.2f m." % (
             res.n_frames, res.n_frames_no_pose, res.n_det_nonfinite, cfg.match_gate, cfg.fov_deg,
             cfg.min_depth, cfg.max_depth, cfg.fov_margin_deg, cfg.range_margin), "",
         "## P_D(axial depth z)", "", "Overall %.3f (95%% CI %.3f-%.3f), %d trials." % (
             res.p_d["p_d_overall"], res.p_d["ci_overall"][0], res.p_d["ci_overall"][1], res.p_d["n"]), "",
         "| depth bin [m] | mean depth | n | hits | P_D | 95% CI |", "|---|---|---|---|---|---|"]
    for b in res.p_d["bins"]:
        L.append("| %.2f-%.2f | %.2f | %d | %d | %.3f | %.3f-%.3f |" % (b["lo"], b["hi"], b["range"], b["n"],
                                                                      b["hits"], b["p_d"], b["ci_lo"], b["ci_hi"]))
    cl = res.clutter
    L += ["", "## Clutter", "",
          "lambda_fa = %.3g per m^2 per frame (95%% CI %.3g-%.3g): %d unmatched in-FOV detections in %d frames, "
          "FOV area %.2f m^2." % (cl["lambda_fa"], cl["ci"][0], cl["ci"][1], cl["count"], cl["n_frames"],
                                     cl["fov_area_m2"]), "",
          "| depth band [m] | count | density | 95% CI |", "|---|---|---|---|"]
    for b in cl["bands"]:
        L.append("| %.1f-%.1f | %d | %.3g | %.3g-%.3g |" % (b["lo"], b["hi"], b["count"], b["lambda"], b["ci_lo"], b["ci_hi"]))
    L += ["", "## Measurement noise (camera axes)", ""]
    if nz.get("fit", {}).get("ok"):
        f = nz["fit"]
        ci = nz.get("ci95", {})
        L.append("%d matched samples, bias_mode=%s. Bias (lateral right+, depth forward+): %.3f m, %.3f m." % (
            nz["n"], nz["bias_mode"], nz["bias_lat"], nz["bias_dep"]))
        L.append("")
        L.append("| parameter | value | 95% CI (cluster bootstrap) |")
        L.append("|---|---|---|")
        for key in ("sigma_px", "depth_quad", "sigma_body"):
            c = ci.get(key)
            L.append("| %s | %.5g | %s |" % (key, f[key], "%.5g-%.5g" % c if c else "n/a"))
        L += ["", "fx = %.2f px. Overall NIS/dof of the fitted model: %.3f (1 = calibrated). Lateral/depth correlation %.3f." % (
            nz["fx"], nz["nis_per_dof_overall"], nz["corr_lat_dep"]), "",
              "| z bin [m] | n | bias lat | bias dep | std lat (model) | std dep (model) | NIS/dof |",
              "|---|---|---|---|---|---|---|"]
        for b in nz["bins"]:
            L.append("| %.1f-%.1f | %d | %+.3f | %+.3f | %.3f (%.3f) | %.3f (%.3f) | %.2f |" % (
                b["lo"], b["hi"], b["n"], b["bias_lat"], b["bias_dep"], b["std_lat"], b["model_std_lat"],
                b["std_dep"], b["model_std_dep"], b["nis_per_dof"]))
    else:
        L.append("Not enough matched samples for the noise fit (%d)." % nz.get("n", 0))
    L += ["", "## Checks and caveats", "",
          "- Max |camera pitch| %.1f deg (planar GT: pitch is ignored; large pitch biases the depth residual). "
          "Median detection cz / GT depth = %.3f (should be about 1)." % (res.pitch_abs_max_deg, res.cz_ratio_median),
          "- Frames are correlated; the P_D and lambda_fa intervals are binomial/Poisson and therefore optimistic.",
          "- Occluders missing from the scenario count as misses (P_D biased low); static non-pedestrian objects count as clutter.",
          "- lambda_fa counts clutter only. The tracker comment calls it 'clutter + new-target density': new-target "
          "birth density is not estimated here.",
          "- sigma_px is weakly identified at the lateral errors of a 7 m camera (sigma_body dominates); read its CI."]
    if pngs:
        L += ["", "## Plots", ""] + ["![%s](%s)" % (p, p) for p in pngs]
    return "\n".join(L) + "\n"


def write_outputs(res: CalibrationResult, out_dir: str) -> List[str]:
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "calibration.yaml"), "w") as f:
        f.write(to_yaml(res))
    with open(os.path.join(out_dir, "calibration.json"), "w") as f:
        json.dump(result_to_dict(res), f, indent=1)
    pngs = plot_all(res, out_dir)
    with open(os.path.join(out_dir, "calibration_report.md"), "w") as f:
        f.write(report_md(res, pngs))
    return ["calibration.yaml", "calibration.json", "calibration_report.md"] + pngs


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--run-dir", action="append", required=True, help="directory with gt.csv, detections.csv, camera_optical.csv (repeatable)")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--scenario", help="scenario.yaml (occluders, pedestrian radii); default <run-dir>/scenario.yaml if present")
    d = CalibConfig()
    for k, v in asdict(d).items():
        if isinstance(v, bool):
            continue
        flags = ["--" + k.replace("_", "-")]
        if k in ("min_depth", "max_depth"):   # legacy flag names (same meaning)
            flags.append("--" + k.replace("depth", "range").replace("_", "-"))
        ap.add_argument(*flags, dest=k, type=type(v), default=v)
    ap.add_argument("--residuals-include-occluded", action="store_true")
    a = ap.parse_args(argv)
    if os.path.isdir(a.out_dir) and os.listdir(a.out_dir):
        sys.exit("output dir %s exists and is not empty" % a.out_dir)
    cfg = CalibConfig(**{k: getattr(a, k) for k in asdict(d) if k != "residuals_include_occluded"},
                      residuals_include_occluded=a.residuals_include_occluded)
    runs = [load_run(r, a.scenario) for r in a.run_dir]
    res = calibrate(runs, cfg)
    files = write_outputs(res, a.out_dir)
    print(to_yaml(res))
    print("wrote: " + ", ".join(files))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
