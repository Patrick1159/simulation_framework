"""Fit the appearance likelihood-ratio parameters of the tracker from GT identities.

  python -m scot_bench.calibrate_appearance --embeddings emb.csv --out-dir OUT
        [--detections detections.csv --gt gt.csv] [--run-id ID ...] [--min-dt 0.5] [--max-pairs 200000]

The tracker's per-pair evidence is  LLR = log N(s; mu_same, sd_same) - log N(s; mu_diff, sd_diff)
with s = cosine(track gallery, detection embedding).  This tool estimates the four numbers from
pairs of embeddings of known identity:

  same pairs  two embeddings of the same GT pedestrian at least ``min_dt`` seconds apart
              (the gallery is older than the candidate, never the same crop twice)
  diff pairs  embeddings of two different GT pedestrians at least ``min_dt`` apart (any time) -- the
              pairs the tracker evaluates when it compares a gallery with a competing candidate
  diff_same_frame  different pedestrians in the same frame, reported separately

Input ``emb.csv``: columns t, det_id, [valid], [gt_id], e0..e{D-1} (appearance.csv of bag_to_csv.py
has t,det_id,valid,e*; gt_id is added by this tool from detections.csv + gt.csv when absent) or an
.npz with arrays t, det_id, emb, optional valid / gt_id.  Rows with valid=0 or gt_id<0 are dropped.
Output: appearance.yaml (flat keys app_mu_same, app_sd_same, app_mu_diff, app_sd_diff, llr_max),
appearance.json, appearance_report.md, appearance_hist.png (histograms + Gaussian fits + LLR check).
Gaussian fits of a cosine similarity ignore its upper bound at 1; AUC is the distribution-free measure.
"""
import argparse
import csv
import json
import math
import os
import sys
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from . import plots
from .detmatch import match_run
from .stats import auc_score, gauss_fit


@dataclass
class EmbeddingSet:
    t: np.ndarray        # (N,)
    det_id: np.ndarray   # (N,)
    gt_id: np.ndarray    # (N,) -1 = unknown / clutter
    emb: np.ndarray      # (N, D) L2-normalised


def _normalise(e: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(e, axis=1, keepdims=True)
    return e / np.maximum(n, 1e-12)


def load_embeddings(path: str) -> EmbeddingSet:
    if path.endswith(".npz"):
        z = np.load(path)
        t, det, emb = z["t"].astype(float), z["det_id"].astype(int), z["emb"].astype(float)
        valid = z["valid"].astype(bool) if "valid" in z.files else np.ones(len(t), bool)
        gt = z["gt_id"].astype(int) if "gt_id" in z.files else np.full(len(t), -1, int)
    else:
        rows = []
        with open(path, newline="") as f:
            rd = csv.DictReader(f)
            ecols = sorted([c for c in rd.fieldnames if c.startswith("e") and c[1:].isdigit()], key=lambda c: int(c[1:]))
            for r in rd:
                rows.append(r)
        t = np.array([float(r["t"]) for r in rows])
        det = np.array([int(r["det_id"]) for r in rows])
        valid = np.array([int(float(r.get("valid", 1) or 1)) != 0 for r in rows])
        gt = np.array([int(r["gt_id"]) if r.get("gt_id", "") not in ("", None) else -1 for r in rows])
        emb = np.array([[float(r[c]) if r[c] != "" else np.nan for c in ecols] for r in rows]).reshape(len(rows), len(ecols))
    ok = valid & np.isfinite(emb).all(axis=1)
    return EmbeddingSet(t[ok], det[ok], gt[ok], _normalise(emb[ok]))


def assign_gt_ids(es: EmbeddingSet, frames, gt, gate: float = 0.75, min_z: Optional[float] = 0.1,
                  tol: float = 1e-3) -> EmbeddingSet:
    """Fill gt_id from the detection<->GT matching of detections.csv (det_id is the box id)."""
    matches = match_run(gt, frames, gate, min_z)
    ft = np.array([fr.t for fr in frames])
    lookup = []
    for fr, m in zip(frames, matches):
        lookup.append({int(fr.ids[i]): g for i, g in m.items()})
    g_out = np.full(len(es.t), -1, int)
    for n in range(len(es.t)):
        if len(ft) == 0:
            break
        k = int(np.argmin(np.abs(ft - es.t[n])))
        if abs(ft[k] - es.t[n]) <= tol:
            g_out[n] = lookup[k].get(int(es.det_id[n]), -1)
    return EmbeddingSet(es.t, es.det_id, g_out, es.emb)


def sample_pairs(es: EmbeddingSet, rng: np.random.RandomState, min_dt: float, max_pairs: int):
    """Index pairs (same identity, different identity, different identity in the same frame)."""
    lab = np.nonzero(es.gt_id >= 0)[0]
    same_i, same_j = [], []
    ids = np.unique(es.gt_id[lab])
    sizes = np.array([(es.gt_id[lab] == g).sum() for g in ids], float)
    for g, sz in zip(ids, sizes):
        idx = lab[es.gt_id[lab] == g]
        m = int(min(max_pairs * sz * sz / max((sizes ** 2).sum(), 1.0) * 2, max_pairs)) + 1
        a, b = rng.choice(idx, m), rng.choice(idx, m)
        k = (a != b) & (np.abs(es.t[a] - es.t[b]) >= min_dt)
        same_i.append(a[k])
        same_j.append(b[k])
    si = np.concatenate(same_i) if same_i else np.zeros(0, int)
    sj = np.concatenate(same_j) if same_j else np.zeros(0, int)
    if len(si) > max_pairs:
        sel = rng.choice(len(si), max_pairs, replace=False)
        si, sj = si[sel], sj[sel]
    di, dj = np.zeros(0, int), np.zeros(0, int)
    if len(lab) > 1:
        a, b = rng.choice(lab, max_pairs * 2), rng.choice(lab, max_pairs * 2)
        k = (es.gt_id[a] != es.gt_id[b]) & (np.abs(es.t[a] - es.t[b]) >= min_dt)
        di, dj = a[k][:max_pairs], b[k][:max_pairs]
    # same frame: group by stamp
    fi, fj = [], []
    order = lab[np.argsort(es.t[lab], kind="stable")]
    tt = es.t[order]
    start = 0
    for s in range(1, len(order) + 1):
        if s == len(order) or abs(tt[s] - tt[start]) > 1e-6:
            grp = order[start:s]
            for x in range(len(grp)):
                for y in range(x + 1, len(grp)):
                    if es.gt_id[grp[x]] != es.gt_id[grp[y]]:
                        fi.append(grp[x])
                        fj.append(grp[y])
            start = s
    fi, fj = np.array(fi, int), np.array(fj, int)
    if len(fi) > max_pairs:
        sel = rng.choice(len(fi), max_pairs, replace=False)
        fi, fj = fi[sel], fj[sel]
    return (si, sj), (di, dj), (fi, fj)


def _cos(es: EmbeddingSet, pr) -> np.ndarray:
    i, j = pr
    return np.einsum("nd,nd->n", es.emb[i], es.emb[j]) if len(i) else np.zeros(0)


def gauss_llr(s, mu_same, sd_same, mu_diff, sd_diff):
    s = np.asarray(s, float)
    return (-0.5 * ((s - mu_same) / sd_same) ** 2 - math.log(sd_same)) - (-0.5 * ((s - mu_diff) / sd_diff) ** 2 - math.log(sd_diff))


def calibrate_appearance(es: EmbeddingSet, min_dt: float = 0.5, max_pairs: int = 200000, seed: int = 0,
                         llr_bins: int = 12) -> Dict:
    rng = np.random.RandomState(seed)
    ps, pd_, pf = sample_pairs(es, rng, min_dt, max_pairs)
    s_same, s_diff, s_frame = _cos(es, ps), _cos(es, pd_), _cos(es, pf)
    out = {"n_embeddings": int(len(es.t)), "n_identities": int(len(np.unique(es.gt_id[es.gt_id >= 0]))),
           "min_dt": min_dt, "n_pairs": {"same": int(len(s_same)), "diff": int(len(s_diff)),
                                         "diff_same_frame": int(len(s_frame))}}
    if len(s_same) < 20 or len(s_diff) < 20:
        out["ok"] = False
        return out
    ms, ss = gauss_fit(s_same)
    md, sd = gauss_fit(s_diff)
    out.update({"ok": True, "mu_same": ms, "sd_same": ss, "mu_diff": md, "sd_diff": sd,
                "auc": auc_score(s_same, s_diff),
                "d_prime": (ms - md) / math.sqrt(0.5 * (ss ** 2 + sd ** 2))})
    if len(s_frame) >= 20:
        mf, sf = gauss_fit(s_frame)
        out["diff_same_frame"] = {"mu": mf, "sd": sf, "auc_vs_same": auc_score(s_same, s_frame)}
    llr_all = gauss_llr(np.concatenate([s_same, s_diff]), ms, ss, md, sd)
    out["llr_max_suggested"] = float(np.percentile(np.abs(llr_all), 99))
    # LLR check: empirical log-likelihood ratio per bin of the model LLR (equal class priors)
    ls, ld = gauss_llr(s_same, ms, ss, md, sd), gauss_llr(s_diff, ms, ss, md, sd)
    edges = np.quantile(np.concatenate([ls, ld]), np.linspace(0, 1, llr_bins + 1))
    edges = np.unique(edges)
    chk = []
    for b in range(len(edges) - 1):
        hi_incl = b == len(edges) - 2
        m1 = (ls >= edges[b]) & ((ls <= edges[b + 1]) if hi_incl else (ls < edges[b + 1]))
        m2 = (ld >= edges[b]) & ((ld <= edges[b + 1]) if hi_incl else (ld < edges[b + 1]))
        n1, n2 = int(m1.sum()), int(m2.sum())
        if n1 > 0 and n2 > 0:
            chk.append({"model_llr": float(np.concatenate([ls[m1], ld[m2]]).mean()),
                        "empirical_llr": math.log((n1 / len(ls)) / (n2 / len(ld))), "n_same": n1, "n_diff": n2})
    out["llr_check"] = chk
    out["_samples"] = {"same": s_same, "diff": s_diff}
    return out


def to_yaml(res: Dict, run_ids: Sequence[str]) -> str:
    L = ["# Appearance LLR parameters for scot_tracker.yaml (generated by scot_bench.calibrate_appearance).",
         "# run ids: %s; %d identities, %d same / %d diff pairs, min_dt %.2f s; AUC %.3f" % (
             ", ".join(run_ids), res["n_identities"], res["n_pairs"]["same"], res["n_pairs"]["diff"],
             res["min_dt"], res.get("auc", float("nan")))]
    if res.get("ok"):
        L += ["app_mu_same: %.4f" % res["mu_same"], "app_sd_same: %.4f" % res["sd_same"],
              "app_mu_diff: %.4f" % res["mu_diff"], "app_sd_diff: %.4f" % res["sd_diff"],
              "llr_max: %.2f      # suggested: 99th percentile of |LLR| over the calibration pairs" % res["llr_max_suggested"]]
    else:
        L.append("# not enough labelled pairs")
    return "\n".join(L) + "\n"


def report_md(res: Dict, run_ids: Sequence[str], png: Optional[str]) -> str:
    L = ["# Appearance calibration", "", "Runs: %s" % ", ".join("`%s`" % r for r in run_ids), "",
         "%d embeddings, %d identities; pairs same/diff/diff-same-frame: %d / %d / %d (min dt %.2f s)." % (
             res["n_embeddings"], res["n_identities"], res["n_pairs"]["same"], res["n_pairs"]["diff"],
             res["n_pairs"]["diff_same_frame"], res["min_dt"]), ""]
    if not res.get("ok"):
        return "\n".join(L + ["Not enough labelled pairs."]) + "\n"
    L += ["| class | mean | sd |", "|---|---|---|",
          "| same | %.4f | %.4f |" % (res["mu_same"], res["sd_same"]),
          "| diff | %.4f | %.4f |" % (res["mu_diff"], res["sd_diff"])]
    if "diff_same_frame" in res:
        d = res["diff_same_frame"]
        L.append("| diff, same frame | %.4f | %.4f |" % (d["mu"], d["sd"]))
    L += ["", "Separability: AUC %.4f, d' %.2f." % (res["auc"], res["d_prime"])]
    if "diff_same_frame" in res:
        L.append("AUC same vs diff-same-frame: %.4f." % res["diff_same_frame"]["auc_vs_same"])
    L += ["", "Suggested llr_max: %.2f." % res["llr_max_suggested"], ""]
    if res.get("llr_check"):
        L += ["| model LLR | empirical LLR | n same | n diff |", "|---|---|---|---|"]
        L += ["| %.2f | %.2f | %d | %d |" % (c["model_llr"], c["empirical_llr"], c["n_same"], c["n_diff"]) for c in res["llr_check"]]
    if png:
        L += ["", "![hist](%s)" % png]
    return "\n".join(L) + "\n"


def plot_hist(res: Dict, path: str) -> bool:
    plt = plots.get_plt()
    if plt is None or not res.get("ok"):
        return False
    s = res["_samples"]
    fig, axs = plt.subplots(1, 2, figsize=(9, 3.4))
    lo = float(min(s["same"].min(), s["diff"].min()))
    hi = float(max(s["same"].max(), s["diff"].max()))
    bins = np.linspace(lo, hi, 50)
    axs[0].hist(s["same"], bins, alpha=0.6, density=True, label="same")
    axs[0].hist(s["diff"], bins, alpha=0.6, density=True, label="diff")
    x = np.linspace(lo, hi, 200)
    for mu, sd in ((res["mu_same"], res["sd_same"]), (res["mu_diff"], res["sd_diff"])):
        axs[0].plot(x, np.exp(-0.5 * ((x - mu) / sd) ** 2) / (sd * math.sqrt(2 * math.pi)), "k-", lw=1)
    axs[0].set_xlabel("cosine similarity")
    axs[0].set_title("AUC %.3f" % res["auc"], fontsize=9)
    axs[0].legend(fontsize=7)
    c = res.get("llr_check", [])
    if c:
        m = [q["model_llr"] for q in c]
        e = [q["empirical_llr"] for q in c]
        axs[1].plot(m, e, "o-")
        lim = [min(m + e), max(m + e)]
        axs[1].plot(lim, lim, "k--", lw=0.6)
    axs[1].set_xlabel("model LLR")
    axs[1].set_ylabel("empirical LLR")
    axs[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return True


def main(argv=None):
    ap = argparse.ArgumentParser(description="Fit appearance LLR parameters from GT-labelled embeddings")
    ap.add_argument("--embeddings", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--detections", help="detections.csv (to derive gt_id when the embeddings lack it)")
    ap.add_argument("--gt")
    ap.add_argument("--run-id", action="append", default=[])
    ap.add_argument("--match-gate", type=float, default=0.75)
    ap.add_argument("--min-dt", type=float, default=0.5)
    ap.add_argument("--max-pairs", type=int, default=200000)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args(argv)
    if os.path.isdir(a.out_dir) and os.listdir(a.out_dir):
        sys.exit("output dir %s exists and is not empty" % a.out_dir)
    es = load_embeddings(a.embeddings)
    if a.detections and a.gt and not (es.gt_id >= 0).any():
        from .io_csv import load_detections_csv, load_gt_csv
        es = assign_gt_ids(es, load_detections_csv(a.detections), load_gt_csv(a.gt), a.match_gate)
    run_ids = a.run_id or [os.path.basename(os.path.dirname(os.path.abspath(a.embeddings)))]
    res = calibrate_appearance(es, a.min_dt, a.max_pairs, a.seed)
    os.makedirs(a.out_dir, exist_ok=True)
    png = "appearance_hist.png" if plot_hist(res, os.path.join(a.out_dir, "appearance_hist.png")) else None
    y = to_yaml(res, run_ids)
    open(os.path.join(a.out_dir, "appearance.yaml"), "w").write(y)
    open(os.path.join(a.out_dir, "appearance_report.md"), "w").write(report_md(res, run_ids, png))
    json.dump({k: v for k, v in res.items() if k != "_samples"}, open(os.path.join(a.out_dir, "appearance.json"), "w"), indent=1)
    print(y)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
