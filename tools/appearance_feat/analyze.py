#!/usr/bin/env python3
"""Appearance-feature study, stage 2 (laptop; numpy scipy pandas matplotlib).
usage: analyze.py DATA_DIR(feats_<bag>.npz) MATCHES_DIR OUT_DIR
Part A: same-person vs different-person cosine similarity (ROC-AUC, rank-1) per backbone, multi_2.
Part B: descriptor update rule (replacement / EMA / confidence-weighted EMA) -> rank-1 at re-acquisition + 1 s probes.
All CIs: bootstrap (1000) over 2 s time blocks. Pre-stated verdict rules are in the spec and encoded below.
"""
import sys, json
import numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from scipy.stats import rankdata
data_dir, mt_dir, out_dir = sys.argv[1:4]
MAIN = ["clip", "dino", "resnet", "osnet"]; CTRL = ["dino_full", "resnet_full"]; ALL = MAIN + CTRL
NB = 1000; rng = np.random.default_rng(0)
GAP, WIN, BLK = 0.5, 2.0, 2.0

def load(bag):
    z = np.load(f"{data_dir}/feats_{bag}.npz"); iv = pd.read_csv(f"{mt_dir}/{bag}/inview.csv")
    d = {k: z[k] for k in z.files}; d["inview"] = iv; return d

def auc_w(s, y, w):
    """weighted ROC-AUC (ties half) via ranks; s scores, y bool, w weights"""
    o = np.argsort(s, kind="mergesort"); s, y, w = s[o], y[o], w[o]
    wn = np.where(~y, w, 0.0); wp = np.where(y, w, 0.0)
    # group ties
    _, start = np.unique(s, return_index=True); grp = np.zeros(len(s), int); grp[start] = 1; grp = np.cumsum(grp) - 1
    gn = np.bincount(grp, wn); gp = np.bincount(grp, wp); cn = np.cumsum(gn) - gn
    tot = gp.sum() * gn.sum()
    return float((gp * (cn + 0.5 * gn)).sum() / tot) if tot > 0 else np.nan

def auc_pre(s, y):
    """returns f(weights) -> weighted AUC with the sort/tie grouping done once"""
    o = np.argsort(s, kind="mergesort"); ss, yy = s[o], y[o]
    _, start = np.unique(ss, return_index=True); grp = np.zeros(len(ss), int); grp[start] = 1; grp = np.cumsum(grp) - 1
    ng = grp.max() + 1
    def f(w):
        w = w[o]; gn = np.bincount(grp, np.where(~yy, w, 0.0), ng); gp = np.bincount(grp, np.where(yy, w, 0.0), ng)
        tot = gp.sum() * gn.sum(); cn = np.cumsum(gn) - gn
        return float((gp * (cn + 0.5 * gn)).sum() / tot) if tot > 0 else np.nan
    return f

def boot_ci(blocks_of_items, stat, nb=NB):
    """blocks_of_items: int array block id per item; stat(weights per item) -> float. Resample blocks with replacement."""
    ub, inv = np.unique(blocks_of_items, return_inverse=True); out = []
    for _ in range(nb):
        m = np.bincount(rng.integers(0, len(ub), len(ub)), minlength=len(ub))
        out.append(stat(m[inv].astype(float)))
    out = np.array(out); return float(np.nanpercentile(out, 2.5)), float(np.nanpercentile(out, 97.5))

# ------------------------------------------------------------------ Part A
def part_a(d, pos_max_gap=None):
    t, p = d["t"], d["person"]; res = {}
    dt = np.abs(t[:, None] - t[None, :]); same = p[:, None] == p[None, :]
    iu = np.triu_indices(len(t), 1)
    dtv, samev = dt[iu], same[iu]
    posm = samev & (dtv >= GAP) & ((dtv <= pos_max_gap) if pos_max_gap else True)
    negm = (~samev) & (dtv >= GAP) & (dtv <= WIN)
    sel = posm | negm; I, J = iu[0][sel], iu[1][sel]; y = posm[sel]
    blk = np.floor((np.minimum(t[I], t[J]) - t.min()) / BLK).astype(int)
    res["n_pos"] = int(y.sum()); res["n_neg"] = int((~y).sum())
    # rank-1: query crop q, gallery = latest crop of each person in (t_q-2, t_q-0.5]
    for name in ALL:
        f = d["feats_" + name]; s = (f @ f.T)[I, J]
        fa = auc_pre(s, y); a = fa(np.ones(len(s))); lo, hi = boot_ci(blk, fa)
        res[name] = dict(auc=a, auc_ci=[lo, hi], pos_mean=float(s[y].mean()), neg_mean=float(s[~y].mean()))
    # rank-1
    order = np.argsort(t); Q = []
    for q in range(len(t)):
        gal = {}
        m = np.where((t >= t[q] - WIN) & (t <= t[q] - GAP))[0]
        for j in m[np.argsort(t[m])]: gal[p[j]] = j       # latest per person
        if p[q] in gal and len(gal) >= 2: Q.append((q, gal))
    qb = np.array([int((t[q] - t.min()) // BLK) for q, _ in Q]); res["n_rank1_queries"] = len(Q)
    for name in ALL:
        f = d["feats_" + name]; hit = np.array([p[q] == max(g, key=lambda k: f[q] @ f[g[k]]) for q, g in Q], float)
        lo, hi = boot_ci(qb, lambda w: float((w * hit).sum() / w.sum()))
        res[name]["rank1"] = float(hit.mean()); res[name]["rank1_ci"] = [lo, hi]
    return res, (I, J, y)

# ------------------------------------------------------------------ Part B
def nrm(v): return v / (np.linalg.norm(v) + 1e-12)
def rules(ref_peak):
    r = {"replace": lambda d, f, w: f}
    for a in (0.1, 0.3, 0.5):
        r[f"ema{a}"] = (lambda a: lambda d, f, w: nrm((1 - a) * d + a * f))(a)
        r[f"wema{a}"] = (lambda a: lambda d, f, w: nrm((1 - a * min(max(w / ref_peak, 0.0), 1.0)) * d + a * min(max(w / ref_peak, 0.0), 1.0) * f))(a)
    return r

def events(d, probe_dt=1.0):
    """re-acquisition: crop of k whose previous crop of k is >= GAP earlier (and k has a descriptor);
    probe: first crop of each person at/after every probe_dt grid time (within 0.1 s), regardless of gaps."""
    t, p = d["t"], d["person"]; ev = {}; last = {}; reacq = []; probe = []
    t0 = t.min()
    for i in np.argsort(t):
        k = p[i]
        if k in last and t[i] - t[last[k]] >= GAP: reacq.append(i)
        last[k] = i
    for k in np.unique(p):
        idx = np.where(p == k)[0]; tk = t[idx]
        for g in np.arange(np.ceil(t0), t.max(), probe_dt):
            j = np.searchsorted(tk, g)
            if j < len(tk) and tk[j] - g < 0.1: probe.append(idx[j])
    return sorted(set(reacq)), sorted(set(probe))

def part_b(d, name, qsets):
    f = d["feats_" + name]; t, p, pk = d["t"], d["person"], d["peak"]; ref = float(np.median(pk))
    iv = d["inview"]; ivk = {(round(r.t, 6), r.person): r.inview for r in iv.itertuples()}
    out = {}
    for rn, upd in rules(ref).items():
        desc = {}; hits = {}   # query index -> (hit, n_gallery)
        qall = set(i for s in qsets.values() for i in s) | set(range(len(t)))
        for i in np.argsort(t):
            k = p[i]
            gal = [j for j in desc if ivk.get((round(t[i], 6), j), 0) or j == k]
            if k in desc and len(gal) >= 2:
                best = max(gal, key=lambda j: f[i] @ desc[j]); hits[i] = float(best == k)
            desc[k] = f[i].copy() if k not in desc else upd(desc[k], f[i], pk[i])
        out[rn] = hits
    return out

def summarize(hits, qs, t):
    idx = [i for i in qs if i in hits]
    if not idx: return dict(n=0, rank1=np.nan, ci=[np.nan, np.nan])
    h = np.array([hits[i] for i in idx]); b = np.array([int((t[i] - t.min()) // BLK) for i in idx])
    lo, hi = boot_ci(b, lambda w: float((w * h).sum() / w.sum()))
    return dict(n=len(idx), rank1=float(h.mean()), ci=[lo, hi])

R = {}
dm2 = load("multi_2"); A, (I, J, y) = part_a(dm2); R["partA_multi_2"] = A
A2, _ = part_a(dm2, pos_max_gap=WIN); R["partA_multi_2_pos_le_2s"] = A2
for bag in ("occlusion", "pure_transverse_1"):
    d = load(bag); R[f"info_{bag}"] = dict(n_crops=int(len(d["t"])), persons=int(len(np.unique(d["person"]))))
R["info_multi_2"] = dict(n_crops=int(len(dm2["t"])), per_person={int(k): int((dm2["person"] == k).sum()) for k in np.unique(dm2["person"])},
                         t_span_s=float(dm2["t"].max() - dm2["t"].min()))
iv = dm2["inview"]; both = iv.pivot_table(index="t", columns="person", values="inview", aggfunc="max")
R["info_multi_2"]["frames_ge2_inview"] = int((both.sum(1) >= 2).sum()); R["info_multi_2"]["secs_ge2_inview"] = float((both.sum(1) >= 2).sum() / 30.0)
# Part B on multi_2
reacq, probe = events(dm2); qsets = dict(reacq=reacq, probe=probe, primary=sorted(set(reacq) | set(probe)), dense=list(range(len(dm2["t"]))))
B = {}
for name in ALL:
    hh = part_b(dm2, name, qsets)
    B[name] = {rn: {qn: summarize(h, qs, dm2["t"]) for qn, qs in qsets.items()} for rn, h in hh.items()}
R["partB_multi_2"] = B
R["partB_multi_2_n_events_before_gallery_filter"] = {k: len(v) for k, v in qsets.items()}
# occlusion: gaps and descriptive similarity only (1 person: rank-1 is trivial)
do = load("occlusion"); to = np.sort(do["t"]); gaps = np.diff(to); R["occlusion"] = dict(n_gaps_ge_0p5s=int((gaps >= GAP).sum()), gap_lengths_s=[round(float(g), 2) for g in gaps[gaps >= GAP]])
rr = {}
for name in ALL:
    f = do["feats_" + name]; ref = float(np.median(do["peak"])); res = {}
    res = {}
    # re-acquisition cosine of first crop after each gap vs descriptor maintained before the gap
    o = np.argsort(do["t"]); tt = do["t"][o]; ff = f[o]; pk = do["peak"][o]
    for rn, upd in rules(ref).items():
        desc = None; sims = []
        for i in range(len(tt)):
            if desc is not None and tt[i] - tt[i - 1] >= GAP: sims.append(float(ff[i] @ desc))
            desc = ff[i].copy() if desc is None else upd(desc, ff[i], pk[i])
        res[rn] = dict(n=len(sims), mean_cos=float(np.mean(sims)) if sims else np.nan)
    rr[name] = res
R["occlusion"]["reacq_cos_to_descriptor"] = rr
# verdicts
def overlap(a, b): return not (a[1] < b[0] or b[1] < a[0])
V = {}
cl = A["clip"]
for name in MAIN[1:]:
    a = A[name]; V[f"A_{name}_vs_clip"] = dict(d_auc=a["auc"] - cl["auc"], ci_overlap=overlap(a["auc_ci"], cl["auc_ci"]),
                                                met=bool(a["auc"] - cl["auc"] >= 0.05 and not overlap(a["auc_ci"], cl["auc_ci"])))
best = max(MAIN[1:], key=lambda n: A[n]["auc"]); V["best_noclip_by_auc"] = best
for name in ("clip", best):
    rp = B[name]["replace"]["primary"]
    for rn in B[name]:
        if rn == "replace": continue
        e = B[name][rn]["primary"]
        V[f"B_{name}_{rn}_vs_replace"] = dict(d_rank1=e["rank1"] - rp["rank1"], ci_overlap=overlap(e["ci"], rp["ci"]), n=e["n"],
            met=bool(e["rank1"] - rp["rank1"] >= 0.05 and not overlap(e["ci"], rp["ci"])))
R["verdicts"] = V
json.dump(R, open(f"{out_dir}/results.json", "w"), indent=1, default=float)
# figure
fig, ax = plt.subplots(2, 3, figsize=(13, 7), sharex=True)
sims = {n: (dm2["feats_" + n] @ dm2["feats_" + n].T)[I, J] for n in ALL}
for a, n in zip(ax.ravel(), ALL):
    s = sims[n]; bins = np.linspace(min(s.min(), 0), 1, 60)
    a.hist(s[y], bins, density=True, alpha=.6, label="same person", color="C2"); a.hist(s[~y], bins, density=True, alpha=.6, label="different person (same ±2 s)", color="C3")
    a.set_title(f"{n}  AUC {A[n]['auc']:.3f} [{A[n]['auc_ci'][0]:.3f},{A[n]['auc_ci'][1]:.3f}]", fontsize=10); a.set_xlabel("cosine similarity")
ax[0, 0].legend(fontsize=8); fig.suptitle("multi_2: pair similarity (gap >= 0.5 s), dino_full / resnet_full = whole crop resized, no centre crop (control)")
fig.tight_layout(); fig.savefig(f"{out_dir}/fig_sim_hist.png", dpi=130)
print(json.dumps(dict(partA={n: (round(A[n]['auc'], 4), [round(x, 4) for x in A[n]['auc_ci']], round(A[n]['rank1'], 3), [round(x, 3) for x in A[n]['rank1_ci']]) for n in ALL},
                      n_pos=A['n_pos'], n_neg=A['n_neg'], n_q=A['n_rank1_queries'], events=R["partB_multi_2_n_events_before_gallery_filter"]), indent=1))
