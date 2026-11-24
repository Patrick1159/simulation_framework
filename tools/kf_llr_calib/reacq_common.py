#!/usr/bin/env python3
"""Re-acquisition AUC of several appearance backbones on ONE common pair list (2026-11-24, backbone_auc_common).

Input per source: the K6 logs of a GEOMETRY-ONLY run (config rosbag_v11_base_geo.yaml: v1's appearance weight and gate are off, so the
candidate pairs do not depend on the backbone) and the feature dump of the same run (para_clipnode.py ~dump_backbones: feat_<bb>.csv.gz,
one row per (message stamp, detection index) with the L2-normalised feature of that crop under that backbone).

Pairs = calib.py's re-acquisition selection, reused verbatim: fine_assoc rows with t_since_update >= --reacq-gap, GT id of the candidate (CLEAR-MOT
Hungarian, calib.assoc_gt) and of the track's last real measurement (calib.build_last_measurement_gt), finite logged s.  Same / diff = the two
GT ids equal / differ.  On top of that a pair needs a comparable descriptor on both sides in the dump (see below); this extra filter is
identical for all backbones, so every backbone is scored on exactly the same pairs.

Track descriptor at the candidate time (replicates v1, ObstacleTracker::updateWithFeature with legacy/placeholder = true):
  birth (initWithFeature)   : descriptor = feature of the detection that created the track (placeholder [1,1,1] if the crop was invalid)
  update with a real feature: descriptor = feature of that detection (copied element-wise, same length)
  update with a shorter (placeholder) feature: descriptor kept
  a track born with a placeholder keeps a 3-vector forever: never comparable (the node logs s = 0 for those pairs).
A detection has a "real" feature iff its (stamp, idx) has a row in the dump (invalid ROI -> placeholder -> no row).

s_b = cosine(track descriptor under b, candidate feature under b).  AUC = P(s_same > s_diff) (rank statistic, calib.py auc_of), bootstrap
95% CI = percentile over resamples of the same pairs and the diff pairs independently (calib.py method; B resamples), and the cluster
bootstrap that resamples whole tracks (pairs of one track are correlated, the pair bootstrap is optimistic).  Paired CI of AUC differences:
the same resample indices for both backbones.

Join check (per source): (a) dump keys vs fine_cands (box_id and meas_x/y/z of the dump row against the log row at the same stamp/idx);
(b) for --configured-backbone, the cosine rebuilt from the dump (track descriptor source replay) reproduces the logged s of fine_assoc.

usage: reacq_common.py --out DIR [--backbones a,b,c,d] [--configured-backbone clip_vitb32] [--boot 2000] [--seed 0]
         --source name=NAME,run=RUN_DIR,dump=DUMP_DIR,gt=GT.csv[,up=-y][,gt_radius=1.0]   (repeat; pooled result over all sources)
"""
import argparse
import gzip
import json
import os
import sys

import numpy as np
import pandas as pd
from scipy import stats

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib as C  # noqa: E402

BACKBONES = ["clip_vitb32", "dinov2_vits14", "dinov3_vits16", "resnet50"]


def auc_of(a, b):
    r = stats.rankdata(np.concatenate([a, b]))
    return (r[:len(a)].sum() - len(a) * (len(a) + 1) / 2) / (len(a) * len(b))


def load_dump(path):
    """-> (keys: dict (sk, idx) -> row, meta DataFrame, F matrix float64 L2-normalised again)."""
    try:
        df = pd.read_csv(path)
        truncated = False
    except (EOFError, OSError):
        # gzip tail cut off when the node was killed (Arena dumps run behind real time): keep every complete line, drop the partial last one
        import io
        raw = bytearray()
        with gzip.open(path, "rb") as f:
            try:
                while True:
                    chunk = f.read(1 << 16)
                    if not chunk:
                        break
                    raw += chunk
            except (EOFError, OSError):
                pass
        txt = bytes(raw).decode("utf-8", "replace")
        txt = txt[:txt.rfind("\n") + 1]
        df = pd.read_csv(io.StringIO(txt))
        truncated = True
    n_dup = int(df.duplicated(["stamp", "idx"]).sum())
    df = df.drop_duplicates(["stamp", "idx"]).reset_index(drop=True)
    F = np.vstack([np.asarray(s.split(), dtype=np.float64) for s in df["feat"].values])
    nrm = np.linalg.norm(F, axis=1)
    F = F / np.maximum(nrm, 1e-12)[:, None]
    df["sk"] = C.skey(df["stamp"].values)
    keys = {(int(a), int(b)): i for i, (a, b) in enumerate(zip(df["sk"].values, df["idx"].values))}
    return keys, df.drop(columns="feat"), F, dict(n_rows=len(df), n_dup=n_dup, truncated=truncated, norm_min=float(nrm.min()), norm_max=float(nrm.max()), dim=int(F.shape[1]))


def parse_source(spec):
    d = dict(up="-y", gt_radius="1.0")
    for kv in spec.split(","):
        k, v = kv.split("=", 1)
        d[k.strip()] = v.strip()
    for k in ("name", "run", "dump", "gt"):
        if k not in d:
            sys.exit("--source needs %s=..." % k)
    d["gt_radius"] = float(d["gt_radius"])
    return d


def build_pairs(src, args):
    """Pair table of one source: one row per re-acquisition pair (calib selection + comparable descriptors), with keys of the track descriptor
    source and of the candidate, plus the log-only check table. Returns (pairs, check, info)."""
    W = C.up_rotation(src["up"])
    gtdf = pd.read_csv(src["gt"])
    C.apply_W_points(gtdf, W, ["x", "y", "z"])
    gt = C.GT(gtdf, 0.2, 0.0)
    C.LABEL_RULE = "hungarian"
    logs = {n: C.read_log(src["run"], n)[0] for n in ("fine_assoc", "fine_cands", "fine_tracks")}
    raw_cands = logs["fine_cands"].copy()  # log frame, for the dump join check
    fa, fc, ftk = logs["fine_assoc"], logs["fine_cands"], logs["fine_tracks"]
    C.apply_W_points(fc, W, ["meas_x", "meas_y", "meas_z"])
    C.apply_W_points(ftk, W, ["x", "y", "z"])
    # --- calib.py main(): pair table with cand_gt / trk_gt
    fa = fa.copy(); fc = fc.copy()
    fa["sk"] = C.skey(fa["stamp"]); fc["sk"] = C.skey(fc["stamp"])
    fc = fc.drop_duplicates(["sk", "cand_idx"])
    if "observed" in fc:
        fc = fc[fc["observed"] == 1]
    gid, d1, _ = C.assoc_gt(gt, fc["stamp"].values, fc[["meas_x", "meas_y", "meas_z"]].values, src["gt_radius"])
    cg = fc[["sk", "cand_idx"]].copy(); cg["cand_gt"] = gid
    fc = fc.merge(cg, on=["sk", "cand_idx"], how="left")
    assoc = fa.merge(cg, on=["sk", "cand_idx"], how="left")
    assoc["cand_gt"] = assoc["cand_gt"].fillna(-1).astype(np.int64)
    cand_pos = fc[["sk", "meas_x", "meas_y", "meas_z", "cand_idx"]].copy(); cand_pos["cand_gt"] = gid
    assoc["trk_gt"], n_birth = C.build_last_measurement_gt(assoc, cand_pos, ftk, gt, src["gt_radius"], True, 1)
    # --- descriptor source events: birth (candidate that coincides with the track's first updated row) + assigned updates
    tr = ftk.sort_values("stamp").groupby("track_id", as_index=False).first()
    tr = tr[tr["updated"] == 1].copy()
    tr["sk"] = C.skey(tr["stamp"].values)
    m = tr.merge(cand_pos, on="sk", how="left", suffixes=("", "_c"))
    m["dd"] = np.sqrt((m["x"] - m["meas_x"]) ** 2 + (m["y"] - m["meas_y"]) ** 2 + (m["z"] - m["meas_z"]) ** 2)
    m = m[m["dd"] < 1e-3].sort_values("dd").drop_duplicates("track_id")
    births = pd.DataFrame({"track_id": m["track_id"].values, "sk": m["sk"].values, "idx": m["cand_idx"].values, "kind": 0})
    upd = assoc.loc[assoc["assigned"] == 1, ["track_id", "sk", "cand_idx"]].rename(columns={"cand_idx": "idx"}).drop_duplicates(["track_id", "sk"])
    upd["kind"] = 1
    ev = pd.concat([births, upd], ignore_index=True).sort_values(["track_id", "sk", "kind"]).reset_index(drop=True)
    return assoc, ev, raw_cands, dict(n_birth=int(n_birth), n_births_matched=len(births), n_tracks=int(ftk["track_id"].nunique()))


def replay_descriptors(ev, real):
    """ev: (track_id, sk, idx, kind) sorted; real(sk, idx) -> bool. Returns DataFrame (track_id, sk_ev, d_sk, d_idx, d_real): the descriptor
    source of each track after each event."""
    rows = []
    cur = {}
    for tid, sk, idx, kind in zip(ev["track_id"].values, ev["sk"].values, ev["idx"].values, ev["kind"].values):
        sk = int(sk); idx = int(idx)
        if kind == 0 or tid not in cur:
            cur[tid] = (sk, idx, real(sk, idx))
        else:
            ds, di, dr = cur[tid]
            if dr and real(sk, idx):
                cur[tid] = (sk, idx, True)       # real feature replaces the descriptor
            # else: placeholder candidate (kept), or placeholder-born track (stays a 3-vector)
        rows.append((tid, sk) + cur[tid])
    return pd.DataFrame(rows, columns=["track_id", "sk_ev", "d_sk", "d_idx", "d_real"])


def source_table(src, args, dumps):
    assoc, ev, raw_cands, info = build_pairs(src, args)
    any_bb = args.backbones[0]
    keys = dumps[any_bb][0]
    n_key_union = len(set().union(*[set(dumps[b][0]) for b in args.backbones]))
    if any(set(dumps[b][0]) != set(keys) for b in args.backbones[1:]):
        # only possible when a dump tail was truncated (load_dump): score on the keys present under every backbone
        keys = set.intersection(*[set(dumps[b][0]) for b in args.backbones])
        print("[%s] dump key sets differ (truncated tails): using the %d keys common to all backbones (union %d)" % (src["name"], len(keys), n_key_union))
    info_keys = dict(n_keys_common=len(keys), n_keys_union=n_key_union)
    real = lambda sk, idx: (int(sk), int(idx)) in keys
    ds = replay_descriptors(ev, real)
    a = assoc.copy()
    a["row"] = np.arange(len(a))
    a = a.sort_values("sk")
    d = ds.sort_values("sk_ev")
    a = pd.merge_asof(a, d, left_on="sk", right_on="sk_ev", by="track_id", direction="backward", allow_exact_matches=False).sort_values("row")
    a["d_real"] = a["d_real"].fillna(False).astype(bool)
    a["c_real"] = [real(sk, i) for sk, i in zip(a["sk"].values, a["cand_idx"].values)]
    a["comparable"] = a["d_real"] & a["c_real"]
    # --- join check (a): dump rows vs fine_cands rows
    rc = raw_cands.copy(); rc["sk"] = C.skey(rc["stamp"]); rc = rc.drop_duplicates(["sk", "cand_idx"])
    meta = dumps[any_bb][1]
    j = meta.merge(rc, left_on=["sk", "idx"], right_on=["sk", "cand_idx"], how="left", suffixes=("", "_log"))
    inlog = j["cand_idx"].notna()
    both = j[inlog]
    ck = dict(n_dump_rows=len(meta), n_dump_rows_found_in_fine_cands=int(inlog.sum()),
              n_fine_cands_observed=int((rc["observed"] == 1).sum()) if "observed" in rc else len(rc),
              n_fine_cands_observed_with_dump=int(((rc["observed"] == 1) & rc.set_index(["sk", "cand_idx"]).index.isin(list(keys))).sum()) if "observed" in rc else None,
              box_id_mismatch=int((both["box_id"] != both["cand_box_id"]).sum()),
              meas_max_abs_diff=float(np.nanmax(np.abs(both[["meas_x", "meas_y", "meas_z"]].values - both[["meas_x_log", "meas_y_log", "meas_z_log"]].values))) if len(both) else None)
    # --- logged s vs dump cosine for the configured backbone (all fine_assoc rows where both descriptors are comparable)
    cb = args.configured_backbone
    ck["configured_backbone"] = cb
    if cb in dumps:
        keys_b, _, F, _ = dumps[cb]
        sub = a[a["comparable"]]
        s_dump = np.array([F[keys_b[(int(x), int(y))]] @ F[keys_b[(int(u), int(v))]] for x, y, u, v in zip(sub["d_sk"].values, sub["d_idx"].values, sub["sk"].values, sub["cand_idx"].values)])
        diff = np.abs(s_dump - sub["s"].values)
        ck.update(n_checked=len(sub), s_max_abs_diff=float(diff.max()) if len(diff) else None, s_mean_abs_diff=float(diff.mean()) if len(diff) else None,
                  n_diff_gt_1e5=int((diff > 1e-5).sum()), n_diff_gt_1e4=int((diff > 1e-4).sum()))
        nc = a[~a["comparable"]]
        ck.update(n_not_comparable_rows=len(nc), n_not_comparable_logged_s_zero=int((nc["s"].values == 0.0).sum()),
                  n_not_comparable_logged_s_nonzero=int((nc["s"].values != 0.0).sum()))
        ck["worst"] = [dict(track_id=int(t), stamp=float(st), cand_idx=int(ci), s_log=float(sl), s_dump=float(sd))
                       for t, st, ci, sl, sd in zip(sub["track_id"].values[np.argsort(-diff)[:5]], sub["stamp"].values[np.argsort(-diff)[:5]],
                                                    sub["cand_idx"].values[np.argsort(-diff)[:5]], sub["s"].values[np.argsort(-diff)[:5]], s_dump[np.argsort(-diff)[:5]])]
    # --- calib's re-acquisition selection
    ok_c = (a["cand_gt"] >= 0) & np.isfinite(a["s"].values)
    ok_t = a["trk_gt"].notna() & (a["trk_gt"] >= 0)
    use = a[ok_c & ok_t]
    ra = use[use["t_since_update"] >= args.reacq_gap].copy()
    sel = dict(calib_reacq_same=int((ra["trk_gt"] == ra["cand_gt"]).sum()), calib_reacq_diff=int((ra["trk_gt"] != ra["cand_gt"]).sum()))
    ra_c = ra[ra["comparable"]].copy()
    ra_c["same"] = (ra_c["trk_gt"] == ra_c["cand_gt"]).astype(int)
    sel.update(common_same=int(ra_c["same"].sum()), common_diff=int((1 - ra_c["same"]).sum()),
               dropped_not_comparable=len(ra) - len(ra_c))
    for b in args.backbones:
        keys_b, _, F, _ = dumps[b]
        ra_c["s_" + b] = [F[keys_b[(int(x), int(y))]] @ F[keys_b[(int(u), int(v))]] for x, y, u, v in zip(ra_c["d_sk"].values, ra_c["d_idx"].values, ra_c["sk"].values, ra_c["cand_idx"].values)]
    ra_c["source"] = src["name"]
    ra_c["cluster"] = src["name"] + ":" + ra_c["track_id"].astype(str)
    cols = ["source", "cluster", "track_id", "stamp", "cand_idx", "d_sk", "d_idx", "t_since_update", "trk_gt", "cand_gt", "same", "s"] + ["s_" + b for b in args.backbones]
    info.update(info_keys)
    return ra_c[cols].reset_index(drop=True), ck, sel, info


def boot(pairs, args, name):
    """AUC, pair-bootstrap CI, track-cluster-bootstrap CI per backbone, paired difference CIs. Same resamples for every backbone."""
    same = pairs[pairs["same"] == 1]; diff = pairs[pairs["same"] == 0]
    res = dict(name=name, n_same=len(same), n_diff=len(diff))
    if len(same) < 5 or len(diff) < 5:
        res["skipped"] = "fewer than 5 same or diff pairs"
        return res
    S = {b: same["s_" + b].values for b in args.backbones}
    D = {b: diff["s_" + b].values for b in args.backbones}
    rng = np.random.default_rng(args.seed + 7)
    B = args.boot
    ia = rng.integers(0, len(same), (B, len(same)))
    ib = rng.integers(0, len(diff), (B, len(diff)))
    pb = {b: np.array([auc_of(S[b][ia[k]], D[b][ib[k]]) for k in range(B)]) for b in args.backbones}
    # cluster bootstrap: resample tracks (clusters) with replacement, take all their pairs
    cl = pairs["cluster"].values
    ucl = np.unique(cl)
    idx_of = {c: np.flatnonzero(cl == c) for c in ucl}
    sc = {b: pairs["s_" + b].values for b in args.backbones}
    y = pairs["same"].values
    cb = {b: [] for b in args.backbones}
    rng2 = np.random.default_rng(args.seed + 11)
    for _ in range(B):
        pick = rng2.integers(0, len(ucl), len(ucl))
        ii = np.concatenate([idx_of[ucl[p]] for p in pick])
        yy = y[ii]
        if yy.sum() < 3 or (1 - yy).sum() < 3:
            for b in args.backbones:
                cb[b].append(np.nan)
            continue
        for b in args.backbones:
            cb[b].append(auc_of(sc[b][ii][yy == 1], sc[b][ii][yy == 0]))
    cb = {b: np.array(v) for b, v in cb.items()}
    ci = lambda v: [float(np.nanpercentile(v, 2.5)), float(np.nanpercentile(v, 97.5))]
    res["n_clusters"] = int(len(ucl))
    res["n_clusters_with_same"] = int(pairs[pairs["same"] == 1]["cluster"].nunique())
    res["backbones"] = {b: dict(auc=float(auc_of(S[b], D[b])), ci_pair=ci(pb[b]), ci_cluster=ci(cb[b]), mean_s_same=float(S[b].mean()), mean_s_diff=float(D[b].mean()))
                        for b in args.backbones}
    res["diffs"] = {}
    for a_, b_ in args.diffs:
        d = res["backbones"][a_]["auc"] - res["backbones"][b_]["auc"]
        dp = pb[a_] - pb[b_]
        dc = cb[a_] - cb[b_]
        res["diffs"]["%s-%s" % (a_, b_)] = dict(diff=float(d), ci_pair=ci(dp), ci_cluster=ci(dc),
                                                 frac_pair_boot_le0=float((dp <= 0).mean()), frac_cluster_boot_le0=float(np.nanmean(dc <= 0)))
    return res


def md(res, args):
    if "skipped" in res:
        return "%s: skipped (%s; same %d diff %d)\n" % (res["name"], res["skipped"], res["n_same"], res["n_diff"])
    L = ["**%s** (n same %d, n diff %d, tracks %d, tracks with a same pair %d; identical for all backbones)\n" % (res["name"], res["n_same"], res["n_diff"], res["n_clusters"], res["n_clusters_with_same"]),
         "| backbone | AUC | 95% CI (pair bootstrap) | 95% CI (track-cluster bootstrap) | mean s same / diff |", "|---|---|---|---|---|"]
    for b in args.backbones:
        r = res["backbones"][b]
        L.append("| %s | %.3f | %.3f-%.3f | %.3f-%.3f | %.3f / %.3f |" % (b, r["auc"], *r["ci_pair"], *r["ci_cluster"], r["mean_s_same"], r["mean_s_diff"]))
    L += ["", "| difference | AUC diff | 95% CI (pair) | 95% CI (cluster) | share of pair resamples <= 0 |", "|---|---|---|---|---|"]
    for k, r in res["diffs"].items():
        L.append("| %s | %+.3f | %+.3f..%+.3f | %+.3f..%+.3f | %.3f |" % (k, r["diff"], *r["ci_pair"], *r["ci_cluster"], r["frac_pair_boot_le0"]))
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", action="append", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--backbones", default=",".join(BACKBONES))
    ap.add_argument("--configured-backbone", default="clip_vitb32")
    ap.add_argument("--reacq-gap", type=float, default=0.5)
    ap.add_argument("--boot", type=int, default=2000)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()
    args.backbones = [b.strip() for b in args.backbones.split(",")]
    bb = args.backbones
    args.diffs = [(a, b) for a, b in [("dinov3_vits16", "dinov2_vits14"), ("dinov3_vits16", "clip_vitb32"), ("dinov2_vits14", "clip_vitb32"),
                                      ("dinov3_vits16", "resnet50"), ("dinov2_vits14", "resnet50"), ("clip_vitb32", "resnet50")] if a in bb and b in bb]
    os.makedirs(args.out, exist_ok=True)
    srcs = [parse_source(s) for s in args.source]
    allp, summ = [], dict(argv=sys.argv[1:], backbones=bb, reacq_gap=args.reacq_gap, boot=args.boot, sources={})
    report = []
    for src in srcs:
        dumps = {b: load_dump(os.path.join(src["dump"], "feat_%s.csv.gz" % b)) for b in bb}
        pairs, ck, sel, info = source_table(src, args, dumps)
        summ["sources"][src["name"]] = dict(run=src["run"], dump=src["dump"], dump_info={b: dumps[b][3] for b in bb}, join_check=ck, selection=sel, info=info)
        pairs.to_csv(os.path.join(args.out, "pairs_%s.csv" % src["name"]), index=False, float_format="%.6f")
        allp.append(pairs)
        res = boot(pairs, args, src["name"])
        summ["sources"][src["name"]]["result"] = res
        report.append(md(res, args))
    if len(srcs) > 1:
        pooled = pd.concat(allp, ignore_index=True)
        res = boot(pooled, args, "pooled")
        summ["pooled"] = res
        report.append(md(res, args))
    json.dump(summ, open(os.path.join(args.out, "reacq_common.json"), "w"), indent=1)
    open(os.path.join(args.out, "reacq_common.md"), "w").write("\n".join(report))
    print("\n".join(report))
    for n, s in summ["sources"].items():
        print("[%s] selection %s\n[%s] join check %s" % (n, s["selection"], n, {k: v for k, v in s["join_check"].items() if k != "worst"}))


if __name__ == "__main__":
    main()
