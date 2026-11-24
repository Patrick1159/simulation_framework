#!/usr/bin/env python3
"""Fine-stage fragmentation diagnosis from the K6 logs + GT (round 2, item 6).

For every fine track birth (the first updated row of a track = the candidate that created it) the GT labelling of calib.py (per-frame Hungarian, gate 1 m) classifies:
  (a) the birth candidate has no GT id                                  -> false / clutter
  (b) a GT person with the candidate's id already had a live fine track  -> fragmentation, sub-classified by why that track did not take the candidate:
        b1 outside the chi2 gate (d2 > gate; d2 given)
        b2 inside the gate but total LLR (kin + app) <= 0
        b3 inside the gate, total LLR > 0, lost the Hungarian (the track took another candidate in that frame)
        b4 inside the gate, total LLR > 0, but the track was not assigned to anything (unexpected)
        b0 the pair is not in the log and no d2 could be computed (no state row of the track before the frame)
  (c) genuine first appearance of the person, or re-appearance after every earlier track of the person had died.
"Live" = a published fine track (row in fine_tracks at the birth stamp, track born earlier) whose label (GT id of its last real measurement strictly before the birth stamp) is the
candidate's GT id; published rows exist while the track age < MAX_TRACKER_AGE (rematch_node, read from rosparam_dump.yaml when present).
d2 of a gated-out pair is not logged (fine_assoc holds in-gate pairs only).  It is computed here from the track's last logged state before the birth stamp (fine_tracks: state and the diagonal of
P are logged, off-diagonals are not): x_pred = x + v dt; position covariance P_pred = P_xx + dt^2 P_vv + Q_xx(dt) with the run's q (diagonal Q in the optical frame: q_xy on the two
horizontal axes, q_z on the vertical one) and the cross term 2 dt P_xv dropped (P_xv = 0).  S = P_pred + R_cand (R from fine_cands).  The cross term is bounded by |P_xv| <= sqrt(P_xx P_vv); d2 is also
evaluated at both bounds, and the class is reported as robust only if it does not change.  The approximation is validated against the logged d2 of the in-gate pairs.
Usage: python3 frag_diag.py --run-dir RUN --gt gt.csv --up-axis -y --out OUTDIR
"""
import argparse
import os
import re
import sys

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib as C  # noqa: E402


def read_params(run_dir):
    p = os.path.join(run_dir, "rosparam_dump.yaml")
    out = {}
    if os.path.exists(p):
        txt = open(p).read()
        for k in ("q_xy", "q_z", "GATE_CHI2"):
            m = re.search(r"^\s*%s:\s*([0-9.eE+-]+)" % k, txt, re.M)
            if m:
                out[k] = float(m.group(1))
        sec = re.search(r"^rematch_node:\n((?:[ ]+.*\n)+)", txt, re.M)
        if sec:
            m = re.search(r"MAX_TRACKER_AGE:\s*([0-9.]+)", sec.group(1))
            if m:
                out["MAX_TRACKER_AGE"] = float(m.group(1))
            m = re.search(r"UNMATCHED_PUBLISH_TIMEOUT:\s*([0-9.]+)", sec.group(1))
            if m:
                out["UNMATCHED_PUBLISH_TIMEOUT"] = float(m.group(1))
    return out


def pred_d2(tr_prev, cand, dt, qxy, qz, cross):
    """tr_prev: row of fine_tracks (log frame; optical axes x, y(vertical), z); cand: row of fine_cands (log frame).  cross in {0, +1, -1}: P_xv = cross sqrt(P_xx P_vv)."""
    d2 = 0.0
    q = np.array([qxy, qz, qxy])  # optical frame: y is vertical
    for k, (pk, vk, Pxx, Pvv, nm) in enumerate([("x", "vx", "P00", "P33", "R00"), ("y", "vy", "P11", "P44", "R11"), ("z", "vz", "P22", "P55", "R22")]):
        nu = cand["m" + pk] - (tr_prev[pk] + tr_prev[vk] * dt)
        Ppp = tr_prev[Pxx] + dt * dt * tr_prev[Pvv] + q[k] * dt ** 3 / 3 + 2 * dt * cross * np.sqrt(tr_prev[Pxx] * tr_prev[Pvv])
        Sk = Ppp + cand[nm]
        d2 += nu * nu / Sk  # R is diagonal in the optical frame, and so is the approximated P_pred: S is diagonal
    return d2


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--gt", required=True)
    ap.add_argument("--up-axis", default="z")
    ap.add_argument("--label-rule", choices=["hungarian", "nearest"], default="hungarian")
    ap.add_argument("--gt-radius", type=float, default=1.0)
    ap.add_argument("--gt-max-gap", type=float, default=0.2)
    ap.add_argument("--max-age", type=float, default=None, help="MAX_TRACKER_AGE of the fine stage (default: rosparam_dump.yaml rematch_node, else 1.0)")
    ap.add_argument("--q-xy", type=float, default=None)
    ap.add_argument("--q-z", type=float, default=None)
    ap.add_argument("--gate", type=float, default=11.34)
    ap.add_argument("--out", required=True)
    argv = sys.argv[1:]
    for i, tok in enumerate(argv):
        if tok == "--up-axis" and i + 1 < len(argv) and re.fullmatch(r"-[xyz]", argv[i + 1]):
            argv[i:i + 2] = ["--up-axis=" + argv[i + 1]]
            break
    a = ap.parse_args(argv)
    C.guard_paths([a.run_dir, a.gt, a.out])
    C.LABEL_RULE = a.label_rule
    prm = read_params(a.run_dir)
    max_age = a.max_age or prm.get("MAX_TRACKER_AGE", 1.0)
    qxy, qz = a.q_xy or prm.get("q_xy", 1.0), a.q_z or prm.get("q_z", 0.05)
    os.makedirs(a.out, exist_ok=True)

    W = C.up_rotation(a.up_axis)
    gdf = pd.read_csv(a.gt)
    C.apply_W_points(gdf, W, ["x", "y", "z"])
    gt = C.GT(gdf, a.gt_max_gap)
    fc_raw, _ = C.read_log(a.run_dir, "fine_cands")
    fa, _ = C.read_log(a.run_dir, "fine_assoc")
    ftk, _ = C.read_log(a.run_dir, "fine_tracks")
    R6 = ["R00", "R01", "R02", "R11", "R12", "R22"]
    fc_log = fc_raw.copy()                               # log frame (for d2)
    fc_log["sk"] = C.skey(fc_log["stamp"])
    fc_log = fc_log.drop_duplicates(["sk", "cand_idx"])
    fc = fc_raw.copy()                                    # work frame (for GT)
    C.apply_W_points(fc, W, ["meas_x", "meas_y", "meas_z"])
    fc["sk"] = C.skey(fc["stamp"]); fc = fc.drop_duplicates(["sk", "cand_idx"]); fc = fc[fc["observed"] == 1]
    gid, _, _ = C.assoc_gt(gt, fc["stamp"].values, fc[["meas_x", "meas_y", "meas_z"]].values, a.gt_radius)
    fc["cand_gt"] = gid
    fa = fa.copy(); fa["sk"] = C.skey(fa["stamp"])
    cg = fc[["sk", "cand_idx", "cand_gt"]]
    assoc = fa.merge(cg, on=["sk", "cand_idx"], how="left"); assoc["cand_gt"] = assoc["cand_gt"].fillna(-1).astype(np.int64)
    ftw = ftk.copy(); C.apply_W_points(ftw, W, ["x", "y", "z"])   # work frame copy (positions only; events need positions to find the birth candidate)
    cand_pos = fc[["sk", "meas_x", "meas_y", "meas_z", "cand_gt"]]
    ev, nb = C.track_events(assoc, cand_pos, ftw, True)
    ftk = ftk.copy(); ftk["sk"] = C.skey(ftk["stamp"])
    ev_sorted = ev.rename(columns={"sk": "sk_ev"}).assign(sk=lambda d: d["sk_ev"]).sort_values("sk")

    def label_before(rows):
        q = rows[["track_id", "sk"]].copy(); q["row"] = np.arange(len(q)); q = q.sort_values("sk")
        m = pd.merge_asof(q, ev_sorted[["sk", "track_id", "last_gt"]], on="sk", by="track_id", direction="backward", allow_exact_matches=False).sort_values("row")
        return m["last_gt"].values
    ftk["prev_gt"] = label_before(ftk)
    first = ftk.groupby("track_id")["sk"].min().rename("first_sk")
    last = ftk.groupby("track_id")["sk"].max().rename("last_sk")
    ftk = ftk.join(first, on="track_id").join(last, on="track_id")
    run_end = ftk["sk"].max()

    # --- validate the d2 approximation against the logged d2 of the in-gate pairs
    prev_rows = ftk.sort_values("sk")[["track_id", "sk", "stamp", "x", "y", "z", "vx", "vy", "vz", "P00", "P11", "P22", "P33", "P44", "P55", "t_since_update"]]
    fl = fc_log.rename(columns={"meas_x": "mx", "meas_y": "my", "meas_z": "mz"})
    val = fa.copy()
    val["row"] = np.arange(len(val))
    val = val.sort_values("sk")
    pr = prev_rows.rename(columns={"sk": "sk_prev", "stamp": "stamp_prev"}).assign(sk=lambda d: d["sk_prev"])
    mv = pd.merge_asof(val, pr, on="sk", by="track_id", direction="backward", allow_exact_matches=False, suffixes=("", "_p")).sort_values("row")
    mv = mv.merge(fl[["sk", "cand_idx", "mx", "my", "mz", "R00", "R11", "R22"]], on=["sk", "cand_idx"], how="left")
    okv = mv["x"].notna() & mv["mx"].notna()
    approx = np.array([pred_d2(r, r, (r["stamp"] - r["stamp_prev"]), qxy, qz, 0) if ok else np.nan for r, ok in zip(mv.to_dict("records"), okv.values)])
    ratio = approx / mv["d2"].values
    use = np.isfinite(ratio) & (mv["d2"].values > 0.2)
    vstat = dict(n=int(use.sum()), median_ratio=float(np.nanmedian(ratio[use])), p10=float(np.nanpercentile(ratio[use], 10)), p90=float(np.nanpercentile(ratio[use], 90)),
                 corr_log=float(np.corrcoef(np.log(approx[use]), np.log(mv["d2"].values[use]))[0, 1]))

    # --- births
    births = ev.sort_values(["track_id", "sk"]).groupby("track_id", as_index=False).first().rename(columns={"sk": "birth_sk", "last_gt": "birth_gt"})
    births = births.merge(last.reset_index(), on="track_id").merge(first.reset_index(), on="track_id")
    births["birth_stamp"] = births["birth_sk"] / 1e6
    fa_in = fa.set_index(["sk", "track_id", "cand_idx"]) if len(fa) else None
    asg_by_track_frame = fa[fa["assigned"] == 1].groupby(["sk", "track_id"])["cand_idx"].first().to_dict()
    # birth candidate index: the candidate whose centroid coincides with the track's first position
    bc = []
    t_first = ftk.sort_values("sk").groupby("track_id").first()
    for tid, r in t_first.iterrows():
        c = fl[fl["sk"] == r["sk"]]
        dd = np.sqrt((c["mx"] - r["x"]) ** 2 + (c["my"] - r["y"]) ** 2 + (c["mz"] - r["z"]) ** 2) if len(c) else pd.Series(dtype=float)
        bc.append((tid, int(c.loc[dd.idxmin(), "cand_idx"]) if len(c) and dd.min() < 1e-3 else -1))
    births = births.merge(pd.DataFrame(bc, columns=["track_id", "cand_idx"]), on="track_id")
    seen_gt_births = {}
    rows = []
    for b in births.sort_values("birth_sk").itertuples():
        sk, g = b.birth_sk, int(b.birth_gt) if pd.notna(b.birth_gt) else -1
        row = dict(track_id=b.track_id, stamp=b.birth_stamp, gt=g, cand_idx=b.cand_idx, last_stamp=b.last_sk / 1e6)
        if g < 0:
            row["cls"] = "a_no_gt"
        else:
            ex = ftk[(ftk["sk"] == sk) & (ftk["first_sk"] < sk) & (ftk["prev_gt"] == g)]
            ex = ex[ex["t_since_update"] <= max_age + 1e-6]
            if len(ex):
                row["cls"] = "b_fragmentation"
                best = None
                for tr in ex.itertuples():
                    tid2 = tr.track_id
                    pair = fa[(fa["sk"] == sk) & (fa["track_id"] == tid2) & (fa["cand_idx"] == b.cand_idx)]
                    d2s = None
                    prev = prev_rows[(prev_rows["track_id"] == tid2) & (prev_rows["sk"] < sk)]
                    cand = fl[(fl["sk"] == sk) & (fl["cand_idx"] == b.cand_idx)]
                    if len(prev) and len(cand):
                        p = prev.iloc[-1]; cc = cand.iloc[0]
                        dt = sk / 1e6 - p["stamp"]
                        d2s = [pred_d2(p, cc, dt, qxy, qz, cr) for cr in (0, 1, -1)]
                    cur = dict(other_track=tid2, other_age=tr.t_since_update, in_log=len(pair) > 0, d2=d2s)
                    if len(pair):
                        pr_ = pair.iloc[0]
                        cur.update(logged_d2=float(pr_["d2"]), total_llr=float(pr_["llr_kin"] + pr_["llr_app"]))
                    if best is None or (cur.get("d2") and (not best.get("d2") or cur["d2"][0] < best["d2"][0])) or (cur["in_log"] and not best["in_log"]):
                        best = cur
                row["other_track"], row["other_age"] = best["other_track"], best["other_age"]
                row["d2"] = best["d2"][0] if best.get("d2") else np.nan
                row["d2_min_over_cross_bound"] = min(best["d2"]) if best.get("d2") else np.nan
                row["d2_max_over_cross_bound"] = max(best["d2"]) if best.get("d2") else np.nan
                if best["in_log"]:
                    row["total_llr"] = best["total_llr"]
                    if best["total_llr"] <= 0:
                        row["sub"] = "b2_inside_gate_LLR<=0"
                    else:
                        took = asg_by_track_frame.get((sk, best["other_track"]))
                        row["sub"] = "b3_lost_hungarian" if took is not None else "b4_unassigned_despite_LLR>0"
                elif best.get("d2"):
                    lo, hi = min(best["d2"]), max(best["d2"])
                    row["sub"] = "b1_outside_gate" if (lo > a.gate) else ("b1_outside_gate(approx)" if best["d2"][0] > a.gate else "b1?_approx_d2_inside_gate")
                    row["robust"] = bool((lo > a.gate) or (hi <= a.gate))
                else:
                    row["sub"] = "b0_no_state_row"
            else:
                row["cls"] = "c_first_appearance" if g not in seen_gt_births else "c_reappearance_after_death"
        seen_gt_births[g] = True if g >= 0 else seen_gt_births.get(g)
        rows.append(row)
    B = pd.DataFrame(rows)
    B.to_csv(os.path.join(a.out, "frag_births.csv"), index=False, float_format="%.4f")

    # --- deaths
    deaths = []
    for tid, r in last.reset_index().itertuples(index=False):
        dead = r < run_end
        lbl = ev[ev["track_id"] == tid].sort_values("sk")["last_gt"]
        deaths.append((tid, bool(dead), int(lbl.iloc[-1]) if len(lbl) else -1))
    D = pd.DataFrame(deaths, columns=["track_id", "died_before_run_end", "last_gt"])
    ndead = int(D["died_before_run_end"].sum())

    rep = ["# Fine-stage fragmentation diagnosis", "",
           "Run `%s`; GT `%s`; label rule %s (gate %.1f m); MAX_TRACKER_AGE = %.2f s (rematch_node), UNMATCHED_PUBLISH_TIMEOUT = %s s; run q_xy = %.3g, q_z = %.3g; chi2 gate %.2f." % (
               os.path.abspath(a.run_dir), os.path.abspath(a.gt), a.label_rule, a.gt_radius, max_age, prm.get("UNMATCHED_PUBLISH_TIMEOUT", "n/a"), qxy, qz, a.gate), "",
           "Tracks (fine track ids) = births = %d; track ids that ended before the run end (deaths) = %d.  See the module docstring for the class definitions and for the d2 approximation." % (len(B), ndead), "",
           "Validation of the d2 approximation (P_xv = 0, last logged state before the stamp) against the logged d2 of the %d in-gate pairs with logged d2 > 0.2: median approx/logged = %.2f (10-90 %%: %.2f-%.2f), "
           "correlation of the logs = %.2f." % (vstat["n"], vstat["median_ratio"], vstat["p10"], vstat["p90"], vstat["corr_log"]), ""]
    cnt = B["cls"].value_counts()
    rows_ = [[k, int(v)] for k, v in cnt.items()]
    rep.append(C.md_table(["class", "births"], rows_))
    rep.append("")
    if "sub" in B:
        sub = B[B["cls"] == "b_fragmentation"]["sub"].value_counts()
        rep.append("Fragmentation births by the reason the existing track of the same GT person did not take the candidate:")
        rep.append("")
        rep.append(C.md_table(["reason", "births"], [[k, int(v)] for k, v in sub.items()]))
        rep.append("")
        fr = B[B["cls"] == "b_fragmentation"]
        if len(fr):
            rep.append(C.md_table(["track", "stamp - t0 (s)", "GT", "other track", "its age (s)", "d2 (P_xv=0)", "d2 range (cross bound)", "total LLR (if in log)", "reason", "robust"],
                                  [[r.track_id, "%.2f" % (r.stamp - ftk["stamp"].min()), r.gt, r.other_track, "%.2f" % r.other_age,
                                    "%.1f" % r.d2 if np.isfinite(r.d2) else "n/a",
                                    "%.1f-%.1f" % (r.d2_min_over_cross_bound, r.d2_max_over_cross_bound) if np.isfinite(r.d2_min_over_cross_bound) else "n/a",
                                    "%.2f" % r.total_llr if "total_llr" in B and pd.notna(r.total_llr) else "-", r.sub, getattr(r, "robust", "") if "robust" in B else ""]
                                   for r in fr.itertuples()]))
            rep.append("")
    per = B.groupby("gt")["cls"].value_counts().unstack(fill_value=0)
    rep.append("Births per GT id (-1 = no GT id) and class:")
    rep.append("")
    rep.append(C.md_table(["gt id"] + list(per.columns), [[i] + [int(v) for v in r] for i, r in per.iterrows()]))
    rep.append("")
    dg = D[D["died_before_run_end"]].groupby("last_gt").size()
    rep.append("Track deaths (last published row before the run end) by the GT id of the track's last real measurement: %s." % {int(k): int(v) for k, v in dg.items()})
    life = (ftk.groupby("track_id")["stamp"].agg(lambda s: s.max() - s.min()))
    n_upd = ev.groupby("track_id").size()
    rep.append("Track lifetime (first to last published row): median %.2f s; tracks with a single real measurement (birth only) = %d; tracks with <= 3 real measurements = %d." % (
        life.median(), int((n_upd == 1).sum()), int((n_upd <= 3).sum())))
    with open(os.path.join(a.out, "frag_report.md"), "w") as f:
        f.write("\n".join(rep) + "\n")
    print("wrote", os.path.join(a.out, "frag_report.md"))


if __name__ == "__main__":
    main()
