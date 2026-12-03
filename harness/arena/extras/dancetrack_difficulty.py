#!/usr/bin/env python3
"""DanceTrack-style association-difficulty measures (A2 adjacent IoU, A3 relative-position switches, A4 occlusion) of Arena run dirs, offline, laptop-only.

  dancetrack_difficulty.py RUN_DIR [RUN_DIR ...] --out OUT_DIR [--map-dir DIR] [--write-into-run] [--oracle-check] [--det-check]

Per run  OUT/<run tag>/dancetrack.json + dancetrack_boxes.csv; across runs  OUT/table.csv (with the rank composite C, computed over exactly the runs given:
one evaluation set per call, never pool dev and test) and OUT/cmd.txt.  Refuses an existing OUT.
--write-into-run   merge the block into the run's difficulty.json under "dancetrack" (difficulty.json.bak first); only for run dirs this pipeline owns.
--oracle-check     GT-front-end runs: agreement with oracle_visibility.csv (in view vs geom_reason; vis > 0 vs geom_reason == visible) -> OUT/oracle_check.json + csv.
--det-check        projection check against csv/detections.csv (box_from_2d): median |du centre| and width ratio for clean frames (vis >= 0.9, trunc = 0).
Definitions and deviations: scot_bench/image_difficulty.py docstring."""
import argparse
import json
import math
import os
import subprocess
import sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)  # image_difficulty.py: verbatim copy (branch dtmetrics 8bbbcdf), next to this file
for _d in (os.path.normpath(os.path.join(HERE, "..", "..", "..", "src", "scot_bench", "src")), os.path.join(os.environ.get("SF", "/nonexistent"), "src", "scot_bench", "src")):
    if os.path.isdir(_d):
        sys.path.insert(0, _d)  # scot_bench.static_layout (image_difficulty fallback without clutter.csv); in the container the tree is at $SF, /scripts is only harness/arena
import image_difficulty as idf  # noqa: E402


def clean(o):
    if isinstance(o, dict):
        return {str(k): clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [clean(v) for v in o]
    if isinstance(o, (np.floating, np.integer)):
        o = o.item()
    if isinstance(o, float) and (math.isnan(o) or math.isinf(o)):
        return None
    return o


def run_info(R):
    info = {"variant": "", "seed": "", "frontend": ""}
    vp = os.path.join(R, "variant.csv")
    if os.path.exists(vp):
        v = pd.read_csv(vp).iloc[0]
        info.update(variant=str(v.get("variant", "")), seed=str(v.get("seed", "")), frontend=str(v.get("frontend", "")))
    elif os.path.exists(os.path.join(R, "skins.csv")):
        s = pd.read_csv(os.path.join(R, "skins.csv"))
        if "variant" in s:
            info["variant"] = str(s["variant"].iloc[0])
    return info


def oracle_check(R, boxes, t_go):
    """Match our per-frame rows to oracle_visibility.csv rows (same id, |dt| <= 5 ms, t >= t_go).  Returns (summary dict, disagreement DataFrame)."""
    o = pd.read_csv(os.path.join(R, "oracle_visibility.csv"))
    o = o[o["t"] >= t_go].sort_values("t")
    b = boxes.sort_values("t")
    m = pd.merge_asof(b, o[["t", "id", "reason", "geom_reason", "n_rays", "n_clear"]].rename(columns={"t": "t_o"}).assign(t=lambda d: d["t_o"]), on="t", by="id",
                      direction="nearest", tolerance=0.005)
    n_unmatched = int(m["geom_reason"].isna().sum())
    m = m.dropna(subset=["geom_reason"])
    ours_in = m["in_view"] == 1
    orc_in = ~m["geom_reason"].isin(["fov", "depth"])
    dis_in = m[ours_in != orc_in]
    iv = m[ours_in & orc_in]
    ours_vis, orc_vis = iv["vis"] > 0, iv["geom_reason"] == "visible"
    dis_vis = iv[ours_vis != orc_vis]
    summary = {"n_rows_matched": int(len(m)), "n_rows_unmatched": n_unmatched,
               "in_view_agreement": float((ours_in == orc_in).mean()) if len(m) else float("nan"), "n_in_view_disagree": int(len(dis_in)),
               "n_both_in_view": int(len(iv)), "vis_gt0_agreement": float((ours_vis == orc_vis).mean()) if len(iv) else float("nan"),
               "n_vis_disagree": int(len(dis_vis)), "n_oracle_occluded_rows": int((iv["geom_reason"] == "occluded").sum()),
               "n_ours_vis_lt_0p5_rows": int((iv["vis"] < 0.5).sum())}
    d = pd.concat([dis_in.assign(kind="in_view"), dis_vis.assign(kind="vis")])
    if len(d):
        d = d[["kind", "t", "id", "in_view", "vis", "geom_reason", "n_rays", "n_clear", "blk_agent", "blk_clutter", "blk_map", "n_cols"]]
    return summary, d


def det_check(R, boxes, tol_t=0.005, tol_xy=0.5):
    det = pd.read_csv(os.path.join(R, "csv", "detections.csv"))
    gt = pd.read_csv(os.path.join(R, "csv", "gt.csv"))
    traj = {int(i): g for i, g in gt.groupby("id")}
    clean_rows = boxes[(boxes["in_view"] == 1) & (boxes["vis"] >= 0.9) & (boxes["trunc"] == 0)]
    dts = np.sort(det["t"].unique())
    du, wr = [], []
    for _, r in clean_rows.iterrows():
        k = int(np.argmin(np.abs(dts - r["t"])))
        if abs(dts[k] - r["t"]) > tol_t:
            continue
        g = traj[int(r["id"])]
        cx, cy = np.interp(r["t"], g["t"], g["x"]), np.interp(r["t"], g["t"], g["y"])
        d = det[(det["t"] == dts[k])]
        dist = np.hypot(d["x"] - cx, d["y"] - cy)
        if len(d) == 0 or dist.min() > tol_xy:
            continue
        dd = d.iloc[int(np.argmin(dist.values))]
        du.append(abs(0.5 * (dd["u_min"] + dd["u_max"]) - 0.5 * (r["u0_img"] + r["u1_img"])))
        wr.append((dd["u_max"] - dd["u_min"]) / (r["u1_img"] - r["u0_img"]))
    return {"n_clean_rows": int(len(clean_rows)), "n_matched": len(du), "median_abs_du_centre_px": float(np.median(du)) if du else float("nan"),
            "median_width_ratio_det_over_gt": float(np.median(wr)) if wr else float("nan")}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dirs", nargs="+")
    ap.add_argument("--out", required=True)
    ap.add_argument("--map-dir", default=None, help="static map dir override (runs without static_map/; P1/P3 share scot_m2_rackhall)")
    ap.add_argument("--write-into-run", action="store_true")
    ap.add_argument("--oracle-check", action="store_true")
    ap.add_argument("--det-check", action="store_true")
    a = ap.parse_args()
    if os.path.exists(a.out):
        sys.exit("output dir exists, refusing to overwrite: " + a.out)
    os.makedirs(a.out)
    try:
        git = subprocess.run("git rev-parse HEAD; git status --porcelain", shell=True, cwd=HERE, capture_output=True, text=True).stdout
    except Exception as e:  # noqa: BLE001
        git = repr(e)
    open(os.path.join(a.out, "cmd.txt"), "w").write(" ".join([sys.executable] + sys.argv) + "\n" + git)
    rows, checks = [], {}
    tags = set()
    for R in a.run_dirs:
        R = os.path.normpath(R)
        tag = os.path.basename(R)
        while tag in tags:
            tag += "_"
        tags.add(tag)
        od = os.path.join(a.out, tag)
        os.makedirs(od)
        res, boxes = idf.episode_metrics(R, map_dir=a.map_dir)
        json.dump(clean(res), open(os.path.join(od, "dancetrack.json"), "w"), indent=1)
        boxes.to_csv(os.path.join(od, "dancetrack_boxes.csv"), index=False)
        if a.write_into_run:
            dp = os.path.join(R, "difficulty.json")
            d = json.load(open(dp)) if os.path.exists(dp) else {}
            if os.path.exists(dp):
                os.replace(dp, dp + ".bak")
            d["dancetrack"] = clean(res)
            json.dump(d, open(dp, "w"), indent=1)
            boxes.to_csv(os.path.join(R, "dancetrack_boxes.csv"), index=False)
        if a.oracle_check:
            s, dis = oracle_check(R, boxes, res["window"]["t_go"])
            checks.setdefault(tag, {})["oracle"] = s
            dis.to_csv(os.path.join(od, "oracle_disagreements.csv"), index=False)
            print(tag, "oracle", json.dumps(clean(s)))
        if a.det_check:
            s = det_check(R, boxes)
            checks.setdefault(tag, {})["det"] = s
            print(tag, "det", json.dumps(clean(s)))
        info = run_info(R)
        A2, A3, A4 = res["A2"], res["A3"], res["A4"]
        rows.append({"run": tag, **info, "N": res["N"], "T": res["window"]["T"], "n_in_view_obj_frames": res["n_in_view_object_frames"],
                     "A2": A2["value"], "A2_n": A2["n_transitions"], "A3": A3["value"], "A3_n_switch": A3["n_switch"], "A3_n_lr": A3["n_switch_lr"],
                     "A3_n_ud": A3["n_switch_ud"], "A3_n_overlap": A3["n_overlap_transitions"], "A3_per_overlap": A3["per_overlap"], "A3_per_min": A3["per_min"],
                     "A4_frac": A4["frac_lt_0p5"], "A4_dur": A4["mean_duration_s"], "A4_n_runs": A4["n_runs"], "A4_n_censored": A4["n_censored"],
                     "A4_n_exit": A4["n_ended_by_exit"], "trunc_mean": res["trunc_mean"]})
        print(tag, "N=%d T=%d A2=%.4f A3=%.5f A4_frac=%.4f runs=%d" % (res["N"], res["window"]["T"], A2["value"], A3["value"], A4["frac_lt_0p5"], A4["n_runs"]))
    tab = pd.DataFrame(rows)
    tab["C"] = idf.rank_composite(tab)
    tab.to_csv(os.path.join(a.out, "table.csv"), index=False)
    if checks:
        json.dump(clean(checks), open(os.path.join(a.out, "checks.json"), "w"), indent=1)
    print(tab.to_string(index=False))


if __name__ == "__main__":
    main()
