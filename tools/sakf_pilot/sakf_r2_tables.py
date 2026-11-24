#!/usr/bin/env python3
"""Round 2 tables. usage: sakf_r2_tables.py DATA_DIR  (DATA_DIR/<bag>/{meas.csv,meas_r2.csv,matched_boxes.csv}, DATA_DIR/r2/tune_grid.csv)
Selection rule (fixed before the r2 run): max coverage (exact) -> max overlap (ties within 0.005 -> smaller imgsz -> higher conf)."""
import sys, pandas as pd, numpy as np
D = sys.argv[1]; pd.set_option("display.width", 250)
g = pd.read_csv(f"{D}/r2/tune_grid.csv")
top = g[g.coverage >= g.coverage.max() - 1e-9]
best = top[top.overlap_med >= top.overlap_med.max() - 0.005].sort_values(["imgsz", "conf"], ascending=[True, False]).iloc[0]
print("max coverage", g.coverage.max(), "configs at max", len(top)); print("CHOSEN", dict(best))
def cov_ov(meas, mt):
    m = mt.merge(meas.assign(t=meas.t.round(6)), on=["t", "det_id"], how="left") if False else None
for bag in ["pure_transverse_1", "occlusion", "multi_2"]:
    mt = pd.read_csv(f"{D}/{bag}/matched_boxes.csv"); mt["t"] = mt.t.round(6)
    row = {}
    for tag, f in (("r1", "meas.csv"), ("r2", "meas_r2.csv")):
        me = pd.read_csv(f"{D}/{bag}/{f}"); me["t"] = me.t.round(6)
        j = mt.merge(me, on=["t", "det_id"], how="left")
        has = j.n_sam_masks.fillna(0) > 0
        row[tag] = dict(n_boxes=len(j), coverage=has.mean(), usable=j.mz.notna().mean(), overlap_med=j.loc[has, "iou"].median(), q25=j.loc[has, "iou"].quantile(.25), q75=j.loc[has, "iou"].quantile(.75), masks_per_box=j.loc[has, "n_sam_masks"].mean())
    print(bag); print(pd.DataFrame(row).round(3).to_string())
