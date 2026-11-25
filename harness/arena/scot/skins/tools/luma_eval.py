#!/usr/bin/env python3
"""luma_eval.py: person luma inside the FastSAM person masks, real dev recording vs rendered sim skins (spec .planning/2026-11-25-hc-skins/spec_brighten.md, calibration + luma table).
Runs in the scot:noetic image (FastSAM-s, cv2, pandas, GPU), reusing the segmentation of corner_eval.py (same box prompt, same >= 500 px validity, same fx-scaled erosion).
Per detection: mask = FastSAM box-prompt instance (sim: depth-silhouette box of the walker; dev: the labelled box, once raw and once with the node's depth cut), then the mask is eroded with
the seeding erosion (sim erode_it 1, dev erode_it 2, 5x5 kernel) to drop the blended silhouette edge, and the mean of Y (cv2 BGR2GRAY, 0-255) and V (max channel) over the pixels is taken.
A cell = median over detections of the per-detection mean, with the inter-quartile range, n, and the share of mask pixels (pooled) that sit at 255 (Y == 255 / any channel == 255).
usage: luma_eval.py --rig NAME=DIR [--rig NAME=DIR ...] --out DIR [--dev] [--labels labels_r2.csv] [--zmin 1 --zmax 4]
Writes <out>/luma_<name>.csv (one row per detection), luma_summary.md."""
import argparse
import os
import sys

import cv2
import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import corner_eval as ce  # noqa: E402

BINS = [(1, 2), (2, 3), (3, 4)]


def stats(img, mask, kind):
    er = cv2.erode(mask.astype(np.uint8), np.ones((ce.ERODE_K, ce.ERODE_K), np.uint8), iterations=ce.CONST[kind]["erode_it"]).astype(bool)
    n = int(er.sum())
    if n < 50:
        return None
    px = img[er]                                   # (n, 3) BGR
    y = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)[er].astype(np.float64)
    v = px.max(1).astype(np.float64)
    return dict(n_px=n, Y=float(y.mean()), Ymed=float(np.median(y)), V=float(v.mean()), n_y255=int((y >= 255).sum()), n_v255=int((v >= 255).sum()))


def eval_rig(name, rigdir, out, zmin, zmax):
    fr = pd.read_csv(os.path.join(rigdir, "frames.csv"))
    fr = fr[(fr.z_c >= zmin) & (fr.z_c < zmax)]
    recs = []
    for fn, L in fr.groupby("frame"):
        img = cv2.imread(os.path.join(rigdir, "frames", fn))
        prm = ce.segment(img)
        for r in L.itertuples():
            m = ce.box_mask(prm, [float(r.x0), float(r.y0), float(r.x1 + 1), float(r.y1 + 1)])
            if m is None or m.sum() < ce.MIN_MASK_PX:
                continue
            s = stats(img, m, "sim")
            if s:
                recs.append(dict(rig=name, skin=r.skin, mode=r.mode, z=r.z_c, bh=r.y1 - r.y0 + 1, **s))
    df = pd.DataFrame(recs)
    df["skin"] = df.skin.replace({"scot_actor1hc": "actor1", "actor1_hc": "actor1"})
    df.to_csv(os.path.join(out, "luma_%s.csv" % name), index=False)
    print(name, "detections", len(df), flush=True)
    return df


def eval_dev(out, labels, zmin, zmax, frames="/data/scot_masktrack/frames"):
    idx = pd.read_csv(frames + "/index.csv")
    rgb = idx[idx.kind == "rgb"].reset_index(drop=True)
    dep = idx[idx.kind == "depth"].reset_index(drop=True)
    lab = pd.read_csv(labels)
    lab = lab[(lab.zc >= zmin) & (lab.zc < zmax)]
    fs = rgb.stamp.values
    lab["fi"] = [int(np.argmin(np.abs(fs - s))) for s in lab.stamp]
    recs = []
    for n_, (fi, L) in enumerate(lab.groupby("fi")):
        img = cv2.imread("%s/rgb/%06d.png" % (frames, rgb.idx[fi]))
        j = int(np.argmin(np.abs(dep.stamp.values - rgb.stamp[fi])))
        d = cv2.imread("%s/depth/%06d.png" % (frames, dep.idx[j]), cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000.0
        prm = ce.segment(img)
        for r in L.itertuples():
            m = ce.box_mask(prm, [float(r.bx), float(r.by), float(r.bx + r.bw), float(r.by + r.bh)])
            if m is None:
                continue
            lo, hi = r.zc - r.th / 2 - ce.DEPTH_MARGIN, r.zc + r.th / 2 + ce.DEPTH_MARGIN
            for k, mm in (("raw", m), ("cut", m & (d > ce.ZMIN) & (d < ce.ZMAX) & (d >= lo) & (d <= hi))):
                if mm.sum() < ce.MIN_MASK_PX:
                    continue
                s = stats(img, mm, "dev")
                if s:
                    recs.append(dict(rig="dev_" + k, skin="dev", z=float(r.zc), bh=float(r.bh), **s))
        if n_ % 100 == 0:
            print("dev frame", n_, flush=True)
    df = pd.DataFrame(recs)
    df.to_csv(os.path.join(out, "luma_dev.csv"), index=False)
    return df


def cell(d):
    if not len(d):
        return "n=0"
    q = d.Y.quantile([.25, .75])
    return "%.0f [%.0f-%.0f] (n=%d)" % (d.Y.median(), q.iloc[0], q.iloc[1], len(d))


def sat(d):
    return "%.2f%% / %.2f%%" % (100.0 * d.n_y255.sum() / d.n_px.sum(), 100.0 * d.n_v255.sum() / d.n_px.sum()) if len(d) else "-"


def tables(dfs, out):
    names = list(dfs)
    L = ["Person luma Y (0-255) inside the eroded FastSAM person mask: median over detections of the per-detection mean, [Q1-Q3], n. Bins by optical depth z_c.\n"]
    L.append("## Luma Y by distance\n")
    L.append("| depth | " + " | ".join(names) + " |")
    L.append("|" + "---|" * (len(names) + 1))
    for lo, hi in BINS + [(1, 4)]:
        L.append("| %d-%d m | " % (lo, hi) + " | ".join(cell(d[(d.z >= lo) & (d.z < hi)]) for d in dfs.values()) + " |")
    L.append("\n## Luma V (max channel) 1-4 m, median of per-detection mean; share of mask pixels at 255 (Y / any channel)\n")
    L.append("| set | V median | Y median pixel value | pixels at 255 (Y / V) |")
    L.append("|---|---|---|---|")
    for n, d in dfs.items():
        s = d[(d.z >= 1) & (d.z < 4)]
        L.append("| %s | %.0f | %.0f | %s |" % (n, s.V.median(), s.Ymed.median(), sat(s)))
    L.append("\n## Per skin, Y median 1-4 m (sim sets)\n")
    sims = [n for n in names if not n.startswith("dev")]
    skins = sorted(set().union(*[set(dfs[n].skin) for n in sims]))
    L.append("| skin | " + " | ".join(sims) + " |")
    L.append("|" + "---|" * (len(sims) + 1))
    for s in skins:
        L.append("| %s | " % s + " | ".join((lambda x: "-" if not len(x) else "%.0f (n=%d)" % (x.Y.median(), len(x)))(dfs[n][(dfs[n].skin == s) & (dfs[n].z >= 1) & (dfs[n].z < 4)]) for n in sims) + " |")
    open(os.path.join(out, "luma_summary.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rig", action="append", default=[])
    ap.add_argument("--out", required=True)
    ap.add_argument("--dev", action="store_true")
    ap.add_argument("--labels", default="/ref/labels_r2.csv")
    ap.add_argument("--zmin", type=float, default=1.0)
    ap.add_argument("--zmax", type=float, default=4.0)
    a = ap.parse_args()
    from fastsam import FastSAM
    ce.model = FastSAM(os.environ.get("SCOT_FASTSAM_WEIGHTS", "/home/user/FastSAM/weights/FastSAM-s.pt"))
    os.makedirs(a.out, exist_ok=True)
    dfs = {}
    if a.dev:
        p = os.path.join(a.out, "luma_dev.csv")
        dev = pd.read_csv(p) if os.path.isfile(p) else eval_dev(a.out, a.labels, a.zmin, a.zmax)
        for k in ("dev_raw", "dev_cut"):
            dfs[k] = dev[dev.rig == k]
    for x in a.rig:
        k, v = x.split("=", 1)
        p = os.path.join(a.out, "luma_%s.csv" % k)
        dfs[k] = pd.read_csv(p) if os.path.isfile(p) else eval_rig(k, v, a.out, a.zmin, a.zmax)
    tables(dfs, a.out)


if __name__ == "__main__":
    main()
