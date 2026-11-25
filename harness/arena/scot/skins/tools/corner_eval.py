#!/usr/bin/env python3
"""corner_eval.py: corner test of the high-contrast skins (spec .planning/2026-11-25-hc-skins/spec.md test 2 + 3). Runs in the scot:noetic image (FastSAM, cv2, pandas, GPU).
Method = .planning/2026-11-23-arena-difficulty/sim_texture_check/corners.py with the CURRENT front-end constants (masktrack_node.py, fx-scaled): FastSAM-s conf 0.35 / iou 0.8 / imgsz 640,
mask = box-prompt instance (box = depth silhouette of the walker), valid >= 500 px, erosion kernel 5x5 x erode_it, Shi-Tomasi quality 0.001, blockSize 5, maxCorners 45, minDistance from fx:
  sim  (fx 337.2): scale 0.557 -> erode_it 1, minDistance 3
  dev  (fx 605.3): scale 1.0   -> erode_it 2, minDistance 6   (dev bag multi_3_occlusion, labelled detections labels_r2.csv; reported with the depth cut of the node and raw)
usage: corner_eval.py --rig NAME=DIR [--rig NAME=DIR ...] --out DIR [--dev] [--labels labels_r2.csv] [--examples SKIN,SKIN,...]
Writes <out>/corners_<name>.csv (one row per detection), summary.md (tables), examples_hc.png."""
import argparse
import os
import sys
import time

import cv2
import numpy as np
import pandas as pd
import torch

sys.path.append(os.environ.get("SCOT_FASTSAM_DIR", "/home/user/FastSAM"))
_tl = torch.load
torch.load = lambda *a, **k: _tl(*a, **{**k, "weights_only": k.get("weights_only", False)})
from fastsam import FastSAM, FastSAMPrompt  # noqa: E402

SAM_CONF, SAM_IOU, SAM_IMGSZ = 0.35, 0.8, 640
MIN_MASK_PX, DEPTH_MARGIN, ZMIN, ZMAX = 500, 0.3, 0.2, 6.0
ERODE_K, N_TARGET, QUALITY = 5, 45, 0.001
CONST = {"sim": dict(erode_it=1, min_dist=3), "dev": dict(erode_it=2, min_dist=6)}
BINS = [(1, 2), (2, 3), (3, 4), (4, 5), (5, 7)]
model = None


INTERIOR_EXTRA = {"sim": 4, "dev": 7}   # extra erosion iterations for the interior count: 10 px (sim) / 18 px (dev, fx-scaled 4 * 605/337) inside the silhouette


def corners(gray, mask, kind, maxc=N_TARGET, interior=False):
    c = CONST[kind]
    er = cv2.erode(mask.astype(np.uint8), np.ones((ERODE_K, ERODE_K), np.uint8), iterations=c["erode_it"] + (INTERIOR_EXTRA[kind] if interior else 0))
    cn = cv2.goodFeaturesToTrack(gray, maxCorners=maxc, qualityLevel=QUALITY, minDistance=c["min_dist"], mask=er, blockSize=5)
    return (0 if cn is None else len(cn)), er, (np.zeros((0, 2)) if cn is None else cn.reshape(-1, 2))


def segment(img):
    res = model(img, device="cuda", retina_masks=True, conf=SAM_CONF, iou=SAM_IOU, imgsz=SAM_IMGSZ, verbose=False)
    ok = res[0].masks is not None
    prm = FastSAMPrompt(img[:, :, ::-1].copy(), res, device="cuda") if ok else None
    return prm


def box_mask(prm, bb):
    if prm is None:
        return None
    am = prm.box_prompt(bbox=list(bb))
    return np.asarray(am[0]).astype(bool) if len(am) else None


def eval_rig(name, rigdir, out):
    fr = pd.read_csv(os.path.join(rigdir, "frames.csv"))
    recs = []
    t0 = time.time()
    for fn, L in fr.groupby("frame"):
        img = cv2.imread(os.path.join(rigdir, "frames", fn))
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        prm = segment(img)
        for r in L.itertuples():
            m = box_mask(prm, [float(r.x0), float(r.y0), float(r.x1 + 1), float(r.y1 + 1)])
            rec = dict(rig=name, frame=fn, walk=r.walk, mode=r.mode, skin=r.skin, z=r.z_c, bh=r.y1 - r.y0 + 1, bw=r.x1 - r.x0 + 1, x0=r.x0, y0=r.y0, x1=r.x1, y1=r.y1, area=0, n=np.nan, nunc=np.nan)
            if m is not None:
                rec["area"] = int(m.sum())
                if rec["area"] >= MIN_MASK_PX:
                    rec["n"] = corners(gray, m, "sim")[0]
                    rec["nunc"] = corners(gray, m, "sim", maxc=0)[0]
                    rec["nint"] = corners(gray, m, "sim", maxc=0, interior=True)[0]
            recs.append(rec)
    df = pd.DataFrame(recs)
    df.to_csv(os.path.join(out, "corners_%s.csv" % name), index=False)
    print(name, "detections", len(df), "valid mask", int(df.n.notna().sum()), "t=%.0fs" % (time.time() - t0), flush=True)
    return df


def eval_dev(out, labels, frames="/data/scot_masktrack/frames"):
    idx = pd.read_csv(frames + "/index.csv")
    rgb = idx[idx.kind == "rgb"].reset_index(drop=True)
    dep = idx[idx.kind == "depth"].reset_index(drop=True)
    lab = pd.read_csv(labels)
    fs = rgb.stamp.values
    lab["fi"] = [int(np.argmin(np.abs(fs - s))) for s in lab.stamp]
    recs = []
    t0 = time.time()
    for n_, (fi, L) in enumerate(lab.groupby("fi")):
        img = cv2.imread("%s/rgb/%06d.png" % (frames, rgb.idx[fi]))
        j = int(np.argmin(np.abs(dep.stamp.values - rgb.stamp[fi])))
        d = cv2.imread("%s/depth/%06d.png" % (frames, dep.idx[j]), cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000.0
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        prm = segment(img)
        for r in L.itertuples():
            m = box_mask(prm, [float(r.bx), float(r.by), float(r.bx + r.bw), float(r.by + r.bh)])
            rec = dict(rig="dev", frame=fi, skin="dev", z=float(r.zc), bh=float(r.bh), bw=float(r.bw), x0=r.bx, y0=r.by, x1=r.bx + r.bw, y1=r.by + r.bh)
            if m is not None:
                lo, hi = r.zc - r.th / 2 - DEPTH_MARGIN, r.zc + r.th / 2 + DEPTH_MARGIN
                for k, mm in (("raw", m), ("cut", m & (d > ZMIN) & (d < ZMAX) & (d >= lo) & (d <= hi))):
                    a = int(mm.sum())
                    rec["area_" + k] = a
                    if a >= MIN_MASK_PX:
                        rec["n_" + k] = corners(gray, mm, "dev")[0]
                        rec["nunc_" + k] = corners(gray, mm, "dev", maxc=0)[0]
                        rec["nint_" + k] = corners(gray, mm, "dev", maxc=0, interior=True)[0]
            recs.append(rec)
        if n_ % 100 == 0:
            print("dev frame", n_, "t=%.0fs" % (time.time() - t0), flush=True)
    df = pd.DataFrame(recs)
    df.to_csv(os.path.join(out, "corners_dev.csv"), index=False)
    return df


def cell(s):
    s = s.dropna()
    return "n=0" if not len(s) else "%d / %.0f / %.0f%%" % (len(s), s.median(), 100.0 * (s >= 10).mean())


def tables(dfs, dev, out):
    L = []
    names = list(dfs)
    skins = sorted(set().union(*[set(d.skin) for d in dfs.values()]))
    L.append("Cell = detections with a valid mask (>= 500 px) / median corner count (cap 45) / share with >= 10 corners. Bins by optical depth of the walker (z_c). Sim constants erode 1, minDistance 3, quality 0.001.\n")
    L.append("## All skins pooled, by distance\n")
    hdr = "| depth | " + " | ".join(names) + (" | dev raw mask | dev node mask (depth cut) |" if dev is not None else " |")
    L.append(hdr)
    L.append("|" + "---|" * (hdr.count("|") - 1))
    for lo, hi in BINS:
        row = [cell(d[(d.z >= lo) & (d.z < hi + (1e-6 if hi == 7 else 0))].n) for d in dfs.values()]
        if dev is not None:
            sub = dev[(dev.z >= lo) & (dev.z < hi)]
            row += [cell(sub.n_raw) if "n_raw" in sub else "n=0", cell(sub.n_cut) if "n_cut" in sub else "n=0"]
        L.append("| %d-%d m | " % (lo, hi) + " | ".join(row) + " |")
    row = [cell(d.n) for d in dfs.values()]
    if dev is not None:
        row += [cell(dev.n_raw), cell(dev.n_cut)]
    L.append("| all | " + " | ".join(row) + " |")
    L.append("\n## Uncapped corner count (median) and interior-only count (median, corners >= 10 px / dev 18 px inside the silhouette), by distance\n")
    hdr = "| depth | " + " | ".join("%s all / interior" % n for n in names) + (" | dev raw all / interior | dev cut all / interior |" if dev is not None else " |")
    L.append(hdr)
    L.append("|" + "---|" * (hdr.count("|") - 1))
    f = lambda s: "-" if not len(s.dropna()) else "%.0f" % s.median()
    for lo, hi in BINS + [(0, 99)]:
        sel = lambda d: d[(d.z >= lo) & (d.z < (hi + 1e-6 if hi == 7 else hi))]
        row = ["%s / %s" % (f(sel(d).nunc), f(sel(d).nint)) for d in dfs.values()]
        if dev is not None:
            row += ["%s / %s" % (f(sel(dev)["nunc_" + k]), f(sel(dev)["nint_" + k])) for k in ("raw", "cut")]
        L.append("| %s | " % ("all" if hi == 99 else "%d-%d m" % (lo, hi)) + " | ".join(row) + " |")
    L.append("\nShare of detections with >= 10 interior corners:\n")
    L.append("| depth | " + " | ".join(names) + (" | dev raw | dev cut |" if dev is not None else " |"))
    L.append("|" + "---|" * (len(names) + 1 + (2 if dev is not None else 0)))
    g = lambda s: "-" if not len(s.dropna()) else "%.0f%% (n=%d)" % (100 * (s.dropna() >= 10).mean(), len(s.dropna()))
    for lo, hi in BINS + [(0, 99)]:
        sel = lambda d: d[(d.z >= lo) & (d.z < (hi + 1e-6 if hi == 7 else hi))]
        row = [g(sel(d).nint) for d in dfs.values()]
        if dev is not None:
            row += [g(sel(dev)["nint_" + k]) for k in ("raw", "cut")]
        L.append("| %s | " % ("all" if hi == 99 else "%d-%d m" % (lo, hi)) + " | ".join(row) + " |")
    L.append("\n## Per skin: median interior corner count by distance\n")
    for name, d in dfs.items():
        L.append("### %s\n" % name)
        L.append("| skin | " + " | ".join("%d-%d m" % b for b in BINS) + " |")
        L.append("|" + "---|" * (len(BINS) + 1))
        for s in skins:
            ds = d[d.skin == s]
            L.append("| %s | " % s + " | ".join(f(ds[(ds.z >= lo) & (ds.z < (hi + 1e-6 if hi == 7 else hi))].nint) for lo, hi in BINS) + " |")
        L.append("")
    L.append("\n## Per skin and distance (median corners / share >= 10, n)\n")
    for name, d in dfs.items():
        L.append("### %s\n" % name)
        L.append("| skin | " + " | ".join("%d-%d m" % b for b in BINS) + " | all |")
        L.append("|" + "---|" * (len(BINS) + 2))
        for s in skins:
            ds = d[d.skin == s]
            cells = []
            for lo, hi in BINS:
                x = ds[(ds.z >= lo) & (ds.z < hi + (1e-6 if hi == 7 else 0))].n.dropna()
                cells.append("-" if not len(x) else "%.0f / %.0f%% (%d)" % (x.median(), 100 * (x >= 10).mean(), len(x)))
            x = ds.n.dropna()
            L.append("| %s | " % s + " | ".join(cells) + " | %s |" % ("-" if not len(x) else "%.0f / %.0f%% (%d)" % (x.median(), 100 * (x >= 10).mean(), len(x))))
        L.append("")
    L.append("## Matched pixel height (box height >= 250 px)\n")
    L.append("| set | n | median corners (cap 45) | median uncapped | median interior (uncapped) | share >= 10 |")
    L.append("|---|---|---|---|---|---|")
    for name, d in dfs.items():
        x = d[d.bh >= 250]
        v = x.dropna(subset=["n"])
        L.append("| sim %s | %d | %.1f | %.1f | %.1f | %.0f%% |" % (name, len(v), v.n.median(), v.nunc.median(), v.nint.median(), 100 * (v.n >= 10).mean()) if len(v) else "| sim %s | 0 | - | - | - |" % name)
    if dev is not None:
        for k in ("raw", "cut"):
            x = dev[dev.bh >= 250].dropna(subset=["n_" + k])
            L.append("| dev %s | %d | %.1f | %.1f | %.1f | %.0f%% |" % (k, len(x), x["n_" + k].median(), x["nunc_" + k].median(), x["nint_" + k].median(), 100 * (x["n_" + k] >= 10).mean()))
    L.append("\n## Per skin, matched pixel height >= 250 px (median corners / share >= 10, n)\n")
    L.append("| skin | " + " | ".join(names) + " |")
    L.append("|" + "---|" * (len(names) + 1))
    for s in skins:
        L.append("| %s | " % s + " | ".join((lambda x: "-" if not len(x) else "%.0f / %.0f%% (%d)" % (x.median(), 100 * (x >= 10).mean(), len(x)))(d[(d.skin == s) & (d.bh >= 250)].n.dropna()) for d in dfs.values()) + " |")
    open(os.path.join(out, "summary.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))


def crop_tile(rigdir, r, label, W=200, H=250):
    img = cv2.imread(os.path.join(rigdir, "frames", r.frame))
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    prm = segment(img)
    m = box_mask(prm, [float(r.x0), float(r.y0), float(r.x1 + 1), float(r.y1 + 1)])
    canvas = np.full((H + 20, W, 3), 255, np.uint8)
    x0, y0 = max(int(r.x0) - 8, 0), max(int(r.y0) - 8, 0)
    x1, y1 = min(int(r.x1) + 8, 640), min(int(r.y1) + 8, 480)
    s = min(H / (y1 - y0), W / (x1 - x0))
    crop = cv2.resize(img[y0:y1, x0:x1], None, fx=s, fy=s, interpolation=cv2.INTER_NEAREST)
    n = -1
    if m is not None and m.sum() >= MIN_MASK_PX:
        n, er, cn = corners(gray, m, "sim")
        for mm, c_ in ((m, (255, 120, 0)), (er, (0, 220, 0))):
            cs, _ = cv2.findContours(cv2.resize(mm.astype(np.uint8)[y0:y1, x0:x1], None, fx=s, fy=s, interpolation=cv2.INTER_NEAREST), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            cv2.drawContours(crop, cs, -1, c_, 1)
        for p in cn:
            cv2.circle(crop, (int((p[0] - x0) * s), int((p[1] - y0) * s)), 3, (0, 0, 255), -1)
    canvas[20:20 + crop.shape[0], :crop.shape[1]] = crop[:H]
    cv2.putText(canvas, "%s z=%.1fm n=%d" % (label, r.z, n), (2, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1, cv2.LINE_AA)
    return canvas


def pick(d, skin, lo, hi, mode):
    s = d[(d.skin == skin) & (d.z >= lo) & (d.z < hi) & d.n.notna() & (d["mode"] == mode) & (d.x0 > 1) & (d.x1 < 638)]
    if not len(s):
        return None
    return s.iloc[(s.n - s.n.median()).abs().argsort().iloc[0]]


def examples(rigs, dfs, skins, out, fname="examples_hc.png"):
    """one row per skin; near (1.5-2.5 m) tiles of every rig, then far (5-7 m) tiles of every rig, in the order of --rig"""
    rows = []
    for sk in skins:
        tiles = []
        for lo, hi in ((1.5, 2.5), (5.0, 7.0)):
            for name, d in dfs.items():
                r = pick(d, sk, lo, hi, "approach")
                tiles.append(crop_tile(rigs[name], r, "%s %s" % (name, sk[:14])) if r is not None else np.full((270, 200, 3), 255, np.uint8))
        rows.append(np.hstack(tiles))
    cv2.imwrite(os.path.join(out, fname), np.vstack(rows))


def main():
    global model
    ap = argparse.ArgumentParser()
    ap.add_argument("--rig", action="append", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--dev", action="store_true")
    ap.add_argument("--labels", default="/ref/labels_r2.csv")
    ap.add_argument("--fig", default="examples_hc.png")
    ap.add_argument("--examples", default="man_blue,hunav_elegant_man,luca_doctor,man_green")
    a = ap.parse_args()
    model = FastSAM(os.environ.get("SCOT_FASTSAM_WEIGHTS", "/home/user/FastSAM/weights/FastSAM-s.pt"))
    os.makedirs(a.out, exist_ok=True)
    rigs = dict(x.split("=", 1) for x in a.rig)
    dfs = {}
    for k, v in rigs.items():
        p = os.path.join(a.out, "corners_%s.csv" % k)
        dfs[k] = pd.read_csv(p) if os.path.isfile(p) else eval_rig(k, v, a.out)
    dev = None
    if a.dev:
        p = os.path.join(a.out, "corners_dev.csv")
        dev = pd.read_csv(p) if os.path.isfile(p) else eval_dev(a.out, a.labels)
    # actor1 (old) and actor1hc (new) are the same pool slot: report them under one name
    for d in dfs.values():
        d["skin"] = d.skin.replace({"scot_actor1hc": "actor1", "actor1_hc": "actor1"})
    tables(dfs, dev, a.out)
    examples(rigs, dfs, [s for s in a.examples.split(",") if s], a.out, a.fig)


if __name__ == "__main__":
    main()
