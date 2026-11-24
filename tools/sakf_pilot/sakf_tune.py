#!/usr/bin/env python
"""SAKF pilot round 2, step 1: tune FastSAM with GT-free criteria on the occlusion bag (py3.9 `scot` env).
usage: sakf_tune.py BAG DETECTIONS_CSV MATCHED_BOXES_CSV OUT_DIR
Only the boxes listed in MATCHED_BOXES_CSV (the round-1 box<->person matching; it selects which boxes are people and uses no
mask or position from FastSAM) are evaluated. Criteria: coverage = fraction of these boxes with >=1 FastSAM mask;
overlap = median IoU(selected mask, depth-slab mask), selected = max IoU with the slab (over boxes that have a mask);
runtime per ROI. No mocap position enters. Extra columns (report only): box-prompt and point-prompt selections
(FastSAM `FastSAMPrompt.box_prompt` / `point_prompt` logic re-implemented on the raw masks: box = ROI rectangle, point = slab pixel centroid).
Modes: roi = ROI at native size, letterboxed to imgsz; batch = ROI resized to imgsz x imgsz (what v1's batch call does to every ROI).
"""
import sys, os, csv, time, itertools, collections
import numpy as np, cv2, pandas as pd
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "stubs")); sys.path.append("/opt/ros/noetic/lib/python3/dist-packages")
os.environ.setdefault("TORCH_FORCE_NO_WEIGHTS_ONLY_LOAD", "1")
import rosbag, torch
FX, FY, PX, PY = 605.3289, 603.8844, 325.5772, 242.6686
bag_path, det_csv, matched_csv, out_dir = sys.argv[1:5]
os.makedirs(out_dir, exist_ok=True)
sys.path.append(os.environ.get("SCOT_FASTSAM_DIR", os.path.expanduser("~/FastSAM")))
from fastsam import FastSAM
model = FastSAM(os.path.join(os.environ.get("SCOT_FASTSAM_DIR", os.path.expanduser("~/FastSAM")), "weights", "FastSAM-s.pt"))
dev = "cuda" if torch.cuda.is_available() else "cpu"
import fastsam.prompt as fp
print("FastSAMPrompt has box_prompt/point_prompt:", hasattr(fp.FastSAMPrompt, "box_prompt"), hasattr(fp.FastSAMPrompt, "point_prompt"), flush=True)

dets = pd.read_csv(det_csv); dets["tk"] = dets.t.round(6)
mt = pd.read_csv(matched_csv); mt["tk"] = mt.t.round(6)
want = {(r.tk, int(r.det_id)) for r in mt.itertuples()}
wts = {k[0] for k in want}
dmap = {(r.tk, int(r.det_id)): r for r in dets.itertuples()}

def slab_mask(depth, d):
    h, w = depth.shape; u = np.arange(w)[None, :]; v = np.arange(h)[:, None]; z = depth
    x = (u - PX) * z / FX; y = (v - PY) * z / FY
    return (z > 0) & (z >= d.cz - d.thickness / 2) & (z <= d.cz + d.thickness / 2) & (np.abs(x - d.cx) <= d.width / 2) & (np.abs(y - d.cy) <= d.height / 2)

pend = {"d": collections.OrderedDict(), "c": collections.OrderedDict()}
items = []  # (roi_bgr, slab_roi)
def process(ts):
    dm, cm = pend["d"].pop(ts), pend["c"].pop(ts)
    depth = np.frombuffer(dm.data, dtype=np.uint16).reshape(dm.height, dm.width).astype(np.float32) * 1e-3
    col = np.frombuffer(cm.data, dtype=np.uint8).reshape(cm.height, cm.width, 3)
    bgr = col[:, :, ::-1].copy() if cm.encoding == "rgb8" else col.copy()
    for (t2, did), d in dmap.items():
        if t2 != ts or (t2, did) not in want: continue
        sl = slab_mask(depth, d); ys, xs = np.nonzero(sl)
        if len(ys) == 0: continue
        y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
        if (y1 - y0) < 10 or (x1 - x0) < 10: continue
        items.append((bgr[y0:y1, x0:x1].copy(), sl[y0:y1, x0:x1].copy()))
with rosbag.Bag(bag_path) as bag:
    for tp, m, t in bag.read_messages(topics=["/d400/aligned_depth_to_color/image_raw", "/d400/color/image_raw"]):
        ts = round(m.header.stamp.to_sec(), 6)
        if ts not in wts: continue
        k = "d" if "depth" in tp else "c"; pend[k][ts] = m
        if ts in pend["d"] and ts in pend["c"]: process(ts)
        for kk in pend:
            while len(pend[kk]) > 8: pend[kk].popitem(last=False)
print("ROIs", len(items), "of", len(want), "matched boxes", flush=True)

def infer(roi, size, mode, conf, iou):
    src = cv2.resize(roi, (size, size)) if mode == "batch" else roi
    res = model(src, device=dev, retina_masks=True, conf=conf, iou=iou, imgsz=size, verbose=False)
    r = None if res is None or len(res) == 0 else res[0]
    return None if (r is None or r.masks is None) else r.masks.data.cpu().numpy().astype(np.uint8)

def iou_(a, b):
    u = (a | b).sum(); return (a & b).sum() / u if u else 0.0

for _ in range(3): infer(items[0][0], 160, "roi", 0.25, 0.8)  # warm-up
rows = []
grid = list(itertools.product([64, 160, 320, 640], [0.35, 0.25, 0.10], [0.8, 0.7], ["roi", "batch"]))
for (size, conf, iou, mode) in grid:
    n = nm = npt = 0; ov = []; ovb = []; ovp = []; tt = 0.0; nmask = []
    for roi, sl in items:
        h, w = sl.shape
        torch.cuda.synchronize(); t0 = time.time(); ms = infer(roi, size, mode, conf, iou); torch.cuda.synchronize(); tt += time.time() - t0
        n += 1
        if ms is None or len(ms) == 0: continue
        nm += 1; nmask.append(len(ms))
        mk = [cv2.resize(m, (w, h), interpolation=cv2.INTER_NEAREST).astype(bool) for m in ms]
        ov.append(max(iou_(m, sl) for m in mk))
        box = np.ones((h, w), bool)                          # box prompt: mask with max IoU against the ROI rectangle
        ovb.append(iou_(mk[int(np.argmax([iou_(m, box) for m in mk]))], sl))
        ys, xs = np.nonzero(sl); cy, cx = int(ys.mean()), int(xs.mean())  # point prompt: union of masks containing the slab centroid
        hit = [m for m in mk if m[cy, cx]]
        if hit: npt += 1; ovp.append(iou_(np.any(hit, 0), sl))
    rows.append(dict(imgsz=size, conf=conf, iou=iou, mode=mode, n=n, coverage=nm / n, overlap_med=float(np.median(ov)) if ov else np.nan,
                     overlap_q25=float(np.percentile(ov, 25)) if ov else np.nan, overlap_q75=float(np.percentile(ov, 75)) if ov else np.nan,
                     masks_per_roi=float(np.mean(nmask)) if nmask else np.nan, ms_per_roi=1e3 * tt / n,
                     boxprompt_overlap_med=float(np.median(ovb)) if ovb else np.nan, pointprompt_cov=npt / n, pointprompt_overlap_med=float(np.median(ovp)) if ovp else np.nan))
    print(rows[-1], flush=True)
    pd.DataFrame(rows).to_csv(os.path.join(out_dir, "tune_grid.csv"), index=False)
print("TUNE_DONE", flush=True)
