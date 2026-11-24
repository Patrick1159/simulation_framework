#!/usr/bin/env python
"""SAKF pilot, stage 2 (runs in the py3.9 `scot` env of scot:noetic, ROS python on the path via run_pilot.sh).

For each detection of sakf_detect (U-depth box) rebuild exactly what v1's para_samnode feeds FastSAM:
  slab mask = DOA/umap umapProcess::extractRGBPointsInBox (depth in box.z +- z_width/2, |x-cx|<=w/2, |y-cy|<=h/2),
  ROI = tight bbox of the slab mask on the colour image, FOREGROUND_ONLY=False (no background removal),
  FastSAM-s, conf 0.35, iou 0.8, imgsz 64, retina_masks; batch mode (every ROI resized to 64x64) when a frame has >1 ROI,
  single mode (ROI at native size) when it has exactly one.
v1 uses the FastSAM masks only to crop CLIP features and never reduces them to a position, so the reduction here is the
one the pilot spec prescribes: the FastSAM mask with the highest IoU against the slab mask is picked, its pixels with
valid depth are back-projected and the per-axis MEDIAN (x,y,z) is the mask centroid (optical frame).
Also dumps /camera/current_pose and /human_pose_* to poses.csv (header stamp + bag receipt time).
"""
import sys, os, csv, time, collections
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "stubs"))
sys.path.append("/opt/ros/noetic/lib/python3/dist-packages")
os.environ.setdefault("TORCH_FORCE_NO_WEIGHTS_ONLY_LOAD", "1")  # torch>=2.6 vs the FastSAM-s.pt pickle (trusted official weights)
import rosbag, torch

FX, FY, PX, PY = 605.3289, 603.8844, 325.5772, 242.6686
SAM_CONF = float(os.environ.get("SAM_CONF", 0.35)); SAM_IOU = float(os.environ.get("SAM_IOU", 0.8)); SAM_SIZE = int(os.environ.get("SAM_SIZE", 64))
SAM_MODE = os.environ.get("SAM_MODE", "v1")   # v1 = round-1 behaviour; batch = every ROI resized to SAM_SIZE^2 (batched call if >1); roi = per-ROI native size, letterbox to SAM_SIZE
MEAS_NAME = os.environ.get("MEAS_NAME", "meas.csv"); WRITE_POSES = os.environ.get("WRITE_POSES", "1") == "1"
MIN_ROI = 10
bag_path, det_csv, out_dir = sys.argv[1:4]
stride = int(sys.argv[4]) if len(sys.argv) > 4 else 1
os.makedirs(out_dir, exist_ok=True)
sys.path.append(os.environ.get("SCOT_FASTSAM_DIR", os.path.expanduser("~/FastSAM")))
from fastsam import FastSAM
weights = os.path.join(os.environ.get("SCOT_FASTSAM_DIR", os.path.expanduser("~/FastSAM")), "weights", "FastSAM-s.pt")
model = FastSAM(weights)
dev = "cuda" if torch.cuda.is_available() else "cpu"
print("FastSAM", weights, dev, "conf", SAM_CONF, "iou", SAM_IOU, "imgsz", SAM_SIZE, "mode", SAM_MODE, flush=True)

dets = collections.defaultdict(list)
with open(det_csv) as f:
    for r in csv.DictReader(f):
        dets[round(float(r["t"]), 6)].append({k: float(v) for k, v in r.items()})
stamps = sorted(dets)
use = set(stamps[::stride])

def slab_mask(depth, d):
    h, w = depth.shape
    u = np.arange(w)[None, :]; v = np.arange(h)[:, None]
    z = depth
    x = (u - PX) * z / FX; y = (v - PY) * z / FY
    ok = (z > 0) & (z >= d["cz"] - d["thickness"] / 2) & (z <= d["cz"] + d["thickness"] / 2) & \
         (np.abs(x - d["cx"]) <= d["width"] / 2) & (np.abs(y - d["cy"]) <= d["height"] / 2)
    return ok

def _one(roi):
    res = model(roi, device=dev, retina_masks=True, conf=SAM_CONF, iou=SAM_IOU, imgsz=SAM_SIZE, verbose=False)
    r = None if res is None or len(res) == 0 else res[0]
    return None if (r is None or r.masks is None) else r.masks.data.cpu().numpy().astype(np.uint8)

def run_sam(rois):
    if SAM_MODE == "roi":
        return [_one(r) for r in rois]
    if SAM_MODE == "batch":
        if len(rois) > 1:
            res = model(source=[cv2.resize(r, (SAM_SIZE, SAM_SIZE)) for r in rois], device=dev, retina_masks=True,
                        conf=SAM_CONF, iou=SAM_IOU, imgsz=SAM_SIZE, verbose=False)
            if res is not None and len(res) == len(rois):
                return [None if (r is None or r.masks is None) else r.masks.data.cpu().numpy().astype(np.uint8) for r in res]
        return [_one(cv2.resize(r, (SAM_SIZE, SAM_SIZE))) for r in rois]
    return run_sam_v1(rois)

def run_sam_v1(rois):
    """v1 model_manager: batch (all ROIs resized to 64x64) when >1 ROI; if the batch call returns nothing, v1 falls back to
    sequential single-ROI calls (run_fastsam). One ROI -> single call at native size."""
    if len(rois) > 1:
        res = model(source=[cv2.resize(r, (SAM_SIZE, SAM_SIZE)) for r in rois], device=dev, retina_masks=True,
                    conf=SAM_CONF, iou=SAM_IOU, imgsz=SAM_SIZE, verbose=False)
        if res is not None and len(res) == len(rois):
            return [None if (r is None or r.masks is None) else r.masks.data.cpu().numpy().astype(np.uint8) for r in res]
    return [_one(r) for r in rois]

fm = open(os.path.join(out_dir, MEAS_NAME), "w", newline=""); mw = csv.writer(fm)
mw.writerow(["t", "det_id", "cx", "cy", "cz", "mx", "my", "mz", "n_mask_px", "mw", "iou", "n_sam_masks", "status"])
fp = open(os.path.join(out_dir, "poses.csv"), "w", newline=""); pw = csv.writer(fp)
pw.writerow(["name", "t_hdr", "t_bag", "x", "y", "z", "qx", "qy", "qz", "qw"])
pend = {"d": collections.OrderedDict(), "c": collections.OrderedDict()}
topics = ["/d400/aligned_depth_to_color/image_raw", "/d400/color/image_raw", "/camera/current_pose",
          "/human_pose_1", "/human_pose_2", "/human_pose_3"]
nproc = nsam = 0; t_sam = 0.0; enc_seen = None
def process(ts):
    global nproc, nsam, t_sam
    dm, cm = pend["d"].pop(ts), pend["c"].pop(ts)
    depth = np.frombuffer(dm.data, dtype=np.uint16).reshape(dm.height, dm.width).astype(np.float32) * 1e-3
    col = np.frombuffer(cm.data, dtype=np.uint8).reshape(cm.height, cm.width, 3)
    bgr = col[:, :, ::-1].copy() if cm.encoding == "rgb8" else col.copy()
    items = []
    for d in dets[ts]:
        sl = slab_mask(depth, d)
        ys, xs = np.nonzero(sl)
        if len(ys) == 0:
            items.append((d, None, sl, "empty_slab")); continue
        y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
        if (y1 - y0) < MIN_ROI or (x1 - x0) < MIN_ROI:
            items.append((d, None, sl, "small_roi")); continue
        items.append((d, (y0, y1, x0, x1), sl, "ok"))
    rois = [bgr[b[0]:b[1], b[2]:b[3]] for (_, b, _, s) in items if b is not None]
    t0 = time.time()
    sam = run_sam(rois) if rois else []
    t_sam += time.time() - t0; nsam += len(rois)
    k = 0
    for (d, b, sl, status) in items:
        mx = my = mz = mwid = np.nan; npx = 0; best = np.nan; nm = 0
        if b is not None:
            masks = sam[k]; k += 1
            if masks is None or len(masks) == 0:
                status = "no_sam_mask"
            else:
                nm = len(masks); y0, y1, x0, x1 = b
                slab_roi = sl[y0:y1, x0:x1]
                best_i, best_iou, best_m = -1, -1.0, None
                for i in range(nm):
                    mk = cv2.resize(masks[i], (x1 - x0, y1 - y0), interpolation=cv2.INTER_NEAREST).astype(bool)
                    inter = (mk & slab_roi).sum(); uni = (mk | slab_roi).sum()
                    iou = inter / uni if uni else 0.0
                    if iou > best_iou: best_i, best_iou, best_m = i, iou, mk
                best = best_iou
                full = np.zeros(depth.shape, bool); full[y0:y1, x0:x1] = best_m
                z = depth[full]; vv, uu = np.nonzero(full)
                ok = z > 0
                if ok.sum() < 20:
                    status = "few_depth_px"
                else:
                    z = z[ok]; uu = uu[ok]; vv = vv[ok]
                    mx = float(np.median((uu - PX) * z / FX)); my = float(np.median((vv - PY) * z / FY)); mz = float(np.median(z))
                    npx = int(ok.sum())
                    xs_ = (uu - PX) * z / FX; mwid = float(np.percentile(xs_, 98) - np.percentile(xs_, 2))
        mw.writerow(["%.6f" % ts, int(d["det_id"]), d["cx"], d["cy"], d["cz"], mx, my, mz, npx, mwid, best, nm, status])
    nproc += 1
    if nproc % 100 == 0: print("frames", nproc, "rois", nsam, "sam s/roi %.4f" % (t_sam / max(nsam, 1)), flush=True)

with rosbag.Bag(bag_path) as bag:
    for tp, m, t in bag.read_messages(topics=topics):
        if tp.endswith("image_raw") and "depth" in tp or tp.endswith("color/image_raw"):
            k = "d" if "depth" in tp else "c"
            ts = round(m.header.stamp.to_sec(), 6)
            if ts not in use: continue
            if k == "c": enc_seen = m.encoding
            pend[k][ts] = m
            if ts in pend["d"] and ts in pend["c"]: process(ts)
            for kk in pend:
                while len(pend[kk]) > 8: pend[kk].popitem(last=False)
        elif WRITE_POSES:
            p = m.pose
            pw.writerow([tp, "%.6f" % m.header.stamp.to_sec(), "%.6f" % t.to_sec(), p.position.x, p.position.y, p.position.z,
                         p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
fm.close(); fp.close()
print("done frames", nproc, "of", len(use), "colour enc", enc_seen, "rois", nsam, flush=True)
