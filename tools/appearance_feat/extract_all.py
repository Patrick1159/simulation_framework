#!/usr/bin/env python
"""Appearance-feature study, stage 1 (inside scot:noetic, py3.9 `scot` env; needs rosbag, torch, clip).
usage: extract_all.py BAG DET_CSV MATCHES_CSV OUT_NPZ MODELS_DIR DINOV2_REPO
1. For each matched (t, det_id) (matches.csv from make_matches.py) rebuild the crop exactly like sakf_masks.py / v1
   (slab mask from the U-box, tight bbox on the colour image, no background removal) -> BGR crop.
2. Frozen backbones on that crop, L2-normalised: clip (v1 pipeline: halve crop, ViT-B/32 preprocess), dino (DINOv2 ViT-S/14 CLS),
   resnet (torchvision ResNet-50 IMAGENET1K_V1 GAP), osnet (torchreid osnet_x1_0 MSMT17, 256x128), plus controls dino_full /
   resnet_full (whole crop resized to the ReID shape, no centre crop).
Writes OUT_NPZ with t, det_id, person, peak, mask_iou, feats_<name>, and a crops montage jpg next to it.
"""
import sys, os, collections
import numpy as np, pandas as pd, cv2
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "stubs")); sys.path.insert(0, HERE)
sys.path.append("/opt/ros/noetic/lib/python3/dist-packages")
import rosbag, torch, torchvision, PIL.Image as Image
import torchvision.transforms as T
bag_path, det_csv, match_csv, out_npz, models_dir, dino_repo = sys.argv[1:7]
FX, FY, PX, PY = 605.3289, 603.8844, 325.5772, 242.6686
dev = "cuda" if torch.cuda.is_available() else "cpu"

dets = pd.read_csv(det_csv); dets["tk"] = dets.t.round(6)
mt = pd.read_csv(match_csv); mt["tk"] = mt.t.round(6)
want = collections.defaultdict(list)
for r in mt.itertuples(): want[r.tk].append(r)
dkey = {(round(r.t, 6), int(r.det_id)): r for r in dets.itertuples()}

def slab_mask(depth, d):
    h, w = depth.shape
    u = np.arange(w)[None, :]; v = np.arange(h)[:, None]
    z = depth; x = (u - PX) * z / FX; y = (v - PY) * z / FY
    return (z > 0) & (z >= d.cz - d.thickness / 2) & (z <= d.cz + d.thickness / 2) & (np.abs(x - d.cx) <= d.width / 2) & (np.abs(y - d.cy) <= d.height / 2)

crops, meta = [], []
pend = {"d": collections.OrderedDict(), "c": collections.OrderedDict()}
def process(ts):
    dm, cm = pend["d"].pop(ts), pend["c"].pop(ts)
    depth = np.frombuffer(dm.data, dtype=np.uint16).reshape(dm.height, dm.width).astype(np.float32) * 1e-3
    col = np.frombuffer(cm.data, dtype=np.uint8).reshape(cm.height, cm.width, 3)
    bgr = col[:, :, ::-1].copy() if cm.encoding == "rgb8" else col.copy()
    for r in want[ts]:
        sl = slab_mask(depth, dkey[(ts, int(r.det_id))]); ys, xs = np.nonzero(sl)
        if len(ys) == 0: continue
        y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
        if (y1 - y0) < 10 or (x1 - x0) < 10: continue
        crops.append(bgr[y0:y1, x0:x1].copy()); meta.append((r.t, r.det_id, r.person, r.peak, r.mask_iou))
with rosbag.Bag(bag_path) as bag:
    for tp, m, t in bag.read_messages(topics=["/d400/aligned_depth_to_color/image_raw", "/d400/color/image_raw"]):
        k = "d" if "depth" in tp else "c"; ts = round(m.header.stamp.to_sec(), 6)
        if ts not in want: continue
        pend[k][ts] = m
        if ts in pend["d"] and ts in pend["c"]: process(ts)
        for kk in pend:
            while len(pend[kk]) > 8: pend[kk].popitem(last=False)
print("crops", len(crops), "of matches", len(mt), flush=True)
meta = np.array(meta, dtype=np.float64)
order = np.argsort(meta[:, 0], kind="stable"); crops = [crops[i] for i in order]; meta = meta[order]
out = dict(t=meta[:, 0], det_id=meta[:, 1].astype(int), person=meta[:, 2].astype(int), peak=meta[:, 3], mask_iou=meta[:, 4],
           hw=np.array([c.shape[:2] for c in crops]))

# montage of crops for visual purity check (every n-th, per person)
def montage(path, n_per=12):
    rows = []
    for p in sorted(set(out["person"])):
        idx = np.where(out["person"] == p)[0]; idx = idx[np.linspace(0, len(idx) - 1, min(n_per, len(idx))).astype(int)]
        rows.append(np.hstack([cv2.copyMakeBorder(cv2.resize(crops[i], (80, 160)), 0, 0, 0, 4, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for i in idx]))
    w = max(r.shape[1] for r in rows)
    cv2.imwrite(path, np.vstack([cv2.copyMakeBorder(r, 0, 4, 0, w - r.shape[1], cv2.BORDER_CONSTANT, value=(0, 0, 0)) for r in rows]))
montage(out_npz.replace(".npz", "_montage.jpg"))

IM = dict(mean=[0.485, 0.456, 0.406], std=[0.229, 0.224, 0.225])
def pil(c): return Image.fromarray(cv2.cvtColor(c, cv2.COLOR_BGR2RGB))
def run(model, tf, imgs, bs=64, fn=None):
    fs = []
    with torch.no_grad():
        for i in range(0, len(imgs), bs):
            x = torch.stack([tf(im) for im in imgs[i:i + bs]]).to(dev)
            f = fn(model, x) if fn else model(x)
            f = f.float(); f = f / f.norm(dim=-1, keepdim=True); fs.append(f.cpu().numpy())
    return np.concatenate(fs)
def std_tf(size=224, resize=256): return T.Compose([T.Resize(resize, interpolation=T.InterpolationMode.BICUBIC), T.CenterCrop(size), T.ToTensor(), T.Normalize(**IM)])
def full_tf(h, w): return T.Compose([T.Resize((h, w), interpolation=T.InterpolationMode.BICUBIC), T.ToTensor(), T.Normalize(**IM)])

# --- CLIP, v1 pipeline (model_manager.extract_clip_features_batch: halve each dim, clip_preprocess, encode_image, L2)
import clip
cm, cpre = clip.load("ViT-B/32", device=dev)
halved = [cv2.resize(c, (c.shape[1] // 2, c.shape[0] // 2)) for c in crops]
out["feats_clip"] = run(cm, lambda im: cpre(im), [pil(c) for c in halved], fn=lambda m, x: m.encode_image(x))
del cm; torch.cuda.empty_cache(); print("clip", flush=True)
# --- DINOv2 ViT-S/14, CLS token (local hub repo, weights from dl.fbaipublicfiles.com)
dm = torch.hub.load(dino_repo, "dinov2_vits14", source="local", pretrained=False)
dm.load_state_dict(torch.load(os.path.join(models_dir, "dinov2_vits14_pretrain.pth"), map_location="cpu")); dm = dm.to(dev).eval()
imgs = [pil(c) for c in crops]
out["feats_dino"] = run(dm, std_tf(), imgs)
out["feats_dino_full"] = run(dm, full_tf(252, 126), imgs)
del dm; torch.cuda.empty_cache(); print("dino", flush=True)
# --- ResNet-50 ImageNet, global average pool
rn = torchvision.models.resnet50(weights=torchvision.models.ResNet50_Weights.IMAGENET1K_V1); rn.fc = torch.nn.Identity(); rn = rn.to(dev).eval()
out["feats_resnet"] = run(rn, std_tf(), imgs)
out["feats_resnet_full"] = run(rn, full_tf(256, 128), imgs)
del rn; torch.cuda.empty_cache(); print("resnet", flush=True)
# --- OSNet x1.0, MSMT17 (combineall, 4101 ids) weights from the torchreid model zoo; 256x128 input
from osnet_torchreid import osnet_x1_0
on = osnet_x1_0(num_classes=4101, pretrained=False)
sd = torch.load(os.path.join(models_dir, "osnet_1IosIFlLiulGIjwW3H8uMRmx3MzPwf86x.pth"), map_location="cpu"); sd = sd.get("state_dict", sd)
sd = {k[7:] if k.startswith("module.") else k: v for k, v in sd.items()}
print("osnet load", on.load_state_dict(sd, strict=True), flush=True)
on = on.to(dev).eval()
out["feats_osnet"] = run(on, full_tf(256, 128), imgs)
np.savez_compressed(out_npz, **out)
print("saved", out_npz, {k: v.shape for k, v in out.items()}, flush=True)
