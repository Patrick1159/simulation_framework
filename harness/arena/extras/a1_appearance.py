#!/usr/bin/env python3
"""A1 appearance similarity (DanceTrack, Sun et al. CVPR 2022, Eq. 1) for Arena GT runs recorded with --rec-rgb. Pilot analysis script (2026-11-29).

Definition (ours, deviations from Eq. 1 in brackets):
  per frame t with N_t >= 2 eligible persons:  D_t = mean over unordered pairs (i, j) of (1 - cos(f_i, f_j));  A1 = mean_t D_t.  Lower = harder.
  f = DINOv2 ViT-S/14 CLS feature of the RGB crop  [Eq. 1 uses the DeepSORT re-ID network].
  crop = the amodal GT box clipped to the image (dancetrack_difficulty.py dancetrack_boxes.csv, columns u0_img..v1_img)  [Eq. 1 uses annotated boxes];
  eligible = in view, visibility >= 0.5, truncation < 0.5, clipped box height >= 32 px  [our choice: occluder pixels and tiny crops would dominate the feature].
  crop resized directly to 224 x 224 (bilinear), ImageNet mean/std (no centre crop: a person box is tall and a centre crop would cut it).
  Frames are matched to RGB messages by header stamp, |dt| <= 5 ms.

Stage 1 (container system python3 with ROS):  a1_appearance.py crops <raw.bag> <dancetrack_boxes.csv> <out.npz>
Stage 2 (container conda python with torch):   a1_appearance.py embed <crops.npz> <out.json> [--repo /venvs/dinov2 --weights /venvs/models/dinov2_vits14_pretrain.pth]
"""
import json
import sys

import numpy as np

VIS_MIN, TRUNC_MAX, HMIN, DT_TOL, SIZE = 0.5, 0.5, 32.0, 0.005, 224


def crops(bag_path, boxes_csv, out_npz):
    import csv
    import rosbag
    from PIL import Image
    rows = []
    with open(boxes_csv) as f:
        for r in csv.DictReader(f):
            if r["in_view"] != "1" or r["vis"] == "" or float(r["vis"]) < VIS_MIN or float(r["trunc"]) >= TRUNC_MAX:
                continue
            u0, v0, u1, v1 = (float(r[k]) for k in ("u0_img", "v0_img", "u1_img", "v1_img"))
            if v1 - v0 < HMIN or u1 - u0 < 2:
                continue
            rows.append((float(r["t"]), int(r["id"]), u0, v0, u1, v1))
    ts = np.array(sorted({r[0] for r in rows}))
    want = {}
    for r in rows:
        want.setdefault(r[0], []).append(r)
    out_t, out_id, out_img = [], [], []
    n_msgs = n_hit = 0
    with rosbag.Bag(bag_path) as bag:
        for _, m, _ in bag.read_messages(topics=["/scot_disc/rgbd/rgb/image_raw"]):
            n_msgs += 1
            st = m.header.stamp.to_sec()
            k = np.searchsorted(ts, st)
            cand = [j for j in (k - 1, k) if 0 <= j < len(ts) and abs(ts[j] - st) <= DT_TOL]
            if not cand:
                continue
            t0 = ts[min(cand, key=lambda j: abs(ts[j] - st))]
            assert m.encoding in ("rgb8", "bgr8"), m.encoding
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            if m.encoding == "bgr8":
                img = img[:, :, ::-1]
            n_hit += 1
            for (_, i, u0, v0, u1, v1) in want[t0]:
                c = img[int(v0):int(np.ceil(v1)), int(u0):int(np.ceil(u1))]
                out_img.append(np.asarray(Image.fromarray(np.ascontiguousarray(c)).resize((SIZE, SIZE), Image.BILINEAR)))
                out_t.append(t0)
                out_id.append(i)
    np.savez_compressed(out_npz, t=np.array(out_t), id=np.array(out_id), img=np.array(out_img, np.uint8).reshape(-1, SIZE, SIZE, 3))
    print(json.dumps({"box_frames": int(len(ts)), "rgb_msgs": n_msgs, "rgb_matched": n_hit, "crops": len(out_t)}))


def embed(crops_npz, out_json, repo="/venvs/dinov2", weights="/venvs/models/dinov2_vits14_pretrain.pth"):
    import torch
    d = np.load(crops_npz)
    t, ids, img = d["t"], d["id"], d["img"]
    res = {"definition": "A1 = mean over frames (>= 2 eligible persons) of mean pairwise (1 - cos) of DINOv2 ViT-S/14 CLS features; lower = harder",
           "vis_min": VIS_MIN, "trunc_max": TRUNC_MAX, "h_min_px": HMIN, "n_crops": int(len(t))}
    if len(t) == 0:
        res.update(A1=None, n_frames=0)
    else:
        dev = "cuda" if torch.cuda.is_available() else "cpu"
        model = torch.hub.load(repo, "dinov2_vits14", source="local", pretrained=False)
        model.load_state_dict(torch.load(weights, map_location="cpu"))
        model.eval().to(dev)
        mean = torch.tensor([0.485, 0.456, 0.406], device=dev).view(1, 3, 1, 1)
        std = torch.tensor([0.229, 0.224, 0.225], device=dev).view(1, 3, 1, 1)
        feats = []
        with torch.no_grad():
            for s in range(0, len(img), 128):
                x = torch.from_numpy(img[s:s + 128]).to(dev).permute(0, 3, 1, 2).float() / 255.0
                f = model((x - mean) / std)
                feats.append(torch.nn.functional.normalize(f, dim=1).cpu().numpy())
        F = np.concatenate(feats)
        per = []
        for tt in np.unique(t):
            k = np.where(t == tt)[0]
            if len(k) < 2:
                continue
            S = F[k] @ F[k].T
            iu = np.triu_indices(len(k), 1)
            per.append(float(np.mean(1.0 - S[iu])))
        # same-identity spread as a sanity readout: mean (1 - cos) of each person's crops to that person's mean feature
        same = []
        for i in np.unique(ids):
            k = np.where(ids == i)[0]
            if len(k) >= 2:
                mu = F[k].mean(0); mu /= np.linalg.norm(mu)
                same.append(float(np.mean(1.0 - F[k] @ mu)))
        res.update(A1=float(np.mean(per)) if per else None, n_frames=len(per), n_persons=int(len(np.unique(ids))),
                   same_id_spread=float(np.mean(same)) if same else None, device=dev)
    json.dump(res, open(out_json, "w"), indent=1)
    print(json.dumps(res))


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[0] == "crops":
        crops(a[1], a[2], a[3])
    elif a[0] == "embed":
        kw = {}
        if "--repo" in a: kw["repo"] = a[a.index("--repo") + 1]
        if "--weights" in a: kw["weights"] = a[a.index("--weights") + 1]
        embed(a[1], a[2], **kw)
    else:
        sys.exit(__doc__)
