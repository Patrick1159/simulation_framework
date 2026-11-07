#!/usr/bin/env python3
"""Collect arena_world_probe.sh outputs into one table + a montage of the RGB frames.
  summarize_probes.py RESULTS_DIR      (RESULTS_DIR/<map>__<lighting>/{probe.json,rgb.png,rgb_peds.png,depth.png})
Writes RESULTS_DIR/summary.md and RESULTS_DIR/montage_rgb.png."""
import glob
import json
import os
import sys

from PIL import Image, ImageDraw

R = sys.argv[1]
rows = []
for d in sorted(glob.glob(os.path.join(R, "*__*"))):
    pj = os.path.join(d, "probe.json")
    if not os.path.exists(pj):
        continue
    p = json.load(open(pj))
    ph = p["phases"]
    crops = [c for c in p.get("ped_crops", []) if c.get("in_view")]
    fg = [c["crop_mean_luma_fg"] for c in crops if c.get("crop_mean_luma_fg") is not None]
    al = p["alignment"]
    rows.append((os.path.basename(d), ph["idle"]["rtf"], ph["depth"]["rtf"], ph["rgb"]["rtf"], ph["depth+rgb"]["rtf"], ph["depth+rgb"]["rgb_hz_wall"],
                 p["rgb"]["mean_luma"], p["rgb"]["frac_luma_lt_20"], p["rgb"]["frac_luma_gt_235"], fg, al["n_cols_compared"], al["median_abs_err_m"], al["frac_within_0.3m"]))
f = lambda v, n=2: "-" if v is None else ("%." + str(n) + "f") % v
L = ["| map__lighting | RTF idle | RTF depth | RTF rgb | RTF depth+rgb | rgb Hz (wall) | mean luma | luma<20 | luma>235 | ped crop luma (fg) | align cols | align med |err| m | within 0.3 m |", "|" + "---|" * 13]
for r in rows:
    L.append("| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %d | %s | %s |" % (r[0], f(r[1], 3), f(r[2], 3), f(r[3], 3), f(r[4], 3), f(r[5], 1), f(r[6], 0), f(r[7]), f(r[8]), "/".join(f(x, 0) for x in r[9]) or "-", r[10], f(r[11]), f(r[12])))
open(os.path.join(R, "summary.md"), "w").write("\n".join(L) + "\n")
print("\n".join(L))
tiles = []
for d in sorted(glob.glob(os.path.join(R, "*__*"))):
    fp = os.path.join(d, "rgb_peds.png")
    if os.path.exists(fp):
        im = Image.open(fp).convert("RGB").resize((320, 240))
        ImageDraw.Draw(im).text((4, 4), os.path.basename(d), fill=(255, 255, 0))
        tiles.append(im)
if tiles:
    cols = 4
    rws = (len(tiles) + cols - 1) // cols
    M = Image.new("RGB", (320 * cols, 240 * rws))
    for i, t in enumerate(tiles):
        M.paste(t, ((i % cols) * 320, (i // cols) * 240))
    M.save(os.path.join(R, "montage_rgb.png"))
