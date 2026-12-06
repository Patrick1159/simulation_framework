#!/usr/bin/env python3
"""Static world of one run as small files (work package H7, Part D reads them without the repo): the occupancy map and the scene's static clutter.
  export_static_map.py --map NAME --scene scene.yaml --out-dir RUN_DIR [--maps-root DIR]
Writes RUN_DIR/static_map/{map.yaml, map.png} (copies of the Arena map used), RUN_DIR/static_map.json (resolution, origin, size, image row convention, frame, free/occupied thresholds,
md5 of the png) and RUN_DIR/clutter.csv: one row per spawned static object, world frame (= scene local + arena.offset):
  id,cls,shape,role,x,y,yaw_rad,sx_m,sy_m,r_m,h_m,occludes,polygon_xy   (polygon_xy = footprint vertices "x y;x y;..."; sx/sy for boxes, r for cylinders, h = height).
Also the scene's `occluders` that are not clutter (id, polygon) as rows with cls=occluder. ROS-free."""
import argparse
import hashlib
import json
import os
import shutil
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import map_check  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", required=True)
    ap.add_argument("--maps-root", default=map_check.DEFAULT_ROOT)
    ap.add_argument("--scene", required=True)
    ap.add_argument("--out-dir", required=True)
    a = ap.parse_args()
    d = a.map if os.path.isfile(os.path.join(a.map, "map.yaml")) else os.path.join(a.maps_root, a.map, "map")
    y = yaml.load(open(os.path.join(d, "map.yaml")), Loader=yaml.CSafeLoader)
    os.makedirs(os.path.join(a.out_dir, "static_map"), exist_ok=True)
    png = os.path.join(d, y["image"])
    shutil.copy(os.path.join(d, "map.yaml"), os.path.join(a.out_dir, "static_map", "map.yaml"))
    shutil.copy(png, os.path.join(a.out_dir, "static_map", os.path.basename(png)))
    m = map_check.OccMap(d)
    info = {"map": a.map, "image": os.path.basename(png), "md5_image": hashlib.md5(open(png, "rb").read()).hexdigest(), "resolution_m": m.res, "origin_xy_yaw": y["origin"],
            "width_px": m.w, "height_px": m.h, "occupied_thresh": y.get("occupied_thresh"), "free_thresh": y.get("free_thresh"), "negate": y.get("negate", 0),
            "frame": "world = odom = map", "pixel_convention": "ROS map_server: row 0 = top = max y; x = origin_x + col * res; y = origin_y + (height - 1 - row) * res",
            "free_rule": "free: (255 - gray)/255 < free_thresh; occupied: > occupied_thresh; between = unknown = not free (map_check.OccMap)"}
    json.dump(info, open(os.path.join(a.out_dir, "static_map.json"), "w"), indent=1)
    scene = yaml.load(open(a.scene), Loader=yaml.CSafeLoader)
    off = (scene.get("arena") or {}).get("offset", [0.0, 0.0])
    rows = []
    try:
        from scot_bench.static_layout import clutter_entries, entry_polygon
        for e in clutter_entries(scene.get("arena") or {}):
            poly = entry_polygon(e, off)
            rows.append([e.get("id"), e.get("cls"), e.get("shape"), e.get("role", ""), e["x"] + off[0], e["y"] + off[1], e.get("yaw", 0.0), e.get("sx", ""), e.get("sy", ""), e.get("r", ""),
                         e.get("h", ""), int(bool(e.get("occludes"))), ";".join("%.3f %.3f" % (px, py) for px, py in poly)])
    except Exception as ex:
        sys.stderr.write("clutter list failed: %r\n" % (ex,))
        return 3
    for o in scene.get("occluders", []) or []:
        if str(o["id"]).startswith("clu_"):
            continue
        rows.append([o["id"], "occluder", "polygon", "", "", "", "", "", "", "", "", 1, ";".join("%.3f %.3f" % (p[0] + off[0], p[1] + off[1]) for p in o["polygon"])])
    with open(os.path.join(a.out_dir, "clutter.csv"), "w") as f:
        f.write("id,cls,shape,role,x,y,yaw_rad,sx_m,sy_m,r_m,h_m,occludes,polygon_xy\n")
        for r in rows:
            f.write(",".join("%.4f" % v if isinstance(v, float) else str(v) for v in r) + "\n")
    print("static map %s (%dx%d @ %.3f) + %d clutter/occluder rows" % (a.map, m.w, m.h, m.res, len(rows)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
