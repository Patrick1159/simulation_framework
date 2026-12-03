"""The KNOWN static world as one boolean raster (walls and racks of the Arena map + the footprints of the episode's spawned static clutter), uninflated.
The same definition as the A* reference path (arena_astar_path.py: free = map_check.OccMap.free minus the clutter polygons): the planner's static grid contains these cells as lethal
(static_decay_gate.py), the global reference path avoids them with the robot radius added. numpy, PIL, yaml only (the gate runs under the system python3 of the container, which has no scipy).

  KnownStatic(map_dir, clutter_csv).lookup(xs, ys) -> bool array: True where the point lies in a non-free map cell or in a clutter footprint; False outside the map image.
map_dir = a directory with map.yaml + image (the run's static_map/ copy, written by export_static_map.py); clutter_csv = the run's clutter.csv (column polygon_xy "x y;x y;...", world frame).
Map free rule = map_check.OccMap: ROS map_server trinary, free if (255 - gray)/255 < free_thresh, everything else (occupied and unknown) is not free."""
import csv
import os

import numpy as np
import yaml
from PIL import Image, ImageDraw


def load_free(map_dir):
    """(free bool (h, w), resolution, origin (x, y)) of a map_server directory (same rule as map_check.OccMap)."""
    y = yaml.safe_load(open(os.path.join(map_dir, "map.yaml")))
    v = np.array(Image.open(os.path.join(map_dir, y["image"])).convert("L"), float)
    if y.get("negate", 0):
        v = 255 - v
    p = (255.0 - v) / 255.0
    return p < float(y.get("free_thresh", 0.196)), float(y["resolution"]), (float(y["origin"][0]), float(y["origin"][1]))


def rasterise_polygons(shape, to_rc, polys):
    """bool mask (rows, cols) of the cells inside the polygons (world coordinates; to_rc(x, y) -> (row, col) float pixels)."""
    im = Image.new("1", (shape[1], shape[0]), 0)
    dr = ImageDraw.Draw(im)
    for poly in polys:
        dr.polygon([(to_rc(x, y)[1], to_rc(x, y)[0]) for x, y in poly], fill=1, outline=1)
    return np.array(im, bool)


def read_clutter_polygons(clutter_csv):
    polys = []
    if clutter_csv and os.path.exists(clutter_csv):
        for row in csv.DictReader(open(clutter_csv)):
            pts = [tuple(float(v) for v in p.split()) for p in row["polygon_xy"].split(";") if p.strip()]
            if len(pts) >= 3:
                polys.append(pts)
    return polys


class KnownStatic:
    def __init__(self, map_dir, clutter_csv=None):
        free, self.res, self.origin = load_free(map_dir)
        self.h, self.w = free.shape
        occ = ~free
        polys = read_clutter_polygons(clutter_csv)
        self.n_polys = len(polys)
        if polys:
            occ = occ | rasterise_polygons(occ.shape, self.to_px, polys)
        self.occ = occ

    def to_px(self, x, y):
        return self.h - 1 - (y - self.origin[1]) / self.res, (x - self.origin[0]) / self.res

    def lookup(self, xs, ys):
        """xs, ys: broadcastable world coordinates (cell centres). Returns a bool array of the broadcast shape."""
        col = np.floor((np.asarray(xs) - self.origin[0]) / self.res + 0.5).astype(int)
        row = np.floor(self.h - 1 - (np.asarray(ys) - self.origin[1]) / self.res + 0.5).astype(int)
        col, row = np.broadcast_arrays(col, row)
        ins = (row >= 0) & (row < self.h) & (col >= 0) & (col < self.w)
        out = np.zeros(row.shape, bool)
        out[ins] = self.occ[row[ins], col[ins]]
        return out
