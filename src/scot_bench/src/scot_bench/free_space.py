"""Static free space of a scene: the occupancy map as a signed-clearance field, and its union with static polygons."""
import os
from typing import Callable, Optional, Sequence

import numpy as np

from . import geometry as geo


class OccGrid(object):
    """ROS map_server occupancy image as a signed-clearance field (the same rule as harness map_check.OccMap).

    free = trinary rule p=(255-v)/255 < free_thresh; every other cell (occupied AND unknown gray) is
    non-free; outside the image is non-free.  ``signed_clearance`` is the distance [m] from a point to
    the nearest non-free cell boundary (free cell: EDT distance - res/2; non-free or outside: -res/2).
    Resolution = the map's (0.05-0.1 m for the Arena maps); the clearance is exact up to res/2."""

    def __init__(self, map_dir: str):
        import yaml
        from PIL import Image
        from scipy import ndimage
        y = yaml.safe_load(open(os.path.join(map_dir, "map.yaml")))
        self.name = os.path.basename(os.path.normpath(map_dir))
        self.res = float(y["resolution"])
        self.origin = [float(v) for v in y["origin"]]
        v = np.array(Image.open(os.path.join(map_dir, y["image"])).convert("L"), float)
        if y.get("negate", 0):
            v = 255 - v
        p = (255.0 - v) / 255.0
        self.free = p < float(y.get("free_thresh", 0.196))
        self.h, self.w = self.free.shape
        self.dist = ndimage.distance_transform_edt(self.free) * self.res

    def signed_clearance(self, xy) -> np.ndarray:
        xy = np.asarray(xy, float).reshape(-1, 2)
        c = np.rint((xy[:, 0] - self.origin[0]) / self.res).astype(int)
        r = np.rint(self.h - 1 - (xy[:, 1] - self.origin[1]) / self.res).astype(int)
        ins = (r >= 0) & (r < self.h) & (c >= 0) & (c < self.w)
        out = np.full(len(xy), -0.5 * self.res)
        rr, cc = r[ins], c[ins]
        out[ins] = np.where(self.free[rr, cc], self.dist[rr, cc] - 0.5 * self.res, -0.5 * self.res)
        return out

    def bounds(self):
        return (self.origin[0], self.origin[0] + self.w * self.res, self.origin[1], self.origin[1] + self.h * self.res)


def load_map(name_or_dir: str, maps_root: Optional[str] = None) -> OccGrid:
    """``name_or_dir`` is a directory with map.yaml, or an Arena map name resolved as
    <maps_root>/<name>/map (Arena layout) or <maps_root>/<name>."""
    if os.path.isfile(os.path.join(name_or_dir, "map.yaml")):
        return OccGrid(name_or_dir)
    for cand in (os.path.join(maps_root or "", name_or_dir, "map"), os.path.join(maps_root or "", name_or_dir)):
        if os.path.isfile(os.path.join(cand, "map.yaml")):
            return OccGrid(cand)
    raise FileNotFoundError("map %r not found (root %r)" % (name_or_dir, maps_root))


def static_clearance_fn(occ_map=None, polygons: Sequence[np.ndarray] = ()) -> Callable[[np.ndarray], np.ndarray]:
    """Signed distance of points to the union of the map's non-free cells and the polygons (world frame).
    Free space for a robot of radius r is {clearance >= r}.  ``occ_map`` is anything with
    ``signed_clearance(xy)`` (OccGrid or harness map_check.OccMap)."""
    polys = [geo.as_polygon(p) for p in polygons]
    boxes = [(p.min(axis=0), p.max(axis=0)) for p in polys]

    def fn(pts):
        pts = np.asarray(pts, float).reshape(-1, 2)
        d = np.full(len(pts), np.inf)
        if occ_map is not None:
            d = np.minimum(d, occ_map.signed_clearance(pts))
        for poly, (lo, hi) in zip(polys, boxes):
            # a polygon can only lower d of the points whose bounding-box distance to it is below the current d (exact: box distance <= polygon distance)
            g = np.hypot(np.maximum(0.0, np.maximum(lo[0] - pts[:, 0], pts[:, 0] - hi[0])), np.maximum(0.0, np.maximum(lo[1] - pts[:, 1], pts[:, 1] - hi[1])))
            idx = np.nonzero(g < d)[0]
            if len(idx):
                d[idx] = np.minimum(d[idx], geo.points_polygon_distance(pts[idx], poly))
        return d
    return fn
