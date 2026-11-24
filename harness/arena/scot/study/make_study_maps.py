#!/usr/bin/env python3
"""Parametric generator of the four study maps M1-M4 of the large-scale Arena closed-loop study (scene_build_plan.md section 2).

  make_study_maps.py [--out harness/arena/scot/worlds] [--maps scot_m1_corridor ...] [--check]

One run writes, per map, three artefacts that cannot disagree because they come from the same constants:
  <out>/<name>/map/map.png + map.yaml   occupancy grid, 0.05 m, negate 0, free_thresh 0.196, occupied_thresh 0.65, origin (0,0,0)
                                        (world frame = map frame, the convention of every Arena map we use)
  <out>/<name>/worlds/<name>.world      Gazebo SDF: ground plane z = 0, ambient 0.4, directional sun (= the `lit` preset), and every
                                        wall / rack / pillar as a static box model (collision + visual)
  <out>/<name>/structure.json           every wall/rack/pillar polygon with height, kind and box parameters, doors/openings, fixed
                                        robot routes, named regions (hidden sources/sinks, aisles, rooms, arms), floor_z 0.0
No randomness: every number is a constant below (door widths and rack-aisle widths were drawn once and written down). The output is
byte-identical on every run (--check regenerates in memory and compares with the files on disk, exit 1 on any difference).

Construction: a map is a canvas, a list of FREE rectangles (their union is the walkable interior) and a list of solid OBSTACLE boxes
(racks, pillars) placed inside free space. Walls are the complement of the free union, decomposed exactly into axis-aligned boxes
(coordinate compression, row runs merged vertically), so the raster of the polygons equals the non-free cells of the pgm with no
tolerance. All coordinates are multiples of 0.05 m (asserted). Heights: walls 2.5 m, racks 2.2 m, pillars 2.5 m (all occlude, D3/D4).

structure.json schema (version 1):
  {"version":1, "name", "frame":"world = map", "origin":[0,0], "resolution":0.05, "floor_z":0.0,
   "canvas":{"x":[0,W],"y":[0,H]},
   "polygons":[{"id","kind":"wall|rack|pillar","height","occludes":true,"box":{"cx","cy","sx","sy","yaw":0.0},"polygon":[[x,y]*4 ccw]}],
   "free_rects":[{"id","box":[x0,y0,x1,y1]}],
   "doors":[{"id","kind":"doorway|opening","centre":[x,y],"width","normal":[nx,ny],"box":[x0,y0,x1,y1],"connects":[region,region]}],
   "routes":[{"id","start":[x,y],"goal":[x,y],"yaw","length","clearance_min"}],
   "regions":[{"id","kind","box":[x0,y0,x1,y1],"hidden":bool}]}
`regions[].hidden` = not visible from the route line (a designed hidden source/sink: pocket, bay, room, rack aisle, the M4 stem).
"""
import argparse
import hashlib
import io
import json
import math
import os
import sys

import numpy as np
from PIL import Image

RES = 0.05
WALL_H = 2.5
RACK_H = 2.2
PILLAR_H = 2.5


def U(x):
    """metres -> integer cells; asserts the coordinate lies on the 0.05 m grid"""
    u = x / RES
    r = int(round(u))
    assert abs(u - r) < 1e-6, "coordinate %r is not a multiple of %.2f m" % (x, RES)
    return r


def M(u):
    return round(u * RES, 6)


class Map:
    """canvas [0,W]x[0,H] m, free rects, obstacle boxes, doors, routes, regions (all in metres, rectangles = (x0,y0,x1,y1))"""

    def __init__(self, name, W, H, description):
        self.name, self.W, self.H, self.description = name, W, H, description
        self.free, self.obst, self.doors, self.routes, self.regions = [], [], [], [], []

    def add_free(self, id, x0, y0, x1, y1, kind=None, hidden=None, door_of=None):
        for v in (x0, y0, x1, y1):
            U(v)
        assert x0 < x1 and y0 < y1, id
        self.free.append((id, x0, y0, x1, y1))
        if kind:
            self.regions.append(dict(id=id, kind=kind, box=[x0, y0, x1, y1], hidden=bool(hidden)))

    def add_obstacle(self, id, kind, h, x0, y0, x1, y1):
        for v in (x0, y0, x1, y1):
            U(v)
        self.obst.append((id, kind, h, x0, y0, x1, y1))

    def add_door(self, id, kind, x0, y0, x1, y1, normal, connects):
        self.add_free(id, x0, y0, x1, y1)
        self.doors.append(dict(id=id, kind=kind, centre=[round((x0 + x1) / 2, 6), round((y0 + y1) / 2, 6)],
                               width=round(x1 - x0 if normal[0] == 0 else y1 - y0, 6),
                               normal=list(normal), box=[x0, y0, x1, y1], connects=list(connects)))

    def add_route(self, id, start, goal):
        yaw = math.atan2(goal[1] - start[1], goal[0] - start[0])
        self.routes.append(dict(id=id, start=list(start), goal=list(goal), yaw=round(yaw, 6),
                                length=round(math.hypot(goal[0] - start[0], goal[1] - start[1]), 6)))

    # ---- geometry -------------------------------------------------------------------------------------------------------------
    def free_mask(self):
        """bool (hu, wu), row index = y cell (0 = y 0), True = inside the union of the free rects (obstacles NOT subtracted)"""
        wu, hu = U(self.W), U(self.H)
        m = np.zeros((hu, wu), bool)
        for _, x0, y0, x1, y1 in self.free:
            m[U(y0):U(y1), U(x0):U(x1)] = True
        return m

    def walls(self):
        """exact decomposition of the complement of the free union into boxes (x0,y0,x1,y1) in cells, deterministic order"""
        fm = self.free_mask()
        hu, wu = fm.shape
        xs = {0, wu}
        ys = {0, hu}
        for _, x0, y0, x1, y1 in self.free:
            xs |= {U(x0), U(x1)}
            ys |= {U(y0), U(y1)}
        xs, ys = sorted(xs), sorted(ys)
        rows = []   # per y strip: list of merged solid runs (xa, xb)
        for j in range(len(ys) - 1):
            runs, cur = [], None
            for i in range(len(xs) - 1):
                solid = not fm[ys[j], xs[i]]
                if solid and cur is None:
                    cur = xs[i]
                if (not solid or i == len(xs) - 2) and cur is not None:
                    runs.append((cur, xs[i + 1] if solid else xs[i]))
                    cur = None
            rows.append(runs)
        out, open_ = [], {}   # open_: (xa,xb) -> y start
        for j, runs in enumerate(rows + [[]]):
            cur = set(runs)
            for k in list(open_):
                if k not in cur:
                    out.append((k[0], open_.pop(k), k[1], ys[j]))
            for k in runs:
                open_.setdefault(k, ys[j])
        return sorted(out, key=lambda b: (b[1], b[0], b[3], b[2]))

    def boxes(self):
        """all solid boxes: [(id, kind, h, x0,y0,x1,y1)] in metres: walls first, then obstacles in definition order"""
        out = [("wall_%02d" % i, "wall", WALL_H, M(b[0]), M(b[1]), M(b[2]), M(b[3])) for i, b in enumerate(self.walls())]
        return out + [(i, k, h, x0, y0, x1, y1) for (i, k, h, x0, y0, x1, y1) in self.obst]

    def raster(self):
        """uint8 image, row 0 = top (y max): 254 free, 0 occupied; occupied = walls + obstacles"""
        fm = self.free_mask()
        occ = ~fm
        for _, _, _, x0, y0, x1, y1 in self.obst:
            occ[U(y0):U(y1), U(x0):U(x1)] = True
        img = np.where(occ, 0, 254).astype(np.uint8)
        return img[::-1]


# ======================================================================================================================================
# M1  corridor 6 m x 26 m, 2 side openings per wall into hidden pockets, hidden bays at both ends
# ======================================================================================================================================
def build_m1():
    m = Map("scot_m1_corridor", 34.4, 16.2, "6 m wide, 26 m long corridor; aligned side pockets (2 per wall) and end bays as hidden sources/sinks")
    m.add_free("corridor", 4.2, 5.0, 30.2, 11.0, "corridor", False)
    m.add_free("bay_w", 1.0, 5.0, 4.0, 11.0, "bay", True)
    m.add_free("bay_e", 30.4, 5.0, 33.4, 11.0, "bay", True)
    m.add_door("bay_w_opening", "opening", 4.0, 7.0, 4.2, 9.0, (1, 0), ("corridor", "bay_w"))
    m.add_door("bay_e_opening", "opening", 30.2, 7.0, 30.4, 9.0, (-1, 0), ("corridor", "bay_e"))
    for tag, xc in (("a", 12.2), ("b", 22.2)):
        m.add_free("pocket_n%s" % tag, xc - 2.0, 11.2, xc + 2.0, 15.2, "pocket", True)
        m.add_door("pocket_n%s_opening" % tag, "opening", xc - 1.0, 11.0, xc + 1.0, 11.2, (0, 1), ("corridor", "pocket_n%s" % tag))
        m.add_free("pocket_s%s" % tag, xc - 2.0, 0.8, xc + 2.0, 4.8, "pocket", True)
        m.add_door("pocket_s%s_opening" % tag, "opening", xc - 1.0, 4.8, xc + 1.0, 5.0, (0, -1), ("corridor", "pocket_s%s" % tag))
    m.add_route("main", (7.0, 8.0), (25.0, 8.0))
    return m


# ======================================================================================================================================
# M2  rack hall 20 x 20 m, main aisle 4.0 m along y, 8 rack rows per side (1.0 deep x 7.0 long x 2.2 high), rack aisles 1.2-1.5 m
# ======================================================================================================================================
RACK_AISLES = [1.5, 1.3, 1.4, 1.45, 1.35, 1.5, 1.5]   # fixed per aisle, within [1.2, 1.5], sum 10.0 (8 rows x 1.0 + 10.0 + 2 x 1.0 perimeter = 20)


def build_m2():
    m = Map("scot_m2_rackhall", 22.0, 22.0, "20 x 20 m rack hall, 4.0 m main aisle (robot route), 1.2-1.5 m rack aisles (hidden sources)")
    m.add_free("hall", 1.0, 1.0, 21.0, 21.0)
    m.regions.append(dict(id="main_aisle", kind="main_aisle", box=[9.0, 1.0, 13.0, 21.0], hidden=False))
    m.regions.append(dict(id="perimeter_aisle_w", kind="perimeter_aisle", box=[1.0, 1.0, 2.0, 21.0], hidden=True))
    m.regions.append(dict(id="perimeter_aisle_e", kind="perimeter_aisle", box=[20.0, 1.0, 21.0, 21.0], hidden=True))
    y = 2.0
    for r in range(8):
        for side, (xa, xb) in (("w", (2.0, 9.0)), ("e", (13.0, 20.0))):
            m.add_obstacle("rack_%s%d" % (side, r), "rack", RACK_H, xa, round(y, 6), xb, round(y + 1.0, 6))
        y = round(y + 1.0, 6)
        if r < 7:
            g = RACK_AISLES[r]
            m.regions.append(dict(id="rack_aisle_w%d" % r, kind="rack_aisle", box=[2.0, y, 9.0, round(y + g, 6)], hidden=True))
            m.regions.append(dict(id="rack_aisle_e%d" % r, kind="rack_aisle", box=[13.0, y, 20.0, round(y + g, 6)], hidden=True))
            y = round(y + g, 6)
    assert abs(y - 20.0) < 1e-9, y
    m.add_route("main", (11.0, 2.0), (11.0, 19.0))
    return m


# ======================================================================================================================================
# M3  office floor, 3.0 m corridor x 24.4 m, 4 rooms per side (4.4 x 5.0 m), doorways 0.9-1.0 m, lobby 6 x 6 m with two 0.6 m pillars
# ======================================================================================================================================
ROOM_X = [(1.0, 5.4), (5.6, 10.0), (16.4, 20.8), (21.0, 25.4)]
# (left edge x, width) of each doorway, fixed per door, widths in [0.9, 1.0]; south wall y 5.8-6.0, north wall y 9.0-9.2
DOORS_S = [(2.45, 0.90), (7.15, 1.00), (17.90, 0.95), (22.50, 0.90)]
DOORS_N = [(3.00, 1.00), (6.40, 0.90), (19.00, 0.90), (23.70, 0.95)]


def build_m3():
    m = Map("scot_m3_office", 26.4, 15.0, "office floor: 3.0 m corridor, 8 rooms with 0.9-1.0 m doorways (hidden sources), 6 x 6 m lobby with two pillars")
    m.add_free("corridor", 1.0, 6.0, 25.4, 9.0, "corridor", False)
    m.add_free("lobby", 10.2, 4.5, 16.2, 10.5, "lobby", False)
    for i, (xa, xb) in enumerate(ROOM_X):
        m.add_free("room_s%d" % i, xa, 0.8, xb, 5.8, "room", True)
        m.add_free("room_n%d" % i, xa, 9.2, xb, 14.2, "room", True)
        xl, w = DOORS_S[i]
        m.add_door("door_s%d" % i, "doorway", xl, 5.8, round(xl + w, 6), 6.0, (0, 1), ("room_s%d" % i, "corridor"))
        xl, w = DOORS_N[i]
        m.add_door("door_n%d" % i, "doorway", xl, 9.0, round(xl + w, 6), 9.2, (0, -1), ("room_n%d" % i, "corridor"))
    m.add_obstacle("pillar_0", "pillar", PILLAR_H, 12.0, 5.4, 12.6, 6.0)
    m.add_obstacle("pillar_1", "pillar", PILLAR_H, 13.8, 9.0, 14.4, 9.6)
    m.add_route("main", (3.5, 7.5), (21.5, 7.5))
    return m


# ======================================================================================================================================
# M4  T junction: bar 3.0 m x 20 m along x, stem 3.0 m x 10 m along -y, walls 2.5 m hide the stem from the robot until the junction
# ======================================================================================================================================
def build_m4():
    m = Map("scot_m4_tjunction", 22.0, 15.0, "T junction: 3.0 m bar (20 m) with a 3.0 m, 10 m stem; the stem is the hidden arm")
    m.add_free("arm_w", 1.0, 11.0, 9.5, 14.0, "arm", False)
    m.add_free("junction", 9.5, 11.0, 12.5, 14.0, "junction", False)
    m.add_free("arm_e", 12.5, 11.0, 21.0, 14.0, "arm", False)
    m.add_free("stem", 9.5, 1.0, 12.5, 11.0, "arm", True)
    m.add_route("main", (3.0, 12.5), (20.0, 12.5))
    return m


BUILDERS = [build_m1, build_m2, build_m3, build_m4]


# ======================================================================================================================================
# serialisation (all deterministic)
# ======================================================================================================================================
def f(v):
    return ("%.4f" % v).rstrip("0").rstrip(".") if abs(v) > 1e-12 else "0"


def structure_json(m, img):
    from_img = ~(img[::-1] == 254)   # occupied cells, row 0 = y 0
    polys = []
    for (id, kind, h, x0, y0, x1, y1) in m.boxes():
        polys.append(dict(id=id, kind=kind, height=h, occludes=True,
                          box=dict(cx=round((x0 + x1) / 2, 6), cy=round((y0 + y1) / 2, 6), sx=round(x1 - x0, 6), sy=round(y1 - y0, 6), yaw=0.0),
                          polygon=[[x0, y0], [x1, y0], [x1, y1], [x0, y1]]))
    # route clearance from the map itself (distance transform), so structure.json and pgm cannot disagree
    from scipy import ndimage
    dist = ndimage.distance_transform_edt(~from_img) * RES
    routes = []
    for r in m.routes:
        n = int(r["length"] / 0.05) + 1
        xs = np.linspace(r["start"][0], r["goal"][0], n)
        ys = np.linspace(r["start"][1], r["goal"][1], n)
        c = dist[np.rint(ys / RES).astype(int), np.rint(xs / RES).astype(int)]
        routes.append(dict(r, clearance_min=round(float(c.min()), 3)))
    d = dict(version=1, name=m.name, description=m.description, frame="world = map", origin=[0.0, 0.0], resolution=RES, floor_z=0.0,
             canvas=dict(x=[0.0, m.W], y=[0.0, m.H]), polygons=polys,
             free_rects=[dict(id=i, box=[x0, y0, x1, y1]) for (i, x0, y0, x1, y1) in m.free],
             doors=m.doors, routes=routes, regions=m.regions)
    return json.dumps(d, indent=1) + "\n"


def map_yaml():
    return ("free_thresh: 0.196\nimage: map.png\nnegate: 0\noccupied_thresh: 0.65\norigin:\n  - 0.0\n  - 0.0\n  - 0.0\n"
            "resolution: 0.05\ntype: indoor\n")


def png_bytes(img):
    b = io.BytesIO()
    Image.fromarray(img, "L").save(b, format="PNG", optimize=False, compress_level=9)
    return b.getvalue()


COLOURS = {"wall": (0.78, 0.78, 0.76), "rack": (0.85, 0.45, 0.10), "pillar": (0.55, 0.55, 0.58)}


def world_sdf(m):
    L = ["<?xml version=\"1.0\" ?>", "<sdf version=\"1.6\">", "  <world name=\"default\">",
         "    <scene>", "      <ambient>0.4 0.4 0.4 1</ambient>", "      <background>0.7 0.7 0.7 1</background>", "      <shadows>0</shadows>", "    </scene>",
         "    <light name='sun' type='directional'>", "      <cast_shadows>0</cast_shadows>", "      <pose>0 0 10 0 -0 0</pose>",
         "      <diffuse>0.8 0.8 0.8 1</diffuse>", "      <specular>0.2 0.2 0.2 1</specular>", "      <direction>-0.5 0.1 -0.9</direction>", "    </light>",
         "    <model name=\"ground_plane\">", "      <static>true</static>", "      <link name=\"link\">",
         "        <collision name=\"collision\"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>",
         "        <visual name=\"visual\"><cast_shadows>false</cast_shadows><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>",
         "          <material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse><specular>0 0 0 1</specular></material></visual>",
         "      </link>", "    </model>"]
    for (id, kind, h, x0, y0, x1, y1) in m.boxes():
        cx, cy, sx, sy = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
        c = COLOURS[kind]
        col = "%s %s %s 1" % tuple(f(v) for v in c)
        L += ["    <model name=\"scot_%s\">" % id, "      <static>true</static>", "      <pose>%s %s %s 0 0 0</pose>" % (f(cx), f(cy), f(h / 2)),
              "      <link name=\"link\">",
              "        <collision name=\"collision\"><geometry><box><size>%s %s %s</size></box></geometry></collision>" % (f(sx), f(sy), f(h)),
              "        <visual name=\"visual\"><geometry><box><size>%s %s %s</size></box></geometry>" % (f(sx), f(sy), f(h)),
              "          <material><ambient>%s</ambient><diffuse>%s</diffuse><specular>0 0 0 1</specular></material></visual>" % (col, col),
              "      </link>", "    </model>"]
    L += ["  </world>", "</sdf>", ""]
    return "\n".join(L)


def render(m):
    """-> {relative path: bytes}"""
    img = m.raster()
    return {
        "map/map.png": png_bytes(img),
        "map/map.yaml": map_yaml().encode(),
        "worlds/%s.world" % m.name: world_sdf(m).encode(),
        "structure.json": structure_json(m, img).encode(),
    }


def main():
    ap = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument("--out", default=os.path.join(here, "..", "worlds"))
    ap.add_argument("--maps", nargs="*", default=None)
    ap.add_argument("--check", action="store_true", help="compare the regenerated bytes with the files on disk, write nothing")
    a = ap.parse_args()
    bad = 0
    for b in BUILDERS:
        m = b()
        if a.maps and m.name not in a.maps:
            continue
        for rel, data in render(m).items():
            p = os.path.join(a.out, m.name, rel)
            if a.check:
                same = os.path.isfile(p) and open(p, "rb").read() == data
                print("%-60s %s" % (os.path.join(m.name, rel), "ok" if same else "DIFFERS"))
                bad += (not same)
            else:
                os.makedirs(os.path.dirname(p), exist_ok=True)
                open(p, "wb").write(data)
                print("wrote %s  md5 %s" % (p, hashlib.md5(data).hexdigest()))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
