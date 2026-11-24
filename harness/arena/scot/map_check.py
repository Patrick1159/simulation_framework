#!/usr/bin/env python3
"""Occupancy-map helpers for the Arena harness: free-space checks (robot start, goal, straight route, crossing lines) and a
straight-corridor survey. Works on an Arena `worlds/<map>/map/map.yaml` (ROS map_server format; world frame = map frame).
Needs numpy, scipy, PIL, yaml (laptop python or /opt/arena_venv in the container).

  map_check.py check  --map MAP [--maps-root DIR] --scene SCENE.yaml [--robot-radius 0.25] [--out JSON]
      scene start/goal/occluders/crossing lines are LOCAL coordinates, world = local + scene arena.offset (as arena_scot_run.sh);
      writes/prints a json with the clearance of start, goal, the straight start->goal route and of the crossers' path
      (exit 1 if start/goal/route is not free for the robot radius).
  map_check.py survey --map MAP [--half-width 0.6] [--min-len 12]
      prints the longest straight axis-parallel free segments whose centre line keeps `half-width` clearance.
  map_check.py bagtraj --map MAP --bag raw.bag [--robot-radius 0.25]   (clearance of the recorded /scot_disc/odom path to the map)
  map_check.py route  --map MAP --sx --sy --gx --gy [--robot-radius 0.25]
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

DEFAULT_ROOT = "/ws/src/arena/simulation-setup/worlds"


class OccMap:
    """free = ROS map_server `trinary` rule: p = (255 - v) / 255 (negate 0), free if p < free_thresh, occupied if p > occupied_thresh,
    everything between (gray 205 'unknown') is NOT free. map_empty.png is a palette PNG with alpha: alpha 0 => treated as free
    like map_server (SDL_image/Magick gray + alpha in trinary mode ignores alpha for the occupancy; map_empty has only 0/255 values)."""

    def __init__(self, map_dir):
        self.dir = map_dir
        y = yaml.safe_load(open(os.path.join(map_dir, "map.yaml")))
        self.res = float(y["resolution"])
        self.origin = [float(v) for v in y["origin"]]
        im = Image.open(os.path.join(map_dir, y["image"]))
        v = np.array(im.convert("L"), float)
        if y.get("negate", 0):
            v = 255 - v
        p = (255.0 - v) / 255.0
        self.free = p < float(y.get("free_thresh", 0.196))
        self.occ = p > float(y.get("occupied_thresh", 0.65))
        self.h, self.w = self.free.shape
        # distance [m] from a free cell to the nearest non-free cell (occupied OR unknown)
        self.dist = ndimage.distance_transform_edt(self.free) * self.res
        self.dist_occ = ndimage.distance_transform_edt(~self.occ) * self.res

    def to_px(self, x, y):
        c = (x - self.origin[0]) / self.res
        r = self.h - 1 - (y - self.origin[1]) / self.res
        return r, c

    def inside(self, x, y):
        r, c = self.to_px(x, y)
        return 0 <= r < self.h - 0.5 and 0 <= c < self.w - 0.5

    def clearance(self, x, y):
        """distance to the nearest non-free cell [m]; 0 outside the map or on a non-free cell"""
        if not self.inside(x, y):
            return 0.0
        r, c = self.to_px(x, y)
        return float(self.dist[int(round(r)), int(round(c))]) if self.free[int(round(r)), int(round(c))] else 0.0

    def signed_clearance(self, xy):
        """Vectorised, signed distance [m] from points (n,2) to the nearest NON-FREE cell (occupied or unknown; furniture drawn as
        unknown counts). Free cell: distance to the nearest non-free cell centre minus half a cell (to its boundary); non-free cell
        or outside the map: -res/2 (inside an obstacle). Only the sign and the magnitude of free-space distances are meaningful."""
        xy = np.asarray(xy, float).reshape(-1, 2)
        c = np.rint((xy[:, 0] - self.origin[0]) / self.res).astype(int)
        r = np.rint(self.h - 1 - (xy[:, 1] - self.origin[1]) / self.res).astype(int)
        ins = (r >= 0) & (r < self.h) & (c >= 0) & (c < self.w)
        out = np.full(len(xy), -0.5 * self.res)
        rr, cc = r[ins], c[ins]
        d = self.dist[rr, cc] - 0.5 * self.res
        out[ins] = np.where(self.free[rr, cc], d, -0.5 * self.res)
        return out

    def segment_clearance(self, p, q, step=0.05):
        n = max(2, int(math.hypot(q[0] - p[0], q[1] - p[1]) / step) + 1)
        xs, ys = np.linspace(p[0], q[0], n), np.linspace(p[1], q[1], n)
        cl = np.array([self.clearance(x, y) for x, y in zip(xs, ys)])
        return float(cl.min()), (float(xs[cl.argmin()]), float(ys[cl.argmin()]))

    def bounds(self):
        return (self.origin[0], self.origin[0] + self.w * self.res, self.origin[1], self.origin[1] + self.h * self.res)


def load(map_name_or_dir, root=DEFAULT_ROOT):
    d = map_name_or_dir if os.path.isfile(os.path.join(map_name_or_dir, "map.yaml")) else os.path.join(root, map_name_or_dir, "map")
    return OccMap(d)


def check_scene(m, scene, r_robot, start_world=None):
    """scene: dict from a scot_bench scenario yaml (+ arena.offset). Returns the result dict."""
    off = (scene.get("arena") or {}).get("offset", [0.0, 0.0])
    S = [scene["robot"]["start"][0] + off[0], scene["robot"]["start"][1] + off[1]]
    G = [scene["robot"]["goal"][0] + off[0], scene["robot"]["goal"][1] + off[1]]
    if start_world:
        S = list(start_world)
    res = {"map": os.path.basename(os.path.dirname(m.dir)), "offset": off, "robot_radius": r_robot, "map_bounds": m.bounds(),
           "start_world": S, "goal_world": G, "start_clearance": m.clearance(*S), "goal_clearance": m.clearance(*G)}
    rc, at = m.segment_clearance(S, G)
    res["route_min_clearance"], res["route_min_clearance_at"] = rc, at
    res["route_len"] = math.hypot(G[0] - S[0], G[1] - S[1])
    # crossers: sample their scripted path in the local frame (scot_bench trajectories) when available
    ped = {}
    try:
        from scot_bench.scenario import load_scenario
        from scot_bench.trajectory import build_trajectories
        scn = load_scenario(scene["_path"])
        trajs = build_trajectories(scn)
        T = float(scn.duration)   # trajectories are held constant after `duration` (make_map_scenes.py keeps the end point inside the free band)
        res["pedestrian_check_horizon_s"] = T
        for pid, tr in trajs.items():
            ts = np.arange(0.0, T, 0.1)
            pts = np.array([tr.pos(t) for t in ts]) + np.array(off)
            cl = np.array([m.clearance(x, y) for x, y in pts])
            ped[str(pid)] = {"min_clearance": float(cl.min()), "min_at": [float(v) for v in pts[cl.argmin()]],
                             "start": [float(v) for v in pts[0]], "end": [float(v) for v in pts[-1]]}
    except Exception as e:  # scot_bench not importable (laptop without PYTHONPATH)
        ped["_error"] = repr(e)
    res["pedestrians"] = ped
    occ = {}
    for o in scene.get("occluders", []) or []:
        a = np.array(o["polygon"], float) + np.array(off)
        c = a.mean(0)
        occ[o["id"]] = {"centre": [float(v) for v in c], "clearance_at_centre": m.clearance(*c)}
    res["occluders"] = occ
    ok = res["start_clearance"] >= r_robot and res["goal_clearance"] >= r_robot and rc >= r_robot
    ped_ok = all(v["min_clearance"] >= 0.25 for k, v in ped.items() if k != "_error")
    res["route_free"] = bool(ok)
    res["pedestrians_free"] = bool(ped_ok)
    res["ok"] = bool(ok and ped_ok)
    return res


def bag_traj_clearance(m, bag_path, r_robot, topic="/scot_disc/odom"):
    """clearance of the robot's recorded path (odom position, GT) to the non-free cells of the occupancy map (occupied OR unknown, so furniture
    drawn as unknown counts). The Arena run metrics only know our spawned boxes and the pedestrians, not the world's own geometry."""
    import rosbag
    pts = []
    with rosbag.Bag(bag_path) as b:
        for _, msg, _t in b.read_messages(topics=[topic]):
            pts.append((msg.pose.pose.position.x, msg.pose.pose.position.y))
    cl = np.array([m.clearance(x, y) for x, y in pts]) if pts else np.zeros(0)
    if not len(cl):
        return {"n": 0}
    i = int(cl.argmin())
    return {"n": int(len(cl)), "min_clearance_m": float(cl.min()), "min_at": [float(pts[i][0]), float(pts[i][1])],
            "frac_below_robot_radius": float((cl < r_robot).mean()), "robot_radius": r_robot, "any_collision": bool((cl < r_robot).any())}


def static_clearance(m, xy, polygons, robot_r):
    """THE static clearance/collision function of the Arena harness (spec_static_channel.md item 5): per odom sample, distance of the
    robot DISC (radius robot_r) to the union of (a) the occupancy map's non-free cells (occupied + unknown) and (b) the ground-truth
    footprints of our spawned occluders/clutter (`polygons`: list of (id, (k,2) world-frame polygon)). Negative = collision.
    Returns (clearance array (n,), dict of the minimum per source). m may be None (then only (b))."""
    from scot_bench import geometry as geo
    xy = np.asarray(xy, float).reshape(-1, 2)
    per = {}
    parts = []
    if m is not None:
        cm = m.signed_clearance(xy) - robot_r
        parts.append(cm)
        per["map_cells"] = float(cm.min()) if len(cm) else None
    if polygons:
        cp = np.min(np.stack([geo.points_polygon_distance(xy, p) for _, p in polygons]), axis=0) - robot_r
        parts.append(cp)
        per["gt_occluders"] = float(cp.min()) if len(cp) else None
    if not parts:
        return None, per
    return np.min(np.stack(parts), axis=0), per


def survey(m, half_width, min_len, step=0.5):
    """axis-parallel straight segments whose centre line keeps `half_width` clearance; returns [(len, x0, y0, x1, y1)] maximal runs"""
    out = []
    x0, x1, y0, y1 = m.bounds()
    for axis in (0, 1):
        lo, hi = (y0, y1) if axis == 0 else (x0, x1)   # axis 0: segment along +x at fixed y; axis 1: along +y at fixed x
        a0, a1 = (x0, x1) if axis == 0 else (y0, y1)
        for c in np.arange(lo + 0.25, hi, 0.25):
            run = None
            for s in np.arange(a0, a1, 0.1):
                x, y = (s, c) if axis == 0 else (c, s)
                ok = m.clearance(x, y) >= half_width
                if ok and run is None:
                    run = s
                if (not ok or s + 0.1 >= a1) and run is not None:
                    if s - run >= min_len:
                        out.append((s - run, (run, c, s, c) if axis == 0 else (c, run, c, s)))
                    run = None
    out.sort(key=lambda t: -t[0])
    # drop near-duplicates (parallel lines within 1 m with overlapping extent)
    keep = []
    for L, seg in out:
        if all(not (abs(seg[0] - k[1][0]) < 1.0 and abs(seg[1] - k[1][1]) < 1.0 and abs(seg[2] - k[1][2]) < 1.0 and abs(seg[3] - k[1][3]) < 1.0) for k in keep):
            keep.append((L, seg))
    return keep


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    for n in ("check", "survey", "route", "bagtraj"):
        p = sub.add_parser(n)
        p.add_argument("--map", required=True)
        p.add_argument("--maps-root", default=DEFAULT_ROOT)
        p.add_argument("--robot-radius", type=float, default=0.25)
        if n == "check":
            p.add_argument("--scene", required=True)
            p.add_argument("--out", default="")
            p.add_argument("--start-world", type=float, nargs=2, default=None, help="override the scene start (world frame, e.g. from --scenario-json)")
        if n == "survey":
            p.add_argument("--half-width", type=float, default=0.6)
            p.add_argument("--min-len", type=float, default=12.0)
            p.add_argument("--top", type=int, default=12)
        if n == "bagtraj":
            p.add_argument("--bag", required=True)
        if n == "route":
            for k in ("sx", "sy", "gx", "gy"):
                p.add_argument("--" + k, type=float, required=True)
    a = ap.parse_args()
    m = load(a.map, a.maps_root)
    if a.cmd == "check":
        sc = yaml.safe_load(open(a.scene))
        sc["_path"] = a.scene
        res = check_scene(m, sc, a.robot_radius, a.start_world)
        txt = json.dumps(res, indent=1)
        if a.out:
            open(a.out, "w").write(txt)
        print(txt)
        sys.exit(0 if res["ok"] else 1)
    if a.cmd == "bagtraj":
        print(json.dumps(bag_traj_clearance(m, a.bag, a.robot_radius)))
        return
    if a.cmd == "survey":
        for L, seg in survey(m, a.half_width, a.min_len)[:a.top]:
            print("len %.1f m  (%.1f,%.1f)->(%.1f,%.1f)" % ((L,) + seg))
    if a.cmd == "route":
        rc, at = m.segment_clearance((a.sx, a.sy), (a.gx, a.gy))
        print(json.dumps({"start_clearance": m.clearance(a.sx, a.sy), "goal_clearance": m.clearance(a.gx, a.gy), "route_min_clearance": rc, "at": at}))
        sys.exit(0 if min(m.clearance(a.sx, a.sy), m.clearance(a.gx, a.gy), rc) >= a.robot_radius else 1)


if __name__ == "__main__":
    main()
