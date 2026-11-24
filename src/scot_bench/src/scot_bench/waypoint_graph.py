"""Waypoint graph on the free space of an Arena map (motion library, task 1 of spec_motion_library.md).

Free space = {signed clearance >= CLEAR} of the occupancy map (``survivability.OccGrid``: ONE map reader; unknown cells are non-free) united with
extra static polygons (scene occluders / clutter) through ``survivability.static_clearance_fn``. CLEAR = 0.45 m = pedestrian radius 0.25 m + 0.20 m
margin (the margin the Arena sampler has used for pedestrian paths, ``sample_scenes.MAP_MARGIN``).

Construction (deterministic from the map; no random numbers):
  1. candidate cells on a grid of ``grid`` m (default 0.25) with clearance >= CLEAR;
  2. greedy maximal-disc cover: cells are visited by decreasing clearance (ties: row-major order); a visited, not yet covered cell becomes a node
     and covers all cells within ``clip(clearance, r_min, r_max)`` m (a free disc of that radius, capped). Open rooms get nodes every ~``r_max`` m,
     corridors a chain along the middle (spacing ~ half-width), door mouths and other narrow passes at least one node each (r_min);
  3. edges between nodes closer than ``r_conn`` whose straight segment keeps clearance >= CLEAR; cost = length * (1 + 0.5 * narrowness) with
     narrowness = clip((1.0 - min clearance on the edge) / 0.55, 0, 1) (prefers wide passes: convention, no source);
  4. only the largest connected component is kept.
Node kinds (a heuristic label, used to pick start / goal / stop nodes, not for the geometry): ``door`` (clearance < 0.9 m with clearly wider neighbours on two opposite sides: a passage between two spaces), ``wall`` (other narrow nodes beside a wall), ``open`` (clearance >= 2.5 m:
room interior), ``end`` (degree 1: dead end / corridor end), ``junction`` (degree >= 3, not open), ``corridor`` (the rest).
Routes: Dijkstra on the edge costs, then string pulling (a node is dropped when the straight segment between its neighbours keeps clearance >= CLEAR).
"""
from typing import Callable, List, Optional

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components, dijkstra

CLEAR = 0.45          # [m] node / edge / route clearance = pedestrian radius 0.25 + margin 0.20
GRID = 0.25           # [m] candidate grid
R_MIN, R_MAX = 0.8, 2.5   # [m] cover radius bounds
R_CONN = 5.5          # [m] maximal edge length
DOOR_C, OPEN_C = 0.9, 2.5  # [m] node kind thresholds on the clearance


def free_bounds(occ, pad: float = 0.0):
    """(xmin, xmax, ymin, ymax) of the free cells of an OccGrid (world frame)."""
    rows, cols = np.nonzero(occ.free)
    x0 = occ.origin[0] + cols.min() * occ.res
    x1 = occ.origin[0] + (cols.max() + 1) * occ.res
    y0 = occ.origin[1] + (occ.h - 1 - rows.max()) * occ.res
    y1 = occ.origin[1] + (occ.h - rows.min()) * occ.res
    return (x0 - pad, x1 + pad, y0 - pad, y1 + pad)


def segment_min_clearance(clearance_fn: Callable, a, b, step: float = 0.1) -> float:
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(2, int(np.ceil(np.linalg.norm(b - a) / step)) + 1)
    pts = a[None, :] + np.linspace(0.0, 1.0, n)[:, None] * (b - a)[None, :]
    return float(np.min(clearance_fn(pts)))


class WaypointGraph(object):
    def __init__(self, nodes, clearance, adj_cost, kind, clearance_fn, clear=CLEAR):
        self.nodes = np.asarray(nodes, float).reshape(-1, 2)
        self.clearance = np.asarray(clearance, float)
        self.cost = adj_cost                       # csr_matrix (N, N), symmetric, cost of the edge
        self.kind = list(kind)
        self.clearance_fn = clearance_fn
        self.clear = float(clear)
        self.nbrs = [list(self.cost.indices[self.cost.indptr[i]:self.cost.indptr[i + 1]]) for i in range(len(self.nodes))]

    @property
    def n(self) -> int:
        return len(self.nodes)

    # ------------------------------------------------------------------ construction
    @classmethod
    def build(cls, clearance_fn: Callable, bounds, clear: float = CLEAR, grid: float = GRID, r_min: float = R_MIN,
              r_max: float = R_MAX, r_conn: float = R_CONN) -> "WaypointGraph":
        x0, x1, y0, y1 = bounds
        xs = np.arange(x0 + grid / 2, x1, grid)
        ys = np.arange(y0 + grid / 2, y1, grid)
        X, Y = np.meshgrid(xs, ys)
        cells = np.stack([X.ravel(), Y.ravel()], 1)
        c = clearance_fn(cells)
        keep = c >= clear
        cells, c = cells[keep], c[keep]
        if len(cells) == 0:
            raise ValueError("no free cell with clearance >= %.2f m" % clear)
        order = np.lexsort((np.arange(len(c)), -np.round(c, 6)))      # by decreasing clearance, then row-major
        alive = np.ones(len(cells), bool)
        nodes, nc = [], []
        for k in order:
            if not alive[k]:
                continue
            nodes.append(cells[k])
            nc.append(c[k])
            r = float(np.clip(c[k], r_min, r_max))
            alive &= np.linalg.norm(cells - cells[k], axis=1) > r
        nodes = np.array(nodes)
        nc = np.array(nc)
        n = len(nodes)
        rows, cols, costs = [], [], []
        for i in range(n):
            d = np.linalg.norm(nodes - nodes[i], axis=1)
            for j in np.nonzero((d <= r_conn) & (np.arange(n) > i))[0]:
                m = n_pts = None
                a, b = nodes[i], nodes[j]
                npts = max(2, int(np.ceil(d[j] / 0.1)) + 1)
                pts = a[None, :] + np.linspace(0.0, 1.0, npts)[:, None] * (b - a)[None, :]
                m = float(np.min(clearance_fn(pts)))
                if m >= clear:
                    narrow = float(np.clip((1.0 - m) / 0.55, 0.0, 1.0))
                    w = d[j] * (1.0 + 0.5 * narrow)
                    rows += [i, j]
                    cols += [j, i]
                    costs += [w, w]
        A = csr_matrix((costs, (rows, cols)), shape=(n, n))
        ncomp, lab = connected_components(A, directed=False)
        big = int(np.argmax(np.bincount(lab)))
        idx = np.nonzero(lab == big)[0]
        nodes, nc, A = nodes[idx], nc[idx], A[idx][:, idx].tocsr()
        deg = np.diff(A.indptr)
        kind = []
        for i in range(len(nodes)):
            nb = A.indices[A.indptr[i]:A.indptr[i + 1]]
            if nc[i] < DOOR_C:
                # door mouth: narrow AND neighbours with clearly more room on two opposite sides (passage between two wider spaces);
                # a narrow node beside a wall in an open room is only 'wall'
                wide = [j for j in nb if nc[j] > nc[i] + 0.4]
                opp = False
                for a_ in wide:
                    for b_ in wide:
                        u1, u2 = nodes[a_] - nodes[i], nodes[b_] - nodes[i]
                        if float(np.dot(u1, u2)) < -0.5 * np.linalg.norm(u1) * np.linalg.norm(u2):
                            opp = True
                kind.append("door" if opp else "wall")
            elif nc[i] >= OPEN_C:
                kind.append("open")
            elif deg[i] <= 1:
                kind.append("end")
            elif deg[i] >= 3:
                kind.append("junction")
            else:
                kind.append("corridor")
        return cls(nodes, nc, A, kind, clearance_fn, clear)

    # ------------------------------------------------------------------ queries
    def nearest(self, xy, los: bool = False) -> int:
        """Index of the node nearest to ``xy`` (with ``los``: nearest among those with a clear straight segment)."""
        xy = np.asarray(xy, float)
        d = np.linalg.norm(self.nodes - xy[None, :], axis=1)
        for i in np.argsort(d):
            if not los or segment_min_clearance(self.clearance_fn, xy, self.nodes[i]) >= self.clear:
                return int(i)
        raise ValueError("no node in line of sight of %s" % (xy,))

    def node_path(self, i: int, j: int) -> List[int]:
        dist, pred = dijkstra(self.cost, directed=False, indices=i, return_predecessors=True)
        if not np.isfinite(dist[j]):
            raise ValueError("no path %d -> %d" % (i, j))
        out = [j]
        while out[-1] != i:
            out.append(int(pred[out[-1]]))
        return out[::-1]

    def route(self, i: int, j: int, pull: bool = True) -> np.ndarray:
        """Polyline (M, 2) from node i to node j on free space; ``pull``: string pulling."""
        pts = self.nodes[self.node_path(i, j)]
        return self.pull_string(pts) if pull else pts

    def pull_string(self, pts, clear: Optional[float] = None) -> np.ndarray:
        """Drop interior points whose neighbours see each other (segment clearance >= clear)."""
        clear = self.clear if clear is None else clear
        pts = np.asarray(pts, float)
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and segment_min_clearance(self.clearance_fn, pts[i], pts[j]) < clear:
                j -= 1
            out.append(pts[j])
            i = j
        return np.array(out)

    def path_length(self, i: int, j: int) -> float:
        r = self.route(i, j)
        return float(np.sum(np.linalg.norm(np.diff(r, axis=0), axis=1)))

    def summary(self) -> dict:
        kinds = {}
        for k in self.kind:
            kinds[k] = kinds.get(k, 0) + 1
        return {"nodes": self.n, "edges": int(self.cost.nnz // 2), "kinds": kinds, "clear": self.clear}
