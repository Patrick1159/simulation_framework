"""matplotlib (Agg) renderer of the run debugger: one figure with RGB / depth / bird's-eye / time-series
panels, updated in place for every frame. No pyplot, no ROS. Python 3.8 and matplotlib >= 3.1 compatible.
"""
import math
import shutil
import subprocess
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

import matplotlib

try:
    matplotlib.use("Agg")
except Exception:  # pragma: no cover
    pass
from matplotlib.backends.backend_agg import FigureCanvasAgg  # noqa: E402
from matplotlib.collections import LineCollection, PatchCollection  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402
from matplotlib.patches import Circle, Ellipse, Polygon, Rectangle  # noqa: E402

from .debug_data import (TOPIC_CANDIDATES, RunData, associate_tracks_to_gt, depth_to_rgb, min_clearance_series,  # noqa: E402
                         track_series)
from .debug_geom import (bev_limits, chi2_radius_2d, compute_layout, invert_T, latest_index,  # noqa: E402
                         nearest_index, project_column, ellipse_polygon)

_TAB20 = [(0.12, 0.47, 0.71), (0.68, 0.78, 0.91), (1.0, 0.5, 0.05), (1.0, 0.73, 0.47), (0.17, 0.63, 0.17),
          (0.6, 0.87, 0.54), (0.84, 0.15, 0.16), (1.0, 0.6, 0.59), (0.58, 0.4, 0.74), (0.77, 0.69, 0.84),
          (0.55, 0.34, 0.29), (0.77, 0.61, 0.58), (0.89, 0.47, 0.76), (0.97, 0.71, 0.82), (0.5, 0.5, 0.5),
          (0.78, 0.78, 0.78), (0.74, 0.74, 0.13), (0.86, 0.86, 0.55), (0.09, 0.75, 0.81), (0.62, 0.85, 0.9)]
_REASON = {0: "new", 1: "amb", 2: "refresh"}


def track_color(i: int):
    return _TAB20[(int(i) % 10) * 2]       # the saturated half of tab20


class RenderOpts:
    def __init__(self, **kw):
        self.eps = 0.05                 # collision-risk budget: the outer ellipse is the (1-eps) region
        self.robot_radius = 0.25        # planner robot_radius (settings.yaml; was 0.18 before 2026-11-07)
        self.bev_mode = "fixed"         # fixed | robot
        self.bev_range = 6.0            # half extent [m] of the robot-centred view
        self.pred_every = 3             # draw every n-th predicted-step ellipse
        self.depth_vmax = 8.0
        self.occluders: List[Tuple[float, float, float, float]] = []   # (cx, cy, size_x, size_y)
        self.occluder_polys: List[np.ndarray] = []                     # (N, 2) polygons in the world frame
        self.goal_fallback: Optional[Tuple[float, float]] = None       # used when the bag has no goal message
        self.title = ""
        self.trail_s = 3.0              # GT trail length
        self.req_window = 0.35          # appearance requests shown this long [s]
        for k, v in kw.items():
            if not hasattr(self, k):
                raise TypeError("unknown option %s" % k)
            setattr(self, k, v)


def _cm_depth_safe(d, vmax):
    try:
        return depth_to_rgb(d, vmax)
    except Exception:  # very old matplotlib without turbo
        import matplotlib.cm as cm
        rgb = (cm.jet(np.clip(np.nan_to_num(d) / vmax, 0, 1))[:, :, :3] * 255).astype(np.uint8)
        rgb[~np.isfinite(d) | (d <= 0)] = 0
        return rgb


class DebugRenderer:
    def __init__(self, run: RunData, panels: Sequence[str], opts: RenderOpts, t0: float, t1: float,
                 size: Tuple[int, int] = (1920, 1080), dpi: int = 100, n_frames: int = 0):
        self.run, self.panels, self.o = run, [p for p in panels], opts
        self.t0, self.t1 = t0, t1
        self.W, self.H = size
        if run.goal is None and opts.goal_fallback is not None:
            run.goal = (float(opts.goal_fallback[0]), float(opts.goal_fallback[1]), 0.0)
            run.notes.append("goal from scene.yaml (none in bag)")
        self.n_frames = n_frames
        self.missing: List[str] = []
        self.layout = compute_layout(self.panels, n_ts=8)
        self.fig = Figure(figsize=(self.W / dpi, self.H / dpi), dpi=dpi, facecolor="white")
        self.canvas = FigureCanvasAgg(self.fig)
        self._dyn: Dict[str, list] = {"rgb": [], "depth": [], "bev": []}
        self._frame_i = 0
        self.title_txt = self.fig.text(0.01, 1 - 0.012, "", ha="left", va="top", fontsize=11, weight="bold")
        self.foot_txt = self.fig.text(0.01, 0.006, "", ha="left", va="bottom", fontsize=7.5, color="#a02020")
        for p in self.panels:
            getattr(self, "_init_" + p)()
        self._write_footer()

    # ------------------------------------------------------------------ helpers
    def _rel(self, t):
        return t - self.run.t_start

    def _note_missing(self, what: str):
        if what not in self.missing:
            self.missing.append(what)

    def _write_footer(self):
        txt = ""
        if self.missing:
            txt = "missing in this bag (panels/layers skipped): " + "; ".join(self.missing)
        if self.run.notes:
            txt += ("   |   " if txt else "") + "; ".join(self.run.notes)
        self.foot_txt.set_text(txt)

    def _clear(self, key):
        for a in self._dyn[key]:
            try:
                a.remove()
            except (ValueError, NotImplementedError):
                pass
        self._dyn[key] = []

    @staticmethod
    def _empty_note(ax, msg):
        ax.text(0.5, 0.5, msg, transform=ax.transAxes, ha="center", va="center", fontsize=10, color="#a02020",
                wrap=True)

    # ------------------------------------------------------------------ image panels
    def _init_img(self, name, title):
        ax = self.fig.add_axes(self.layout.rects[name])
        ax.set_title(title, fontsize=9, pad=2)
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_facecolor("#202020")
        im = ax.imshow(np.zeros((480, 640, 3), np.uint8), aspect="equal", interpolation="nearest")
        have = bool(self.run.image_stamps.get(name))
        if not have:
            self._note_missing("%s image (no topic from %s in the bag)" % (name, TOPIC_CANDIDATES[name]))
            self._empty_note(ax, "no %s images in bag\n(tried %s)" % (name, ", ".join(TOPIC_CANDIDATES[name][:3]) + ", ..."))
        setattr(self, "ax_" + name, ax)
        setattr(self, "im_" + name, im)

    def _init_rgb(self):
        self._init_img("rgb", "RGB + detections (cyan) / tracks (colour, solid=mover) / appearance requests")

    def _init_depth(self):
        self._init_img("depth", "depth [0-%.0f m] + detections / tracks" % self.o.depth_vmax)

    def _overlay(self, key, ax, shape, t_img, requests):
        run, o = self.run, self.o
        arts = self._dyn[key]
        H, W = shape[:2]
        # 2-D detection boxes
        if run.boxes2d:
            b = run.latest("boxes2d", t_img, 0.12)
            if b is not None:
                _, ids, x, y, w, h, bw, bh = b
                sx, sy = W / float(bw or W), H / float(bh or H)
                for k in range(len(ids)):
                    r = Rectangle((x[k] * sx, y[k] * sy), w[k] * sx, h[k] * sy, fill=False, ec="cyan", lw=1.0)
                    ax.add_patch(r)
                    arts.append(r)
                    arts.append(ax.text(x[k] * sx + 2, y[k] * sy + h[k] * sy - 3, "d%d" % ids[k], color="cyan",
                                        fontsize=6.5, va="bottom"))
        elif key == "rgb":
            self._note_missing("/umap/2D_bounding_boxes")
        # tracks projected into the image
        fr = None
        if run.tracks:
            i = nearest_index(run.ts_index("tracks"), t_img, 0.3)
            fr = None if i is None else run.tracks[i]
        elif key == "rgb":
            self._note_missing("/scot/tracks")
        T_wc = run.tf_cam(t_img)
        if fr is not None and T_wc is not None and run.K is not None:
            K = run.K if (run.K.width == W and run.K.height == H) else run.K.scaled(W, H)
            T_cw = invert_T(T_wc)
            dt = float(np.clip(t_img - fr.t, -0.3, 0.3))
            for tr in fr.tracks:
                m, _ = tr.mean()
                px, py = m[0] + m[2] * dt, m[1] + m[3] * dt
                rect = project_column(px, py, tr.z, max(tr.radius, 0.1), max(tr.height, 0.3), T_cw, K)
                if rect is None:
                    continue
                col = track_color(tr.id)
                ls = {0: "--", 1: "-", 2: ":"}.get(tr.status, "-")
                r = Rectangle((rect[0], rect[1]), rect[2] - rect[0], rect[3] - rect[1], fill=False, ec=col,
                              lw=2.2 if tr.mover else 1.2, ls=ls)
                ax.add_patch(r)
                arts.append(r)
                lab = "#%d r=%.2f %s" % (tr.id, tr.existence, "MOVER" if tr.mover else "static")
                if tr.episode_id >= 0:
                    lab += " ep%d a=%.2f" % (tr.episode_id, tr.ambiguity_mass)
                if len(tr.weights) > 1:
                    lab += " K=%d" % len(tr.weights)
                arts.append(ax.text(rect[0] + 2, max(rect[1] - 3, 8), lab, color="black", fontsize=6.5, va="bottom",
                                    bbox=dict(fc=col, ec="none", alpha=0.75, pad=1.0)))
        elif fr is not None and key == "rgb":
            self._note_missing("TF to the camera optical frame / camera_info (track boxes not projected)")
        # appearance requests / results (rgb only)
        if requests:
            for (tq, dids, bx, by, bw_, bh_, reason) in run.app_req:
                if not (t_img - o.req_window <= tq <= t_img + 0.01):
                    continue
                res = None
                for (tr_, rd, rv) in run.app_res:
                    if abs(tr_ - tq) < 1e-3:
                        res = dict(zip(rd, rv))
                        break
                for k in range(len(dids)):
                    state = "pending" if res is None or dids[k] not in res else ("valid" if res[dids[k]] else "invalid")
                    c = {"pending": "#d000d0", "valid": "#00c000", "invalid": "#e00000"}[state]
                    r = Rectangle((bx[k], by[k]), bw_[k], bh_[k], fill=False, ec=c, lw=2.0, ls=(0, (3, 2)))
                    ax.add_patch(r)
                    arts.append(r)
                    arts.append(ax.text(bx[k] + bw_[k], by[k] + bh_[k] + 10, "req:%s %s" % (_REASON.get(reason[k], "?"), state),
                                        color=c, fontsize=6.5, ha="right", va="top"))

    def _draw_img(self, name, rec, t_img):
        ax, im = getattr(self, "ax_" + name), getattr(self, "im_" + name)
        self._clear(name)
        if rec is None:
            return
        arr = rec.decode()
        rgb = arr if name == "rgb" else _cm_depth_safe(arr, self.o.depth_vmax)
        im.set_data(rgb)
        im.set_extent((-0.5, rgb.shape[1] - 0.5, rgb.shape[0] - 0.5, -0.5))
        ax.set_xlim(-0.5, rgb.shape[1] - 0.5)
        ax.set_ylim(rgb.shape[0] - 0.5, -0.5)
        self._overlay(name, ax, rgb.shape, t_img, requests=(name == "rgb"))

    # ------------------------------------------------------------------ bird's-eye view
    def _init_bev(self):
        run, o = self.run, self.o
        ax = self.ax_bev = self.fig.add_axes(self.layout.rects["bev"])
        ax.set_title("bird's-eye (%s): robot, path, plan, GT, tracks (1-sigma solid, 1-eps dashed), predicted modes"
                     % self.run.world_frame,
                     fontsize=9, pad=2)
        ax.grid(True, lw=0.3, alpha=0.5)
        ax.set_xlabel("x [m]", fontsize=8, labelpad=0)
        ax.set_ylabel("y [m]", fontsize=8, labelpad=0)
        ax.tick_params(labelsize=7)
        ts, v = run.odom.arr()
        if len(ts) == 0:
            self._note_missing("odometry (tried %s)" % TOPIC_CANDIDATES["odom"])
        self.path_line, = ax.plot([], [], "-", color="#555555", lw=1.2, zorder=3)
        self.robot_circ = Circle((0, 0), o.robot_radius, fc="#ffd24d", ec="k", lw=1.2, zorder=8)
        ax.add_patch(self.robot_circ)
        self.robot_head, = ax.plot([], [], "k-", lw=1.8, zorder=9)
        self.fov_poly = Polygon(np.zeros((3, 2)), closed=True, fc="#fff3b0", ec="none", alpha=0.25, zorder=1)
        ax.add_patch(self.fov_poly)
        if run.goal is not None:
            ax.plot([run.goal[0]], [run.goal[1]], marker="*", ms=14, color="#1f9d1f", mec="k", zorder=7, ls="")
        else:
            self._note_missing("goal (tried %s)" % TOPIC_CANDIDATES["goal"])
        for (cx, cy, sx, sy) in o.occluders:
            ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, fc="#808080", ec="k", alpha=0.8, zorder=2))
        for poly in o.occluder_polys:
            ax.add_patch(Polygon(np.asarray(poly, float), closed=True, fc="#808080", ec="k", alpha=0.8, zorder=2))
        self.plan_line, = ax.plot([], [], "-", color="#c0107a", lw=2.2, zorder=6)
        self.info_txt = ax.text(0.01, 0.99, "", transform=ax.transAxes, ha="left", va="top", fontsize=7.5,
                                family="monospace", zorder=20,
                                bbox=dict(fc="white", ec="#999999", alpha=0.85, pad=2))
        for key, topic in (("planned", "planner trajectory (/mpc_planner/planned_trajectory)"),
                           ("cand", "T-MPC candidates (guidance_constraints/optimized_trajectories; LMPCC has none)"),
                           ("tracks", "/scot/tracks"), ("tmpc", "/doa_obstacles_tmpc"), ("gt", "ground truth")):
            if not getattr(run, key if key != "gt" else "gt_frames"):
                self._note_missing(topic)
        # fixed view
        pts = []
        if len(ts):
            m = (ts >= self.t0 - 1e-6) & (ts <= self.t1 + 1e-6)
            if m.any():
                pts.append(v[m][:, :2])
        if run.goal is not None:
            pts.append(np.array([[run.goal[0], run.goal[1]]]))
        if run.gt is not None:
            for a in run.gt.tr.values():
                mm = (a[:, 0] >= self.t0) & (a[:, 0] <= self.t1)
                if mm.any():
                    pts.append(a[mm][:, 1:3])
        for (cx, cy, sx, sy) in o.occluders:
            pts.append(np.array([[cx - sx / 2, cy - sy / 2], [cx + sx / 2, cy + sy / 2]]))
        for poly in o.occluder_polys:
            pts.append(np.asarray(poly, float).reshape(-1, 2))
        P = np.concatenate(pts) if pts else np.zeros((1, 2))
        self._fixed_bounds = (P[:, 0].min(), P[:, 0].max(), P[:, 1].min(), P[:, 1].max())
        r = self.layout.rects["bev"]
        self._bev_aspect = (r[2] * self.W) / (r[3] * self.H)
        self._set_bev_limits(None)

    def _set_bev_limits(self, center):
        ax = self.ax_bev
        if self.o.bev_mode == "robot" and center is not None:
            R = self.o.bev_range
            xl, yl = (center[0] - R * self._bev_aspect, center[0] + R * self._bev_aspect), (center[1] - R, center[1] + R)
        else:
            xl, yl = bev_limits(self._fixed_bounds, self._bev_aspect)
        ax.set_xlim(*xl)
        ax.set_ylim(*yl)
        ax.set_aspect("equal", adjustable="box")

    def _draw_bev(self, t, ctrl):
        run, o, ax = self.run, self.o, self.ax_bev
        self._clear("bev")
        arts = self._dyn["bev"]
        rb = run.robot_at(t)
        ts, v = run.odom.arr()
        if rb is not None:
            k = np.searchsorted(ts, t, side="right")
            self.path_line.set_data(v[:k, 0], v[:k, 1])
            self.robot_circ.center = (rb[0], rb[1])
            L = o.robot_radius * 1.8
            self.robot_head.set_data([rb[0], rb[0] + L * math.cos(rb[2])], [rb[1], rb[1] + L * math.sin(rb[2])])
            self._set_bev_limits((rb[0], rb[1]))
            if run.K is not None:
                T = run.tf_cam(t)
                if T is not None:
                    axis = T[:2, :] @ np.array([0, 0, 1.0, 0.0])
                    yaw = math.atan2(axis[1], axis[0])
                    cx, cy = T[0, 3], T[1, 3]
                else:
                    yaw, cx, cy = rb[2], rb[0], rb[1]
                # sensing range = axial depth z_max along the optical axis: the far edge is a straight line
                # perpendicular to the axis, the side rays are z_max / cos(a) long
                a, zmax = run.K.fov_half_angle(), 7.0
                rs = zmax / math.cos(a)
                self.fov_poly.set_xy(np.array([[cx, cy], [cx + rs * math.cos(yaw - a), cy + rs * math.sin(yaw - a)],
                                               [cx + zmax * math.cos(yaw), cy + zmax * math.sin(yaw)],
                                               [cx + rs * math.cos(yaw + a), cy + rs * math.sin(yaw + a)]]))
        # planner trajectory + candidates
        pf = run.latest("planned", t, 0.5)
        if pf is not None and pf.lines:
            best = max(pf.lines, key=lambda L: len(L[0]))[0]
            self.plan_line.set_data(best[:, 0], best[:, 1])
        else:
            self.plan_line.set_data([], [])
        for name, lw, alpha in (("guid", 0.8, 0.5), ("cand", 1.6, 0.9)):
            fr = run.latest(name, t, 0.5)
            if fr is not None and fr.lines:
                segs = [L[0] for L in fr.lines]
                cols = [L[1][:3] + (alpha,) for L in fr.lines]
                lc = LineCollection(segs, colors=cols, linewidths=lw, zorder=5)
                ax.add_collection(lc)
                arts.append(lc)
        # static channel: costmap lethal cells (black) and the decomp free-space polygons (one per drawn stage)
        cm = run.latest("costmap", t, 1.0)
        if cm is not None and len(cm[1]):
            sc = ax.scatter(cm[1][:, 0], cm[1][:, 1], s=6, marker="s", c="k", alpha=0.7, linewidths=0, zorder=3)
            arts.append(sc)
        fr = run.latest("free", t, 0.5)
        if fr is not None and fr.lines:
            lc = LineCollection([L[0] for L in fr.lines], colors=[(0.1, 0.6, 0.1, 0.6)] * len(fr.lines), linewidths=1.0, zorder=3)
            ax.add_collection(lc)
            arts.append(lc)
        # ground truth
        if run.gt is not None:
            ids, pos, vel, rad = run.gt.at(t)
            patches = [Circle((p[0], p[1]), r) for p, r in zip(pos, rad)]
            if patches:
                pc = PatchCollection(patches, facecolors=[(0.2, 0.2, 0.2, 0.15)], edgecolors=[(0, 0, 0, 0.9)],
                                     linewidths=1.2, zorder=4)
                ax.add_collection(pc)
                arts.append(pc)
            for i, p, vv in zip(ids, pos, vel):
                arts.append(ax.text(p[0], p[1], "g%d" % i, fontsize=7, ha="center", va="center", zorder=12, color="k"))
                arts.append(ax.annotate("", xy=(p[0] + vv[0], p[1] + vv[1]), xytext=(p[0], p[1]),
                                        arrowprops=dict(arrowstyle="->", color="k", lw=0.9), zorder=11))
            for i in ids:                                   # short trails
                a = run.gt.tr[int(i)]
                mm = (a[:, 0] <= t) & (a[:, 0] >= t - o.trail_s)
                if mm.sum() > 1:
                    arts.append(ax.plot(a[mm][:, 1], a[mm][:, 2], "-", color="k", lw=0.8, alpha=0.4, zorder=3)[0])
        # raw 3-D detections (odom)
        if run.boxes3d:
            bi = latest_index(run.ts_index("boxes3d"), t, 0.15)
            if bi is not None:
                tb, fid, xyz, _ = run.boxes3d[bi]
                T = run.tf.lookup(run.world_frame, fid or run.cam_frame, tb)
                if T is not None and len(xyz):
                    w = xyz @ T[:3, :3].T + T[:3, 3]
                    arts.append(ax.scatter(w[:, 0], w[:, 1], marker="x", s=36, c="#00a0b0", linewidths=1.2, zorder=10))
        # tracks
        tf_ = run.tracks_at(t, 0.5)
        track_ellipses, track_edges, pred_patches, pred_fc = [], [], [], []
        k1, kE = 1.0, chi2_radius_2d(1.0 - o.eps)
        n_modes = 0
        if tf_ is not None:
            for tr in tf_.tracks:
                col = track_color(tr.id)
                m, _ = tr.mean()
                n_modes += len(tr.weights)
                circ = Circle((m[0], m[1]), tr.radius, fc=col + (0.35,) if tr.mover else "none", ec=col,
                              lw=1.8 if tr.mover else 1.0, ls="-" if tr.status != 2 else ":", zorder=13)
                ax.add_patch(circ)
                arts.append(circ)
                for w_, x_, P_ in zip(tr.weights, tr.xs, tr.Ps):
                    ev, evec = np.linalg.eigh(0.5 * (P_[:2, :2] + P_[:2, :2].T))
                    ev = np.clip(ev, 0, None)
                    ang = math.degrees(math.atan2(evec[1, 1], evec[0, 1]))
                    for kk, ls in ((k1, "-"), (kE, "--")):
                        e = Ellipse((x_[0], x_[1]), 2 * kk * math.sqrt(ev[1]), 2 * kk * math.sqrt(ev[0]), angle=ang)
                        track_ellipses.append((e, col + (0.15 + 0.85 * float(w_),), ls))
                    if len(tr.weights) > 1:
                        arts.append(ax.text(x_[0], x_[1], "%.2f" % w_, fontsize=6.5, color=col, ha="center",
                                            va="center", zorder=16, weight="bold"))
                    arts.append(ax.annotate("", xy=(x_[0] + x_[2], x_[1] + x_[3]), xytext=(x_[0], x_[1]),
                                            arrowprops=dict(arrowstyle="-|>", color=col, lw=1.4,
                                                            alpha=0.3 + 0.7 * float(w_)), zorder=14))
                lab = "#%d r=%.2f%s" % (tr.id, tr.existence, " M" if tr.mover else "")
                if tr.episode_id >= 0:
                    lab += "\nep%d a=%.2f w=[%s]" % (tr.episode_id, tr.ambiguity_mass,
                                                     ",".join("%.2f" % w for w in tr.weights))
                arts.append(ax.text(m[0] + tr.radius + 0.05, m[1] + tr.radius + 0.05, lab, fontsize=6.5, color=col,
                                    zorder=17, va="bottom", bbox=dict(fc="white", ec="none", alpha=0.6, pad=0.5)))
        for e, fc, ls in track_ellipses:
            e.set_facecolor(fc if ls == "-" else "none")
            e.set_edgecolor(fc[:3] + (0.9,))
            e.set_linestyle(ls)
            e.set_linewidth(1.0)
            e.set_zorder(12)
            ax.add_patch(e)
            arts.append(e)
        # predictions sent to the planner
        pf = run.latest("tmpc", t, 0.3)
        n_pred = 0
        if pf is not None:
            for ob in pf.obstacles:
                col = track_color(ob.id)
                for mi, md in enumerate(ob.modes):
                    n = len(md.xy)
                    if n == 0:
                        continue
                    n_pred += 1
                    a0 = 0.15 + 0.7 * min(1.0, md.prob)
                    ls = "-" if mi == 0 else (0, (4, 2))
                    arts.append(ax.plot(md.xy[:, 0], md.xy[:, 1], ls=ls, color=col, lw=1.0 + 1.5 * min(1, md.prob),
                                        alpha=min(1.0, a0 + 0.2), zorder=9)[0])
                    for k in range(0, n, max(1, o.pred_every)):
                        fade = 1.0 - 0.6 * k / max(n - 1, 1)
                        e = Ellipse((md.xy[k, 0], md.xy[k, 1]), 2 * md.major[k], 2 * md.minor[k],
                                    angle=math.degrees(md.yaw[k]))
                        pred_patches.append(e)
                        pred_fc.append(col + (a0 * 0.45 * fade,))
                    arts.append(ax.text(md.xy[-1, 0], md.xy[-1, 1], "p=%.2f" % md.prob, fontsize=6.5, color=col,
                                        zorder=15))
        if pred_patches:
            pc = PatchCollection(pred_patches, facecolors=pred_fc, edgecolors=[c[:3] + (0.5,) for c in pred_fc],
                                 linewidths=0.5, zorder=8)
            ax.add_collection(pc)
            arts.append(pc)
        # status text
        lines = ["t=%6.2f s  frame %d/%d" % (self._rel(t), self._frame_i + 1, self.n_frames)]
        if ctrl.get("v") is not None:
            lines.append("cmd raw v=%.2f w=%.2f | gated v=%.2f w=%.2f" % ctrl["v"])
        if ctrl.get("mpc") is not None:
            lines.append("MPC solve=%.1f ms %s" % ctrl["mpc"])
        flags = []
        if ctrl.get("ok") is not None:
            flags.append("perception_ok=%d" % ctrl["ok"])
        if ctrl.get("stop") is not None:
            flags.append("safety_stop=%d" % ctrl["stop"])
        if flags:
            lines.append(" ".join(flags))
        lines.append("tracks=%d modes=%d pred_modes=%d" % (len(tf_.tracks) if tf_ else 0, n_modes, n_pred))
        self.info_txt.set_text("\n".join(lines))

    # ------------------------------------------------------------------ time series
    def _init_ts(self):
        run = self.run
        rel1 = self._rel(self.t1)
        rel0 = 0.0                      # time series show the full history from run start
        self.ts_axes = []
        rects = self.layout.ts_rects
        amb, exi, tt, nt, nm = track_series(run)
        self._amb = amb
        mt, mv = min_clearance_series(run, self.o.robot_radius)
        assoc = associate_tracks_to_gt(run) if run.gt is not None else {}
        self._assoc = assoc
        cr_t, cr_v = run.cmd_raw.arr()
        cg_t, cg_v = run.cmd.arr()
        st_t, st_v = run.status.arr()
        ok_t, ok_v = run.perception_ok.arr()
        sp_t, sp_v = run.safety_stop.arr()
        tm_t, tm_v = run.tracker_ms.arr()

        def mk(i, ylabel, sharex_first=None):
            ax = self.fig.add_axes(rects[i], sharex=sharex_first)
            ax.set_ylabel(ylabel, fontsize=7, labelpad=1)
            ax.tick_params(labelsize=6.5, pad=1)
            ax.grid(True, lw=0.3, alpha=0.5)
            ax.set_xlim(rel0, rel1)
            if i < len(rects) - 1:
                ax.tick_params(labelbottom=False)
            else:
                ax.set_xlabel("time since start [s]", fontsize=7, labelpad=0)
            cur = ax.axvline(rel0, color="k", lw=1.0)
            self.ts_axes.append(ax)
            return ax, cur

        self._ts_items = []     # (Line2D, t_rel, values)
        self._cursors = []

        self._ax_data = {}

        def add_line(ax, t, v, **kw):
            ln, = ax.plot([], [], **kw)
            self._ax_data.setdefault(ax, []).append(np.asarray(v, float).ravel())
            self._ts_items.append((ln, np.asarray(t) - run.t_start if len(t) else np.zeros(0), np.asarray(v)))
            return ln

        def nodata(ax, topic):
            self._empty_note(ax, "no data: " + topic)
            self._note_missing(topic)

        ax, c = mk(0, "v [m/s]")
        self._cursors.append(c)
        if len(cr_t) or len(cg_t):
            if len(cr_t):
                add_line(ax, cr_t, cr_v[:, 0], color="#1f77b4", lw=1.2, label="raw (/mpc/cmd_vel_raw)")
            if len(cg_t):
                add_line(ax, cg_t, cg_v[:, 0], color="#d62728", lw=1.0, label="gated (/cmd_vel)")
            ax.legend(fontsize=6, loc="upper right", ncol=2, framealpha=0.7)
        else:
            nodata(ax, "/cmd_vel or /jackal/cmd_vel")
        ax, c = mk(1, "w [rad/s]")
        self._cursors.append(c)
        if len(cr_t) or len(cg_t):
            if len(cr_t):
                add_line(ax, cr_t, cr_v[:, 1], color="#1f77b4", lw=1.2)
            if len(cg_t):
                add_line(ax, cg_t, cg_v[:, 1], color="#d62728", lw=1.0)
        else:
            nodata(ax, "/cmd_vel")
        ax, c = mk(2, "flags")
        self._cursors.append(c)
        ax.set_ylim(-0.2, 3.2)
        ax.set_yticks([0.4, 1.4, 2.4])
        ax.set_yticklabels(["MPC ok", "stop", "perc ok"], fontsize=6)
        any_flag = False
        for t_, v_, off, col in ((ok_t, ok_v, 2.0, "#2ca02c"), (sp_t, sp_v, 1.0, "#d62728")):
            if len(t_):
                any_flag = True
                ln = add_line(ax, t_, v_ * 0.8 + off, color=col, lw=1.4)
                ln.set_drawstyle("steps-post")
        if len(st_t):
            any_flag = True
            ln = add_line(ax, st_t, st_v[:, 1] * 0.8, color="#7f7f7f", lw=1.0)
            ln.set_drawstyle("steps-post")
        if not any_flag:
            nodata(ax, "/scot/perception_ok, /scot/safety_stop, /mpc/status")
        ax, c = mk(3, "min clearance to GT [m]")
        self._cursors.append(c)
        ax.axhline(0.0, color="r", lw=0.8)
        if len(mt):
            add_line(ax, mt, mv, color="#9467bd", lw=1.2)
            fin = mv[np.isfinite(mv)]
            if len(fin):
                ax.set_ylim(min(-0.2, fin.min() - 0.1), min(fin.max() + 0.2, 6.0))
        else:
            nodata(ax, "GT (/pedsim_simulator/simulated_agents or /obstacles)")
        ax, c = mk(4, "ambiguity mass a_C")
        self._cursors.append(c)
        ax.set_ylim(-0.03, 1.03)
        if amb:
            for i, (ta, va) in amb.items():
                add_line(ax, ta, va, color=track_color(i), lw=1.1)
            ax2 = ax.twinx()
            ax2.tick_params(labelsize=6.5, pad=1)
            ax2.set_ylabel("#modes", fontsize=7, labelpad=1)
            ln, = ax2.plot([], [], color="#777777", lw=1.0, ls="--", drawstyle="steps-post")
            self._ts_items.append((ln, tt - run.t_start, nm.astype(float)))
            ax2.set_ylim(0, max(2, int(nm.max()) + 1) if len(nm) else 2)
        else:
            nodata(ax, "/scot/tracks")
        ax, c = mk(5, "compute [ms]")
        self._cursors.append(c)
        if len(tm_t) or len(st_t):
            if len(tm_t):
                add_line(ax, tm_t, tm_v, color="#17becf", lw=1.0, label="tracker (/scot/tracker_ms)")
            if len(st_t):
                add_line(ax, st_t, st_v[:, 0], color="#ff7f0e", lw=1.0, label="MPC solve (/mpc/status)")
            ax.legend(fontsize=6, loc="upper right", ncol=2, framealpha=0.7)
        else:
            nodata(ax, "/scot/tracker_ms, /mpc/status")
        ax, c = mk(6, "track pos err [m]")
        self._cursors.append(c)
        ax, c2 = mk(7, "NEES (pos, 2 dof)")
        self._cursors.append(c2)
        ax_err, ax_nees = self.ts_axes[6], self.ts_axes[7]
        if assoc:
            for i, (ta, e, nees, gid) in assoc.items():
                add_line(ax_err, ta, e, color=track_color(i), lw=1.0)
                add_line(ax_nees, ta, nees, color=track_color(i), lw=1.0)
            ax_nees.axhline(5.99, color="r", lw=0.7, ls="--")
        else:
            nodata(ax_err, "GT + /scot/tracks (needed to match tracks)")
            nodata(ax_nees, "GT + /scot/tracks")
        # set_data does not autoscale: fix the y range from the full series (capped for outliers)
        fixed = {self.ts_axes[2], self.ts_axes[3], self.ts_axes[4]}
        caps = {self.ts_axes[6]: 3.0, self.ts_axes[7]: 200.0, self.ts_axes[5]: 1e9}
        for ax_, arrs in self._ax_data.items():
            if ax_ in fixed or not arrs:
                continue
            allv = np.concatenate(arrs)
            allv = allv[np.isfinite(allv)]
            if len(allv) == 0:
                continue
            lo, hi = float(allv.min()), min(float(allv.max()), caps.get(ax_, 1e9))
            if ax_ in (self.ts_axes[5], self.ts_axes[6], self.ts_axes[7]):
                lo = 0.0
            pad = 0.08 * max(hi - lo, 1e-3)
            ax_.set_ylim(lo - pad if lo != 0.0 else 0.0, hi + pad)

    def _draw_ts(self, t):
        tr = self._rel(t)
        for c in self._cursors:
            c.set_xdata([tr, tr])
        for ln, tt, vv in self._ts_items:
            if len(tt) == 0:
                continue
            k = int(np.searchsorted(tt, tr, side="right"))
            ln.set_data(tt[:k], vv[:k])

    # ------------------------------------------------------------------ frame
    def _ctrl(self, t):
        run = self.run
        d: dict = {}
        raw = run.cmd_raw.arr()
        gat = run.cmd.arr()

        def at(series, tq, col):
            ts, vs = series
            if len(ts) == 0:
                return float("nan")
            i = max(0, int(np.searchsorted(ts, tq, side="right")) - 1)
            return float(vs[i, col])

        if len(raw[0]) or len(gat[0]):
            r = (at(raw, t, 0), at(raw, t, 1), at(gat, t, 0), at(gat, t, 1))
            d["v"] = r
        st = run.status.arr()
        if len(st[0]):
            i = max(0, int(np.searchsorted(st[0], t, side="right")) - 1)
            d["mpc"] = (float(st[1][i, 0]), "ok" if st[1][i, 1] > 0.5 else "FAIL")
        for key in ("ok", "stop"):
            s = (run.perception_ok if key == "ok" else run.safety_stop).arr()
            if len(s[0]):
                i = max(0, int(np.searchsorted(s[0], t, side="right")) - 1)
                d[key] = int(s[1][i])
        return d

    def render(self, t: float, rgb_rec=None, depth_rec=None, index: int = 0) -> np.ndarray:
        self._frame_i = index
        self.title_txt.set_text("%s   t = %.2f s" % (self.o.title, self._rel(t)))
        if "rgb" in self.panels:
            self._draw_img("rgb", rgb_rec, t)
        if "depth" in self.panels:
            self._draw_img("depth", depth_rec, t)
        if "bev" in self.panels:
            self._draw_bev(t, self._ctrl(t))
        if "ts" in self.panels:
            self._draw_ts(t)
        self._write_footer()
        self.canvas.draw()
        buf = np.asarray(self.canvas.buffer_rgba())
        return np.ascontiguousarray(buf[:, :, :3])


# ---------------------------------------------------------------------- video output
class VideoSink:
    """mp4 writer. encoder: 'auto' (ffmpeg if on PATH, else cv2 mp4v, else a PNG sequence), 'ffmpeg', 'cv2', 'png'."""

    def __init__(self, path: str, fps: float, size: Tuple[int, int], encoder: str = "auto"):
        import os
        self.path, self.fps, self.size = path, fps, size
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self.n = 0
        self.kind = None
        self.proc = None
        self.cv = None
        self.png_dir = None
        order = {"auto": ["ffmpeg", "cv2", "png"]}.get(encoder, [encoder])
        err = []
        for k in order:
            try:
                getattr(self, "_open_" + k)()
                self.kind = k
                break
            except Exception as e:  # noqa: BLE001
                err.append("%s: %s" % (k, e))
        if self.kind is None:
            raise RuntimeError("no video encoder worked: " + "; ".join(err))
        self.skipped = err

    def _open_ffmpeg(self):
        exe = shutil.which("ffmpeg")
        if not exe:
            raise RuntimeError("ffmpeg not on PATH")
        enc = subprocess.run([exe, "-hide_banner", "-encoders"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             universal_newlines=True).stdout
        codec = next((c for c in ("libx264", "libopenh264", "mpeg4") if (" " + c + " ") in enc), None)
        if codec is None:
            raise RuntimeError("ffmpeg has no libx264/libopenh264/mpeg4 encoder")
        w, h = self.size
        cmd = [exe, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "%dx%d" % (w, h),
               "-r", "%g" % self.fps, "-i", "-", "-an", "-c:v", codec, "-pix_fmt", "yuv420p"]
        cmd += ["-crf", "20", "-preset", "veryfast"] if codec == "libx264" else ["-q:v", "4"]
        cmd += [self.path]
        self.codec = codec
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.PIPE)

    def _open_cv2(self):
        import cv2  # noqa: F401
        self.cv2 = cv2
        w, h = self.size
        self.cv = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*"mp4v"), self.fps, (w, h))
        if not self.cv.isOpened():
            raise RuntimeError("cv2.VideoWriter could not open " + self.path)
        self.codec = "mp4v"

    def _open_png(self):
        import os
        self.png_dir = os.path.splitext(self.path)[0] + "_frames"
        os.makedirs(self.png_dir, exist_ok=True)
        self.codec = "png"

    def write(self, rgb: np.ndarray):
        if self.kind == "ffmpeg":
            try:
                self.proc.stdin.write(rgb.tobytes())
            except BrokenPipeError:
                raise RuntimeError("ffmpeg died: " + self.proc.stderr.read().decode(errors="replace"))
        elif self.kind == "cv2":
            self.cv.write(self.cv2.cvtColor(rgb, self.cv2.COLOR_RGB2BGR))
        else:
            import os
            from PIL import Image
            Image.fromarray(rgb).save(os.path.join(self.png_dir, "frame_%05d.png" % self.n))
        self.n += 1

    def close(self) -> str:
        if self.kind == "ffmpeg":
            self.proc.stdin.close()
            rc = self.proc.wait()
            if rc != 0:
                raise RuntimeError("ffmpeg failed: " + self.proc.stderr.read().decode(errors="replace"))
            return "%s (ffmpeg/%s, %d frames @ %g fps)" % (self.path, self.codec, self.n, self.fps)
        if self.kind == "cv2":
            self.cv.release()
            return "%s (cv2/mp4v, %d frames @ %g fps)" % (self.path, self.n, self.fps)
        return "%s (PNG sequence, %d frames; encode with: ffmpeg -framerate %g -i %s/frame_%%05d.png -pix_fmt yuv420p out.mp4)" % (
            self.png_dir, self.n, self.fps, self.png_dir)
