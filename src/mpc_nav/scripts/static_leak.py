"""ROS-free measurement of the static-channel leak of pedestrian body points (used by static_points_filter.py, unit tested in test/test_static_leak.py).

Leak = non-ground points that are within `leak_radius` (0.7 m) of a ground-truth pedestrian and still pass the filter, i.e. points of a body that reach the
static costmap as an obstacle although the pedestrian is (or should be) exported to the dynamic channel. Pure bookkeeping: nothing here changes the cloud.
"""
import numpy as np


def near_any(xy, centres, radius):
    """Mask of the rows of xy (n,2) within `radius` of any of centres (m,2)."""
    xy, centres = np.asarray(xy, float).reshape(-1, 2), np.asarray(centres, float).reshape(-1, 2)
    if xy.shape[0] == 0 or centres.shape[0] == 0:
        return np.zeros(xy.shape[0], bool)
    d2 = ((xy[:, None, :] - centres[None, :, :]) ** 2).sum(axis=2)
    return (d2 <= radius * radius).any(axis=1)


def leak_counts(world_xy, removed_new, removed_old, gt_xy, centres, cam_xy, leak_radius=0.7, align_gate=1.5, known_static=None, export_gate=1.0):
    """world_xy (n,2): all non-ground points of the cloud in the track frame; removed_new / removed_old (n,) bool: the points the new / the old
    footprint rule removes; gt_xy (g,2): GT pedestrian positions at the cloud stamp; centres (m,2): the exported footprint centres at the cloud stamp;
    cam_xy: camera position. Returns dict(n_in, n_in_near_all, n_in_near, n_leak, n_leak_old_rule, n_leak_exported, n_leak_unexported, leak_min_cam_dist, n_gt, n_centres, align_err_mean, align_err_max);
    align_err = distance from each GT pedestrian to its nearest exported centre, over the GT pedestrians that have one within `align_gate` m.
    known_static: optional bool (n,) mask of the points that lie on the KNOWN static world (walls, racks, clutter): they are excluded from every count
    (a wall 0.6 m from a pedestrian is not a leak of the pedestrian); n_in_near_all counts them. n_leak_exported / n_leak_unexported split n_leak by whether
    the nearest GT pedestrian of the point has an exported centre within `export_gate` m (leak although exported = radius / alignment; unexported = the
    pedestrian is not in the dynamic channel at that moment: outside the view, occluded, or the track message is still on its way)."""
    world_xy = np.asarray(world_xy, float).reshape(-1, 2)
    gt_xy = np.asarray(gt_xy, float).reshape(-1, 2)
    centres = np.asarray(centres, float).reshape(-1, 2)
    near_all = near_any(world_xy, gt_xy, leak_radius)
    ks = np.zeros(world_xy.shape[0], bool) if known_static is None else np.asarray(known_static, bool)
    near = near_all & ~ks
    leak = near & ~np.asarray(removed_new, bool)
    leak_old = near & ~np.asarray(removed_old, bool)
    out = dict(n_in=int(world_xy.shape[0]), n_in_near_all=int(near_all.sum()), n_in_near=int(near.sum()), n_leak=int(leak.sum()), n_leak_old_rule=int(leak_old.sum()),
               n_leak_exported=0, n_leak_unexported=0,
               leak_min_cam_dist=float("inf"), n_gt=int(gt_xy.shape[0]), n_centres=int(centres.shape[0]),
               align_err_mean=float("nan"), align_err_max=float("nan"))
    if leak.any():
        if gt_xy.shape[0]:
            dg = np.hypot(world_xy[leak][:, None, 0] - gt_xy[None, :, 0], world_xy[leak][:, None, 1] - gt_xy[None, :, 1])
            nearest = dg.argmin(axis=1)
            if centres.shape[0]:
                has = np.hypot(gt_xy[:, None, 0] - centres[None, :, 0], gt_xy[:, None, 1] - centres[None, :, 1]).min(axis=1) <= export_gate
            else:
                has = np.zeros(gt_xy.shape[0], bool)
            out["n_leak_exported"] = int(has[nearest].sum())
            out["n_leak_unexported"] = int((~has[nearest]).sum())
        out["leak_min_cam_dist"] = float(np.hypot(*(world_xy[leak] - np.asarray(cam_xy, float)[:2]).T).min())
    if centres.shape[0] and gt_xy.shape[0]:
        e = np.hypot(gt_xy[:, None, 0] - centres[None, :, 0], gt_xy[:, None, 1] - centres[None, :, 1]).min(axis=1)
        e = e[e <= align_gate]
        if e.size:
            out["align_err_mean"], out["align_err_max"] = float(e.mean()), float(e.max())
    return out


class GtBuffer:
    """Time-ordered GT pedestrian positions {id: (x, y)}; at(t) interpolates linearly (ids present in both bracketing samples), None outside the buffer."""
    def __init__(self, span=2.0):
        self.span, self.s = float(span), []

    def add(self, t, d):
        if self.s and t <= self.s[-1][0]:
            return
        self.s.append((t, d))
        while len(self.s) > 2 and t - self.s[0][0] > self.span:
            self.s.pop(0)

    def at(self, t):
        s = self.s
        if not s or t < s[0][0] - 1e-9 or t > s[-1][0] + 1e-9:
            return None
        for k in range(len(s) - 1):
            (t0, a), (t1, b) = s[k], s[k + 1]
            if t0 <= t <= t1:
                f = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
                return {i: (a[i][0] + f * (b[i][0] - a[i][0]), a[i][1] + f * (b[i][1] - a[i][1])) for i in a if i in b}
        return dict(s[-1][1])
