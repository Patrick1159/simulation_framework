#!/usr/bin/env python3
"""bf_validate.py <run_dir> [--png OUT.png] [--json OUT.json]

Validation of a replayed run (no tuning): per system (dodt, fapp) from <run_dir>/baselines/{dodt,fapp}_native.csv and
<run_dir>/csv/{gt,camera_optical}.csv.
  tracks            unique track ids among PUBLISHED rows (DODT: dynamic boxes; FAPP: matched trackers)
  pub_rows          published rows (DODT rows are deduped consecutive-identical outputs; FAPP rows = matched trackers per callback)
  near_gt           fraction of published rows within 1 m of a GT pedestrian (GT interpolated to the row time)
  pos_err, vel_err  median / p90 of |track - GT| (position, velocity) over those rows (nearest GT ped within 1 m)
  speed_ratio       median(|v_track| / |v_gt|) over those rows with GT speed >= 0.3 m/s (units / sign sanity: ~1 means m/s)
  latency           per GT ped: first time a published row is within 1 m of it, relative to (a) bag start, (b) the first time the
                    ped is inside the camera FOV (|bearing| < 43.5 deg) at 0.7..6 m range
  fov_recall        fraction of GT-ped time in FOV at 0.7..6 m during which a published row lies within 1 m of the ped
                    (time-weighted on the GT grid, a row is held for 0.2 s for DODT / 0.2 s for FAPP: rows are event-like)
"""
import argparse
import csv
import json
import os

import numpy as np

HFOV = np.deg2rad(87.0)


def rd(path):
    return np.genfromtxt(path, delimiter=",", names=True)


def load_gt(run):
    g = rd(os.path.join(run, "csv", "gt.csv"))
    ids = np.unique(g["id"]).astype(int)
    return {i: g[g["id"] == i] for i in ids}


def interp(gt_i, t, key):
    return np.interp(t, gt_i["t"], gt_i[key])


def load_sys(run, name):
    p = os.path.join(run, "baselines", name + "_native.csv")
    if not os.path.exists(p):
        return None
    a = np.atleast_1d(rd(p))
    if a.size == 0 or a.dtype.names is None:
        return None
    if name == "fapp":
        a = a[a["matched"] == 1]
    return a


def pct(x, q):
    return float(np.percentile(x, q)) if len(x) else float("nan")


def analyse(run, name, gt, cam):
    a = load_sys(run, name)
    out = dict(system=name)
    if a is None or len(a) == 0:
        out.update(tracks=0, pub_rows=0)
        return out, a
    t0 = float(min(g["t"][0] for g in gt.values()))
    ids = sorted(gt)
    t = a["t"]
    D = np.stack([np.hypot(a["x"] - interp(gt[i], t, "x"), a["y"] - interp(gt[i], t, "y")) for i in ids], 1)
    j = D.argmin(1)
    dmin = D[np.arange(len(a)), j]
    near = dmin < 1.0
    gv = np.stack([[interp(gt[i], t, "vx"), interp(gt[i], t, "vy")] for i in ids], 0)  # (ped, 2, N)
    vgx, vgy = gv[j, 0, np.arange(len(a))], gv[j, 1, np.arange(len(a))]
    pe = dmin[near]
    ve = np.hypot(a["vx"] - vgx, a["vy"] - vgy)[near]
    spd_g = np.hypot(vgx, vgy)[near]
    spd_t = np.hypot(a["vx"], a["vy"])[near]
    mv = spd_g >= 0.3
    out.update(tracks=int(len(np.unique(a["track_id"]))), pub_rows=int(len(a)), near_gt=float(near.mean()),
               n_near=int(near.sum()), pos_err_med=pct(pe, 50), pos_err_p90=pct(pe, 90), vel_err_med=pct(ve, 50),
               vel_err_p90=pct(ve, 90), speed_ratio_med=float(np.median(spd_t[mv] / spd_g[mv])) if mv.any() else float("nan"),
               n_moving_near=int(mv.sum()), median_speed_all_pub=float(np.median(np.hypot(a["vx"], a["vy"]))))
    # latency + FOV recall
    lat = {}
    cam_t = cam["t"]
    for k, i in enumerate(ids):
        sel = near & (j == k)
        first = float(t[sel].min()) if sel.any() else None
        tg = gt[i]["t"]
        cx, cy, cyaw = (np.interp(tg, cam_t, cam[c]) for c in ("x", "y", "yaw"))
        dx, dy = gt[i]["x"] - cx, gt[i]["y"] - cy
        rng = np.hypot(dx, dy)
        brg = np.abs((np.arctan2(dy, dx) - cyaw + np.pi) % (2 * np.pi) - np.pi)
        vis = (rng >= 0.7) & (rng <= 6.0) & (brg < HFOV / 2) & (tg >= cam_t[0]) & (tg <= cam_t[-1])
        tv = float(tg[vis].min()) if vis.any() else None
        # fov recall: GT sample covered if a row within 1 m of this ped exists in [t-0.2, t+0.2]
        rows_t = np.sort(t[sel])
        cov = np.zeros(len(tg), bool)
        if len(rows_t):
            idx = np.searchsorted(rows_t, tg)
            lo = rows_t[np.clip(idx - 1, 0, len(rows_t) - 1)]
            hi = rows_t[np.clip(idx, 0, len(rows_t) - 1)]
            cov = (np.abs(tg - lo) <= 0.2) | (np.abs(tg - hi) <= 0.2)
        lat[str(i)] = dict(first_pub_after_start=None if first is None else first - t0,
                           first_in_fov=None if tv is None else tv - t0,
                           latency_from_first_fov=None if (first is None or tv is None) else first - tv,
                           fov_time_s=float(vis.sum() * np.median(np.diff(tg))) if len(tg) > 1 else 0.0,
                           fov_recall=float(cov[vis].mean()) if vis.any() else None)
    out["latency"] = lat
    return out, a


def png(run, gt, cam, res, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    names = ["dodt", "fapp"]
    fig, axs = plt.subplots(len(names), 1, figsize=(14, 4.2 * len(names)), squeeze=False)
    for ax, nm in zip(axs[:, 0], names):
        for i, g in gt.items():
            ax.plot(g["x"], g["y"], "-", lw=1.5, label="GT %d" % i)
            ax.plot(g["x"][0], g["y"][0], "o", ms=4, color=ax.lines[-1].get_color())
        ax.plot(cam["x"], cam["y"], "k--", lw=1, label="robot")
        a = load_sys(run, nm)
        if a is not None and len(a):
            sc = ax.scatter(a["x"], a["y"], c=a["track_id"] % 20, cmap="tab20", s=7, alpha=0.8, zorder=3)
            ax.set_title("%s published rows (n=%d, colour = track id mod 20)" % (nm.upper(), len(a)))
        else:
            ax.set_title("%s: no published rows" % nm.upper())
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right", fontsize=7, ncol=4)
        ax.set_xlabel("x [m] (map)")
        ax.set_ylabel("y [m]")
    fig.suptitle(os.path.basename(run))
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def diag(run, name):
    p = os.path.join(run, "baselines", name + "_diag.txt")
    d = {}
    if os.path.exists(p):
        for l in open(p):
            k, _, v = l.partition(" ")
            d[k] = float(v)
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--png")
    ap.add_argument("--json")
    a = ap.parse_args()
    run = a.run.rstrip("/")
    gt = load_gt(run)
    cam = rd(os.path.join(run, "csv", "camera_optical.csv"))
    res = {}
    for nm in ("dodt", "fapp"):
        res[nm], _ = analyse(run, nm, gt, cam)
        res[nm]["diag"] = diag(run, nm)
    if a.png:
        png(run, gt, cam, res, a.png)
    if a.json:
        json.dump(res, open(a.json, "w"), indent=1)
    print("== %s" % run)
    for nm in ("dodt", "fapp"):
        r = res[nm]
        print("%s: tracks=%s pub_rows=%s near_gt=%s pos_err med/p90=%s/%s vel_err med/p90=%s/%s speed_ratio=%s" % (
            nm, r.get("tracks"), r.get("pub_rows"), "%.3f" % r["near_gt"] if "near_gt" in r else "-",
            "%.2f" % r["pos_err_med"] if "pos_err_med" in r else "-", "%.2f" % r["pos_err_p90"] if "pos_err_p90" in r else "-",
            "%.2f" % r["vel_err_med"] if "vel_err_med" in r else "-", "%.2f" % r["vel_err_p90"] if "vel_err_p90" in r else "-",
            "%.2f" % r["speed_ratio_med"] if "speed_ratio_med" in r else "-"))
        for i, l in r.get("latency", {}).items():
            f = lambda v: "-" if v is None else "%.2f" % v
            print("    GT %s: first_pub %s s after start | first FOV %s | latency from FOV %s | fov_time %.1fs recall %s" % (
                i, f(l["first_pub_after_start"]), f(l["first_in_fov"]), f(l["latency_from_first_fov"]), l["fov_time_s"],
                f(l["fov_recall"])))
        if r["diag"]:
            print("    diag", {k: v for k, v in r["diag"].items()})


if __name__ == "__main__":
    main()
