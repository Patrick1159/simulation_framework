"""Review material for the motion library: top-down PNG of one episode (colour = script time) and the label / survivability table.

    python -m scot_bench.motion_review OUT_DIR --maps-root <dir> [--maps ...] [--seeds 1 2 3] [--scene-dir DIR]

PNG: free map space (grey), occluders, robot nominal path (black, start circle, goal star), every pedestrian as a line coloured by script time
(viridis, pre-roll included), open circle = pre-go position (held, invisible), squares = designed dwells (conversation / hesitation; label = seconds),
triangles = turns >= 45 deg, bar marker = turn-back reversal, id + primitive at the pre-go point.
"""
import argparse
import math
import os

import numpy as np
import yaml


def plot_episode(scene: dict, occ, path: str):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    from .scenario import scenario_from_dict
    from .trajectory import build_trajectories
    scn = scenario_from_dict(scene)
    trajs = build_trajectories(scn, with_pre_roll=True)
    fig, ax = plt.subplots(figsize=(9, 8))
    x0, x1, y0, y1 = occ.bounds()
    ax.imshow(~occ.free, extent=(x0, x1, y0, y1), cmap="Greys", origin="upper", vmin=0, vmax=1.6, alpha=0.9)
    pts = [np.array(scene["robot"]["start"][:2]), np.array(scene["robot"]["goal"])]
    for tr in trajs.values():
        pts += [tr.xy.min(0), tr.xy.max(0)]
    P = np.array(pts)
    pad = 1.5
    ax.set_xlim(P[:, 0].min() - pad, P[:, 0].max() + pad)
    ax.set_ylim(P[:, 1].min() - pad, P[:, 1].max() + pad)
    for o in scene.get("occluders", []):
        ax.fill(*np.array(o["polygon"]).T, color="tab:brown", alpha=0.8)
    s, g = np.array(scene["robot"]["start"][:2]), np.array(scene["robot"]["goal"])
    ax.plot([s[0], g[0]], [s[1], g[1]], "k-", lw=2.5, zorder=5, label="robot nominal path")
    ax.plot(*s, "ko", ms=9, zorder=6)
    ax.plot(*g, "k*", ms=14, zorder=6)
    tmin = min(float(tr.t[0]) for tr in trajs.values())
    tmax = float(scn.duration)
    norm = plt.Normalize(tmin, tmax)
    meta = {p.id: p.trajectory.get("meta", {}) for p in scn.pedestrians}
    for pid, tr in trajs.items():
        seg = np.stack([tr.xy[:-1], tr.xy[1:]], 1)
        lc = LineCollection(seg, array=tr.t[:-1], cmap="viridis", norm=norm, linewidths=2.2, zorder=3)
        ax.add_collection(lc)
        ax.plot(*tr.xy[0], "o", mfc="none", mec="r", ms=9, zorder=4)
        tag = "/".join(meta[pid].get("tags", [])) or "?"
        ax.annotate("%d %s" % (pid, tag), tr.xy[0], fontsize=7, color="r", xytext=(4, 4), textcoords="offset points", zorder=7)
        for a, b, kind in meta[pid].get("dwells", []):
            k = int(np.argmin(np.abs(tr.t - (a + b) / 2)))
            if kind == "reverse":
                ax.plot(*tr.xy[k], "|", color="m", ms=14, mew=3, zorder=6)
            elif kind == "dwell":
                ax.plot(*tr.xy[k], "s", color="orange", ms=8, mec="k", zorder=6)
                ax.annotate("%.1fs" % (b - a), tr.xy[k], fontsize=7, xytext=(5, -9), textcoords="offset points", zorder=7)
            else:
                ax.plot(*tr.xy[k], "v", color="c", ms=6, mec="k", zorder=6)
        for tn in meta[pid].get("turns", []):
            if tn["inplace"] or tn["angle_deg"] < 45:
                continue
            k = int(np.argmin(np.abs(tr.t - tn["t"])))
            ax.plot(*tr.xy[k], "^", color="lime", ms=7, mec="k", zorder=6)
    cb = fig.colorbar(plt.cm.ScalarMappable(norm=norm, cmap="viridis"), ax=ax, shrink=0.7)
    cb.set_label("script time [s] (GO = 0, negative = pre-roll)")
    lab, sv = scene["labels"], scene["survivability"]
    ax.set_title("%s   S %.2f s, difficulty %.2f/10, encounters %d\n%s\nFrancis %s" % (
        scene["scenario_id"], sv["S"], sv["difficulty_0_10"], lab["encounters_robot"], " ".join(scene["library"]["primitives"]),
        {k: v for k, v in lab["francis"].items() if v}), fontsize=8)
    ax.set_aspect("equal")
    ax.grid(alpha=0.2)
    fig.tight_layout()
    fig.savefig(path, dpi=80)
    plt.close(fig)


def table_row(scene: dict) -> str:
    l, sv = scene["labels"], scene["survivability"]
    fr = l["francis"]
    return "| %s | %d | %s | %d | %s | %s | %d / %d / %d | %d | %.2f | %.2f | %.2f |" % (
        scene["scenario_id"], l["n_ped"], " ".join("%s%d" % (k, v) for k, v in sorted(l["primitive_counts"].items())), l["tracker_loading_peds"],
        " ".join("%s %d" % (k.replace("_", " "), v) for k, v in fr.items() if v) or "-",
        " ".join("%s %d" % (k, v) for k, v in l["euro_ncap"].items() if v) or "-", l["turns_ge45"], l["stops"], l["turn_backs"],
        l["pairs"]["cross"] + l["pairs"]["follow"] + l["pairs"]["group"], l["occlusion_fraction"], sv["S"], sv["difficulty_0_10"])


HEADER = ("| scene | peds | primitives | tracker-loading peds | Francis (encounters) | Euro NCAP | turns>=45 / stops / turn-backs | pairs | occlusion frac | S [s] | difficulty |\n"
          "|-|-|-|-|-|-|-|-|-|-|-|")


def main():
    from .motion_episode import dump_episode, sample_episode
    from .survivability import load_map
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--maps-root", required=True)
    ap.add_argument("--maps", nargs="+", default=["map_empty", "arena_rooms1", "arena_hospital_small", "arena_corridor"])
    ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3])
    ap.add_argument("--scene-dir", default=None, help="also write the scene yamls here")
    ap.add_argument("--replot", default=None, help="re-draw from the scene yamls in this directory instead of sampling")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rows = []
    if a.replot:
        for f in sorted(os.listdir(a.replot)):
            sc = yaml.safe_load(open(os.path.join(a.replot, f)))
            plot_episode(sc, load_map(sc["arena"]["map"], a.maps_root), os.path.join(a.out, sc["scenario_id"] + ".png"))
            rows.append(table_row(sc))
        open(os.path.join(a.out, "labels_table.md"), "w").write(HEADER + "\n" + "\n".join(rows) + "\n")
        return
    for mp in a.maps:
        occ = load_map(mp, a.maps_root)
        for sd in a.seeds:
            try:
                ep = sample_episode(mp, sd, a.maps_root)
            except RuntimeError as e:
                rows.append("| %s seed %d | FAILED: %s |" % (mp, sd, str(e)[:200]))
                print(rows[-1])
                continue
            sc = yaml.safe_load(open(dump_episode(ep, a.scene_dir or os.path.join(a.out, "scenes"))))
            plot_episode(sc, occ, os.path.join(a.out, sc["scenario_id"] + ".png"))
            rows.append(table_row(sc))
            print(rows[-1])
    open(os.path.join(a.out, "labels_table.md"), "w").write(HEADER + "\n" + "\n".join(rows) + "\n")


if __name__ == "__main__":
    main()
