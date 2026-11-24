#!/usr/bin/env python3
"""Task 1: offline export-level replay.  usage: export_levels.py [--kappa 2.0] [--stride 2]

For every run of runs_all.txt: replay/<run>.csv.modes.csv (track_replay_modes output, GLRT tracker, code/DOA state of
this laptop clone) -> export through scot_bridge at every level -> per-frame and per-track-frame tables in out/export_<run>.npz.
Definitions: pilot_lib.py docstring.  Frames: every replay frame for the counts; the (expensive) areas every `stride`-th frame.
"""
import json
import math
import os
import pickle
import sys
from multiprocessing import Pool

import numpy as np

import pilot_lib as L

OUT = os.path.join(L.OUTDIR, "out")
os.makedirs(OUT, exist_ok=True)


def one_run(args):
    name, csvdir, kappa, stride = args
    fl, base, fr = L.load_replay(name)
    gt = L.load_gt_arrays(csvdir)
    label = L.label_tracks(base, gt)
    events = L.run_events(csvdir)
    wins = L.event_windows(events)
    ev_ranges = [(e.t - 1.0, (e.t_separate if e.t_separate is not None else e.t + 2.0) + 3.0) for e in events]
    cam = np.genfromtxt(os.path.join(csvdir, "camera.csv"), delimiter=",", names=True)
    by_t = {round(f["t"] * 1000): f for f in fl}
    frame_rows, track_rows = [], []
    for fi, t in enumerate(fr["t"]):
        f = by_t.get(round(t * 1000), dict(t=t, tracks=[]))
        near = any(a <= t <= b for a, b in ev_ranges)
        do_area = (fi % stride == 0)
        rxy = (float(np.interp(t, cam["t"], cam["x"])), float(np.interp(t, cam["t"], cam["y"])))
        for lv in L.LEVELS:
            ex = L.export_frame(f["tracks"], t, lv, kappa)
            n_ps, n_trk, ell_c, ell_p = 0, 0, [], []
            for tr, spec in ex:
                kept, m_in = L.spec_kept(spec)
                n_ps += len(kept)
                n_trk += 1
                pid = label.get(tr["id"])
                ph = L.phase_of(wins, pid, t) if pid is not None else "-"
                cls = "ped_enc" if (pid is not None and ph != "non") else ("ped_other" if pid is not None else "other")
                probs = [m["prob"] for m in spec["modes"]]
                dropped_mass = float(sum(p for h, p in enumerate(probs) if h not in [k[0] for k in kept]))
                maj6 = max([math.sqrt(k[2]) * spec["modes"][k[0]]["steps"][-1][3] for k in kept], default=0.0)
                track_rows.append((fi, t, lv, tr["id"], cls, -1 if pid is None else pid, len(tr["modes"]), len(spec["modes"]), len(kept),
                                   dropped_mass, tr["r"], maj6, tr["episode"], tr["amb"]))
                if do_area:
                    ell_c.append(L.kept_ellipses(spec))
                    ell_p.append(L.kept_ellipses(spec, radii=L.R_OBS + L.R_ROBOT))
            a_c = L.union_area(np.vstack(ell_c)) if (do_area and ell_c) else (0.0 if do_area else float("nan"))
            a_p = L.union_area(np.vstack(ell_p)) if (do_area and ell_p) else (0.0 if do_area else float("nan"))
            # slot budget as the adapter applies it (only matters when n_ps > max_obstacles)
            dropped_tracks = 0
            if n_ps > L.MAX_OBST:
                specs = [s for _, s in ex]
                _k, dropped_tracks, _ = L.sb.select_tracks(specs, L.EPS, L.MAX_OBST, rxy, 1.5, L.DT, L.R_OBS + L.R_ROBOT, "topk_nearest")
            frame_rows.append((fi, t, lv, n_ps, n_trk, a_c, a_p, near, dropped_tracks))
    res = dict(name=name, label=label, n_events=len(events),
               events=[dict(a=e.ped_a, b=e.ped_b, t=e.t, off=e.lateral_offset, ang=e.angle_deg, tsep=e.t_separate,
                            dec=e.decision_relevant, ttr=e.min_ttr, both_fov=e.both_in_fov) for e in events],
               frame_rows=frame_rows, track_rows=track_rows, n_frames=len(fr["t"]))
    pickle.dump(res, open(os.path.join(OUT, "export_%s.pkl" % name), "wb"))
    return name


if __name__ == "__main__":
    kappa = 2.0
    stride = 2
    a = sys.argv[1:]
    if "--kappa" in a:
        kappa = float(a[a.index("--kappa") + 1])
    if "--stride" in a:
        stride = int(a[a.index("--stride") + 1])
    jobs = [(n, p.strip(), kappa, stride) for n, p in L.read_runs()]
    with Pool(int(os.environ.get("NPROC", "6"))) as pool:
        for n in pool.imap_unordered(one_run, jobs):
            print("done", n, flush=True)
