import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fs_eval as fe  # noqa: E402

DT = 0.1


def stamps(t0, t1, dt=DT):
    n = int(round((t1 - t0) / dt))
    return [round(t0 + k * dt, 6) for k in range(n + 1)]


def write_csv(path, header, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as fh:
        fh.write(",".join(header) + "\n")
        for r in rows:
            fh.write(",".join(repr(float(v)) if not isinstance(v, str) else v for v in r) + "\n")


def make_run(tmp, name, mode, movers=None, gt=None, t_go=0.0, t_end=5.0, metrics=None, extra=None, stale=False,
             valid=True, cam_yaw=0.0):
    """movers: dict stamp -> list of (track_id, x, y); gt: dict id -> function t -> (x, y) or None.
    extra: csv name -> (header, rows). Layout as on omen: <root>/data/<scene>/scot_v2/run_1/csv."""
    root = os.path.join(str(tmp), name)
    d = os.path.join(root, "data", "scene", "scot_v2", "run_1")
    csvd = os.path.join(d, "csv")
    movers = movers or {}
    rows = []
    for t in stamps(t_go, t_end):
        ms = movers.get(t)
        if not ms:
            rows.append([t, -1, -1, 0.0] + [float("nan")] * 20 + [0.0])
            continue
        for (tid, x, y) in ms:
            for mi, w in enumerate((0.6, 0.4)):
                rows.append([t, tid, mi, w, x, y] + [0.0] * 18 + [1.0])
    write_csv(os.path.join(csvd, "tracker.csv"),
              ["t", "track_id", "mode_idx", "weight", "x0", "x1"] + ["x%d" % i for i in range(2, 4)] +
              ["P%d" % i for i in range(16)] + ["existence"], rows)
    grows = []
    for pid, fn in (gt or {"1": lambda t: (50.0, 50.0)}).items():
        for t in stamps(t_go, t_end):
            p = fn(t)
            if p is not None:
                grows.append([t, float(pid), p[0], p[1], 0.0, 0.0])
    write_csv(os.path.join(csvd, "gt.csv"), ["t", "id", "x", "y", "vx", "vy"], grows)
    write_csv(os.path.join(csvd, "camera_optical.csv"), ["t", "x", "y", "yaw", "z", "pitch"],
              [[t, 0.0, 0.0, cam_yaw, 0.3, 0.0] for t in stamps(t_go, t_end)])
    for fn, (hdr, r) in (extra or {}).items():
        write_csv(os.path.join(csvd, fn), hdr, r)
    m = {"t_go": t_go, "valid": valid, "cruise_speed_mps": 0.5, "path_length_m": 10.0, "goal_success": 1,
         "collision_events_ped": 0, "collision_events_static": 0, "min_clearance_ped_m": 1.0,
         "mpc_success_frac": 0.9, "scot_tracker_ms_mean": 0.5}
    m.update(metrics or {})
    with open(os.path.join(d, "planning_metrics.json"), "w") as fh:
        json.dump(m, fh)
    if mode:
        with open(os.path.join(root, "fs_mode.txt"), "w") as fh:
            fh.write(mode + "\n")
    if stale:
        with open(os.path.join(root, "STALE_OVERLAY"), "w") as fh:
            fh.write("STALE_OVERLAY\n")
    return root


def summary_of(root):
    r = fe.Run(root)
    assert r.d is not None
    return fe.RunData(r).summary()


# ---------------------------------------------------------------------------------------------------------- (a)
def test_wall_track_five_false_seconds(tmp_path):
    wall = {t: [(7, 0.6 * t, -2.25)] for t in stamps(0.0, 5.0)}   # 0.6 m/s along the wall, ped far away
    root = make_run(tmp_path, "wall", "shadow", movers=wall)
    s = summary_of(root)
    assert abs(s["F"] - 5.0) < 1e-9          # 51 frames, last frame has no successor -> 50 * 0.1 s


def test_track_near_pedestrian_is_not_false(tmp_path):
    # the pedestrian walks with the track (0.3 m apart) for the whole run -> no false seconds
    ped = lambda t: (0.6 * t, -2.0)        # noqa: E731
    tr = {t: [(7, 0.6 * t, -2.3)] for t in stamps(0.0, 5.0)}
    s = summary_of(make_run(tmp_path, "near", "shadow", movers=tr, gt={"1": ped}))
    assert s["F"] == 0.0
    # 1.2 m away -> false
    tr2 = {t: [(7, 0.6 * t, -3.2)] for t in stamps(0.0, 5.0)}
    s2 = summary_of(make_run(tmp_path, "far", "shadow", movers=tr2, gt={"1": ped}))
    assert abs(s2["F"] - 5.0) < 1e-9


def test_frame_duration_is_capped(tmp_path):
    # a 2 s gap in the stamps counts 0.2 s, not 2 s
    tr = {0.0: [(1, 0.0, -3.0)], 0.1: [(1, 0.1, -3.0)]}
    root = make_run(tmp_path, "gap", "shadow", movers=tr, t_end=0.1)
    # append a later frame far away in time by extending tracker.csv by hand
    with open(os.path.join(root, "data/scene/scot_v2/run_1/csv/tracker.csv"), "a") as fh:
        fh.write(",".join(["2.1", "-1", "-1", "0.0"] + ["nan"] * 20 + ["0.0"]) + "\n")
    s = summary_of(root)
    assert abs(s["F"] - (0.1 + 0.2)) < 1e-9


# ------------------------------------------------------------------------------------------------------- (b), (c)
def ped_late(t):
    return (20.0, 0.0) if t < 0.95 else (5.0, 0.0)      # in FOV (depth 5 m, bearing 0) from t = 1.0


def test_latency_and_coverage_fraction(tmp_path):
    movers = {t: [(3, 5.0, 0.0)] for t in stamps(1.4, 3.0)}
    root = make_run(tmp_path, "lat", "shadow", movers=movers, gt={"1": ped_late}, t_end=3.0)
    s = summary_of(root)
    assert s["n_in_fov"] == 21 and s["n_covered"] == 17          # t = 1.0 .. 3.0 in FOV, covered from 1.4
    assert abs(s["n_covered"] / s["n_in_fov"] - 17 / 21) < 1e-12
    assert abs(s["lat"][1]["lat"] - 0.4) < 1e-6
    assert s["lat"][1]["run1s"] is True


def test_never_covered_latency_inf_and_median(tmp_path):
    root = make_run(tmp_path, "never", "shadow", movers={}, gt={"1": ped_late}, t_end=3.0)
    s = summary_of(root)
    assert s["lat"][1]["lat"] == float("inf") and s["n_covered"] == 0
    # pooled median: inf ranks last
    mk = lambda lat: {"lat": {("e", 0): {"lat": lat, "run1s": True}}}       # noqa: E731
    p = {"F": 0, "n_in_fov": 1, "n_covered": 0, "lat": {("e", i): {"lat": v, "run1s": True}
                                                         for i, v in enumerate([0.4, 1.0, float("inf")])}}
    summ = {"e": {"F": 0.0, "n_in_fov": 3, "n_covered": 0, "lat": {i: {"lat": v, "run1s": True}
                                                                    for i, v in enumerate([0.4, 1.0, float("inf")])}}}
    pooled = fe.pool(summ)
    assert pooled["lat_median"] == 1.0
    summ2 = {"e": {"F": 0.0, "n_in_fov": 1, "n_covered": 0, "lat": {0: {"lat": float("inf"), "run1s": True}}}}
    assert fe.pool(summ2)["lat_median"] == float("inf")
    assert fe.verdict_c(float("inf"), float("inf")) == "inconclusive"
    assert fe.verdict_c(1.0, float("inf")) == "not met"
    assert fe.verdict_c(float("inf"), 1.0) == "met"
    assert fe.verdict_c(1.0, 1.2) == "met" and fe.verdict_c(1.0, 1.21) == "not met"
    del mk, p


def test_verdict_rules():
    assert fe.verdict_a(10.0, 2.0)[0] == "met"
    assert fe.verdict_a(10.0, 2.1)[0] == "not met"
    assert fe.verdict_a(0.0, 0.0)[0] == "inconclusive"
    assert fe.verdict_b(0.5, 0.5, False) == "met"
    assert fe.verdict_b(0.5, 0.5, True) == "not met"
    assert fe.verdict_b(0.5, 0.6, True) == "met"
    assert fe.verdict_b(0.5, 0.49, None) == "not met"


# ----------------------------------------------------------------------------------------------------- diagnosis
TD_HDR = fe.TD_COLS.replace(" ", "").split(",")


def td_row(t, tid, x, y, **kw):
    d = dict(t=t, track_id=tid, status=2, confirmed=1, mover=0, x=x, y=y, vx=0, vy=0, existence=1, updated=1, det_id=-1,
             censored=0, glrt_valid=1, glrt_n=20, glrt_T=3.0, glrt_speed=0.0, fs_lambda=0.0, T_comb=3.0, on_count=0,
             off_count=0, sig_used=0, sig_alt=0, fs_label=0, fs_n_vox=0, fs_n_free=0, fs_n_prior=0, fs_n_self=0,
             fs_n_unknown=0, radius=0.3, age=1.0, fs_mode=1, episode_id=-1)
    d.update(kw)
    return [d[h] for h in TD_HDR]


DET_HDR = ["t", "det_id", "cx", "cy", "cz", "x", "y", "z", "width", "height", "thickness", "u_min", "u_max", "v_min",
           "v_max", "img_w", "img_h", "box_from_2d"]


def det_row(t, did, x, y):
    return [t, did, 0, 0, 0, x, y, 1.0, 0.5, 1.7, 0.3, 0, 1, 0, 1, 640, 480, 1]


def test_category_assignment_c0_c1w_c2b(tmp_path):
    peds = {"1": lambda t: (3.0, 0.0), "2": lambda t: (4.0, 2.0), "3": lambda t: (5.0, -2.0)}
    ts = stamps(2.0, 3.0)
    det, td = [], []
    for t in ts:
        det.append(det_row(t, 0, 9.0, 9.0))               # far from everybody: ped 1 has no detection
        det.append(det_row(t, 7, 4.1, 2.0))               # near ped 2
        det.append(det_row(t, 8, 5.1, -2.0))              # near ped 3
        td.append(td_row(t, 90, 6.0, -4.5, updated=1, det_id=7))      # wall track took ped 2's detection
        td.append(td_row(t, 5, 5.1, -2.0, updated=1, det_id=8, glrt_valid=1, glrt_T=3.0))   # ped 3 track: T low
    root = make_run(tmp_path, "diag", "shadow", gt=peds, t_go=2.0, t_end=3.0,
                    extra={"detections.csv": (DET_HDR, det), "tracks_debug.csv": (TD_HDR, td),
                           "slots.csv": (["t", "slot", "id", "x", "y", "radius", "n_modes", "prob0"],
                                         [[t, 0, 90, 6.0, -4.5, 0.3, 1, 1.0] for t in ts]),
                           "static_lethal.csv": (["t", "x", "y"], [[t, 4.0, 2.3] for t in ts])})
    rd = fe.RunData(fe.Run(root))
    diag = fe.Diag(rd, dict(rd.run.params))
    out = diag.run_all()
    bp = out["by_ped"]
    assert set(bp[1]) == {"C0"} and set(bp[2]) == {"C1w"} and set(bp[3]) == {"C2b"}
    assert abs(bp[1]["C0"] - 1.1) < 1e-9                  # 11 samples x 0.1 s (last weight = previous gap)
    assert out["uncovered_time"] > 3.0
    # wall slot (6, -4.5) is > 1 m from every ped; (static lethal cell 0.3 m from ped 2 -> median over in-FOV samples)
    assert out["wall_slots"]["mean_per_frame"] == 1.0 and out["wall_slots"]["frac_frames_ge1"] == 1.0
    assert out["slot_share"] == 0.0
    assert out["lethal_median"] == 0.0 or out["lethal_median"] == 1.0


def test_c1_when_taken_by_nobody_and_c2a_c2c(tmp_path):
    peds = {"1": lambda t: (3.0, 0.0), "2": lambda t: (4.0, 2.0), "3": lambda t: (5.0, -2.0)}
    ts = stamps(2.0, 2.5)
    det, td = [], []
    for t in ts:
        det += [det_row(t, 1, 3.0, 0.1), det_row(t, 2, 4.0, 2.0), det_row(t, 3, 5.0, -2.0)]
        # ped 1: detection near, nobody took it, no track -> C1
        td.append(td_row(t, 20, 4.0, 2.0, glrt_valid=0))                                  # ped 2: C2a
        td.append(td_row(t, 30, 5.0, -2.0, glrt_valid=1, glrt_T=40.0, glrt_speed=0.05))   # ped 3: C2c
    root = make_run(tmp_path, "diag2", "shadow", gt=peds, t_go=2.0, t_end=2.5,
                    extra={"detections.csv": (DET_HDR, det), "tracks_debug.csv": (TD_HDR, td)})
    rd = fe.RunData(fe.Run(root))
    out = fe.Diag(rd, dict(rd.run.params)).run_all()
    assert set(out["by_ped"][1]) == {"C1"} and set(out["by_ped"][2]) == {"C2a"} and set(out["by_ped"][3]) == {"C2c"}
    assert out["slot_share"] is None            # no slots.csv


def test_c2d_hysteresis_and_s_contamination_and_eps(tmp_path):
    peds = {"1": lambda t: (4.0, 0.0)}
    ts = stamps(2.0, 2.5)
    det, td = [], []
    L = math.log(0.95 / 0.05)
    for i, t in enumerate(ts):
        det.append(det_row(t, 1, 4.0, 0.0))
        # significant but only 1 on_count: C2d. S label, fs_lambda = -3 labels => (nD - nS) = -3
        td.append(td_row(t, 5, 4.0, 0.0, glrt_valid=1, glrt_T=20.0, glrt_speed=0.5, on_count=1, fs_label=2,
                         fs_lambda=-3 * L, T_comb=20.0 - 6 * L, sig_alt=0, sig_used=1))
        td.append(td_row(t, 6, 9.0, 9.0, glrt_valid=1, glrt_T=50.0, glrt_speed=0.6, fs_label=2, fs_lambda=-20 * L,
                         T_comb=50.0 - 40 * L))
    root = make_run(tmp_path, "diag3", "shadow", gt=peds, t_go=2.0, t_end=2.5,
                    extra={"detections.csv": (DET_HDR, det), "tracks_debug.csv": (TD_HDR, td),
                           "static_lethal.csv": (["t", "x", "y"], [[t, 4.0, 0.2] for t in ts])})
    rd = fe.RunData(fe.Run(root))
    out = fe.Diag(rd, dict(rd.run.params)).run_all()
    assert set(out["by_ped"][1]) == {"C2d"}
    c = out["s_contam"]
    assert c["s_total"] == 12 and c["s_far"] == 6 and c["s_near_ped"] == 6
    assert c["s_near_ped_at_static"] == 6 and c["s_near_ped_not_at_static"] == 0
    e = out["eps"]
    # ped track: T = 20, nD - nS = -3: T_comb(eps) = 20 - 6 L(eps) > 13.82 only for L < 1.03 -> none of 0.01/0.05/0.1
    assert e["ped_near"]["T_only"] == 6 and e["ped_near"]["eps_0.1"] == 0 and e["ped_near"]["eps_0.05"] == 0
    # far track: T = 50, nD - nS = -20: 50 - 40 L > 13.82 never at these L
    assert e["far"]["T_only"] == 6 and e["far"]["eps_0.01"] == 0
    assert out["preview"]["ped_near"]["sig_used_frac"] == 1.0


# -------------------------------------------------------------------------------------------------- end to end
def build_pair(tmp, ep, bad_on=False, on_modes="on", stale_on=False, valid_on=True):
    wall_b = {t: [(7, 0.6 * t, -2.25)] for t in stamps(0.0, 5.0)}
    movers_n = {t: [(1, 5.0, 0.0)] for t in stamps(1.4, 5.0)}
    movers_b = {t: [(1, 5.0, 0.0), (7, 0.6 * t, -2.25)] for t in stamps(1.4, 5.0)}
    for t in stamps(0.0, 1.3):
        movers_b[t] = [(7, 0.6 * t, -2.25)]
    del wall_b
    if bad_on:
        movers_n = {t: [(7, 0.6 * t, -2.25)] for t in stamps(0.0, 5.0)}
    ts = stamps(0.0, 5.0)
    fs = (["t", "mode", "depth_ok", "n_rays", "n_vox_touched", "n_ever_free_total", "n_dets_classified", "ms_classify",
           "ms_integrate", "ms_total"], [[t, 2, 1, 5000, 100, 1000, 3, 0.5, 1.5, 2.0 + (t > 4.9) * 9] for t in ts])
    base = make_run(tmp, "base-" + ep, "shadow", movers=movers_b, gt={"1": ped_late}, t_end=5.0,
                    metrics={"cruise_speed_mps": 0.4})
    new = make_run(tmp, "new-" + ep, on_modes, movers=movers_n, gt={"1": ped_late}, t_end=5.0,
                   metrics={"cruise_speed_mps": 0.6}, extra={"freespace_stats.csv": fs}, stale=stale_on,
                   valid=valid_on)
    return base, new


def run_main(tmp, pairs, gt_root, out, extra_args=()):
    pf = os.path.join(str(tmp), "pairs.tsv")
    with open(pf, "w") as fh:
        for p in pairs:
            fh.write("\t".join(p) + "\n")
    return fe.main(["--pairs", pf, "--gt-run", gt_root, "--out", out] + list(extra_args))


def test_end_to_end_all_criteria(tmp_path):
    b1, n1 = build_pair(tmp_path, "arena_corridor-s11")
    b2, n2 = build_pair(tmp_path, "map_empty-s13")
    gt_root = make_run(tmp_path, "gtrun", None, metrics={"cruise_speed_mps": 0.55})
    out = os.path.join(str(tmp_path), "out")
    rc = run_main(tmp_path, [("arena_corridor-s11", b1, n1), ("map_empty-s13", b2, n2)], gt_root, out,
                  ["--ref", "R1:" + os.path.join(str(tmp_path), "base-arena*")])
    assert rc == 0
    res = json.load(open(os.path.join(out, "fs_eval.json")))
    C = res["criteria"]
    # (a) base: wall track alive 0..5 s (5 false seconds) and a second track on the pedestrian; new has none
    assert abs(C["a"]["base"] - 10.0) < 1e-6 and C["a"]["new"] < 1e-9 and C["a"]["verdict"] == "met"
    assert C["a"]["corridor_s11"]["base"] > 4.9
    # (b) coverage identical (the pedestrian is covered in both), no diagnosis -> >= rule
    assert C["b"]["verdict"] == "met"
    assert C["c"]["verdict"] == "met" and abs(C["c"]["base"] - 0.4) < 1e-6
    # (d) pooled median 2.0 ms, p95 well below the 11 ms spikes
    assert C["d"]["verdict"] == "met" and abs(C["d"]["new"] - 2.0) < 1e-9
    # (e) |0.6 - 0.55| = 0.05
    assert C["e"]["verdict"] == "met" and abs(C["e"]["value"] - 0.05) < 1e-9
    assert res["refs"]["R1"]["episodes"] == ["arena_corridor-s11"]
    md = open(os.path.join(out, "fs_eval.md")).read()
    assert "## Verdict" in md and "met" in md and "inconclusive" not in md.split("## Per episode")[0].split("Notes:")[0]


def test_end_to_end_not_met_and_refusals(tmp_path):
    b1, n1 = build_pair(tmp_path, "arena_corridor-s11", bad_on=True)          # new still has the wall mover
    b2, n2 = build_pair(tmp_path, "e2", on_modes="off")                       # wrong mode -> refused
    b3, n3 = build_pair(tmp_path, "e3", stale_on=True)                        # STALE_OVERLAY -> refused
    b4, n4 = build_pair(tmp_path, "e4", valid_on=False)                       # invalid -> refused by default
    gt_root = make_run(tmp_path, "gtrun", None, metrics={"cruise_speed_mps": 0.9})
    out = os.path.join(str(tmp_path), "out")
    pairs = [("arena_corridor-s11", b1, n1), ("e2", b2, n2), ("e3", b3, n3), ("e4", b4, n4)]
    assert run_main(tmp_path, pairs, gt_root, out) == 0
    res = json.load(open(os.path.join(out, "fs_eval.json")))
    assert res["episodes"] == ["arena_corridor-s11"]
    assert sorted(r["episode"] for r in res["refused"]) == ["e2", "e3", "e4"]
    assert res["criteria"]["a"]["verdict"] == "not met"
    assert res["criteria"]["e"]["verdict"] == "not met"
    out2 = os.path.join(str(tmp_path), "out2")
    run_main(tmp_path, pairs, gt_root, out2, ["--keep-invalid"])
    res2 = json.load(open(os.path.join(out2, "fs_eval.json")))
    assert "e4" in res2["episodes"] and any("valid=false" in f for f in res2["flags"])


def test_nothing_left_exit_code(tmp_path):
    b, n = build_pair(tmp_path, "arena_corridor-s11", on_modes="off")
    gt_root = make_run(tmp_path, "gtrun", None)
    out = os.path.join(str(tmp_path), "out")
    assert run_main(tmp_path, [("arena_corridor-s11", b, n)], gt_root, out) == 2
    assert os.path.isfile(os.path.join(out, "fs_eval.md"))


def test_end_to_end_with_diagnose(tmp_path):
    # shadow run: pedestrian never covered, a wall track steals its detection -> C1w dominates -> walls_cause True
    peds = {"1": lambda t: (5.0, 0.0)}
    ts = stamps(0.0, 3.0)
    det, td = [], []
    for t in ts:
        det.append(det_row(t, 4, 5.0, 0.1))
        td.append(td_row(t, 90, 7.0, -4.5, updated=1, det_id=4))
    mv = {t: [(90, 7.0, -4.5)] for t in ts}
    base = make_run(tmp_path, "base-d", "shadow", movers=mv, gt=peds, t_end=3.0,
                    extra={"detections.csv": (DET_HDR, det), "tracks_debug.csv": (TD_HDR, td)})
    mv_new = {t: [(1, 5.0, 0.0)] for t in ts}                      # new covers the pedestrian from the start
    fs = (["t", "ms_total"], [[t, 1.0] for t in ts])
    new = make_run(tmp_path, "new-d", "on", movers=mv_new, gt=peds, t_end=3.0, extra={"freespace_stats.csv": fs})
    gt_root = make_run(tmp_path, "gtrun", None)
    out = os.path.join(str(tmp_path), "out")
    assert run_main(tmp_path, [("arena_corridor-s11", base, new)], gt_root, out, ["--diagnose"]) == 0
    res = json.load(open(os.path.join(out, "fs_eval.json")))
    assert res["diagnosis_pooled"]["walls_cause"] is True and res["diagnosis_pooled"]["largest"] == ["C1w"]
    assert res["criteria"]["b"]["verdict"] == "met"         # C_base = 0, C_new = 1 > C_base
    assert "TRUE" in open(os.path.join(out, "fs_eval.md")).read()


def test_read_csv_by_header_and_missing_cells(tmp_path):
    p = os.path.join(str(tmp_path), "a.csv")
    with open(p, "w") as fh:
        fh.write("b,a\n1,2\n3,\n")
    t = fe.read_csv(p)
    assert list(t["a"][:1]) == [2.0] and math.isnan(t["a"][1]) and t["b"][1] == 3.0
    assert fe.read_csv(os.path.join(str(tmp_path), "none.csv")) is None
