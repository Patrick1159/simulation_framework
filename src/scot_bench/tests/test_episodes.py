import json
import os
from collections import OrderedDict

import numpy as np
import pytest

from scot_bench import episodes as ep
from scot_bench.detmatch import det_gt_map, match_run
from scot_bench.evaluation import EvalConfig, evaluate
from scot_bench.io_csv import (DetFrame, TrackerFrames, write_detections_csv, write_gt_csv, write_tracker_csv)

DT = 0.05
T = np.arange(0.0, 6.0001, DT)


def crossing_world():
    gt = {0: (T, np.stack([-3 + T, np.full_like(T, 0.3)], axis=1)),
          1: (T, np.stack([3 - T, np.full_like(T, -0.3)], axis=1))}
    frames = [DetFrame(t, [0, 1], np.zeros((2, 3)), np.array([[-3 + t, 0.3, 1.0], [3 - t, -0.3, 1.0]]), np.zeros((2, 3)))
              for t in T]
    trk = TrackerFrames()
    for t in T:
        trk.times.append(float(t))
        trk.tracks.append([{"track_id": 10 + g, "existence": 0.99,
                            "modes": [{"mode_idx": 0, "weight": 1.0, "x": np.array([(-3 + t) if g == 0 else (3 - t),
                                                                                    0.3 if g == 0 else -0.3, 0, 0]),
                                       "P": np.eye(4) * 0.01}]} for g in (0, 1)])
    return gt, frames, trk


def make_episode(eid=1, t0=2.0, t1=4.0, jump_at=3.0, swapped_correct=False):
    e = ep.Episode(eid, t_open=t0 - DT, t_close=t1, open_reason="ambiguity", close_reason="resolved")
    for t in T[(T >= t0 - 1e-9) & (T <= t1 + 1e-9)]:
        w0 = 0.55 if t < jump_at - 1e-9 else 0.995
        e.frames[float(t)] = OrderedDict([
            (0, {"weight": w0, "assign": {10: 0, 11: 1}}),
            (1, {"weight": 1 - w0, "assign": {10: 1, 11: 0}})])
    return e


def test_csv_roundtrip_and_tracker_format(tmp_path):
    e = make_episode()
    p = str(tmp_path / "episodes.csv")
    ep.write_episodes_csv(p, [e])
    lines = open(p).read().splitlines()
    assert lines[0] == "t,episode_id,branch_idx,weight,track_id,det_id,event,note"
    assert lines[1].split(",")[6] == "episode_open" and lines[-1] == "4.0,1,-1,,-1,-1,episode_close,resolved"
    assert lines[2].split(",")[6] == "row"
    r = ep.load_episodes_csv(p)[1]
    assert r.t_open == e.t_open and r.t_close == 4.0 and r.close_reason == "resolved" and r.open_reason == "ambiguity"
    assert r.committed is None and list(r.frames) == list(e.frames)
    assert r.frames[2.0][1]["assign"] == {10: 1, 11: 0} and r.frames[2.0][0]["weight"] == 0.55
    # tracker-written file: -1 on open/close rows, a weight on the open row is ignored, rank branch_idx, unknown events skipped
    with open(p, "w") as f:
        f.write("t,episode_id,branch_idx,weight,track_id,det_id,event,note\n"
                "1.0,5,-1,0.5,-1,-1,episode_open,ambiguity\n"
                "1.0,5,0,0.7,3,5,row,\n1.0,5,0,0.7,4,6,row,\n1.0,5,1,0.3,3,6,row,\n1.0,5,1,0.3,4,5,row,\n"
                "1.1,5,0,0.99,3,5,row,\n1.1,5,0,0.99,4,6,row,\n1.1,5,1,0.01,3,6,row,\n1.1,5,1,0.01,4,5,row,\n"
                "1.1,5,-1,,-1,-1,something_else,x\n"
                "1.2,5,-1,,-1,-1,episode_close,separated\n")
    q = ep.load_episodes_csv(p)[5]
    assert q.t_open == 1.0 and q.t_close == 1.2 and q.close_reason == "separated" and q.open_reason == "ambiguity"
    assert list(q.frames) == [1.0, 1.1] and q.frames[1.0][0]["assign"] == {3: 5, 4: 6} and q.top(1.1) == (0, 0.99)
    assert q.committed is None and q.duration == pytest.approx(0.2)
    # six-column logs without control rows are accepted
    with open(p, "w") as f:
        f.write("t,episode_id,branch_idx,weight,track_id,det_id\n1.0,7,0,1.0,3,5\n1.1,7,0,1.0,3,-1\n")
    q = ep.load_episodes_csv(p)[7]
    assert q.t_start == 1.0 and q.t_end == 1.1 and q.frames[1.1][0]["assign"] == {3: -1}
    # the older 8-column variant (reason column, open/close events) still loads
    with open(p, "w") as f:
        f.write("t,episode_id,branch_idx,weight,track_id,det_id,event,reason\n"
                "1.0,8,-1,,-1,-1,open,ambiguity\n1.0,8,0,1.0,3,5,,\n1.5,8,1,,-1,-1,close,timeout\n")
    q = ep.load_episodes_csv(p)[8]
    assert q.open_reason == "ambiguity" and q.close_reason == "timeout" and q.committed == 1 and len(q.frames) == 1


def test_statistics_and_decisions():
    e = make_episode()
    e2 = make_episode(eid=2, t0=5.0, t1=5.5, jump_at=99.0)
    e2.close_reason = "timeout"
    for t in e2.frames:     # never resolves
        e2.frames[t][0]["weight"], e2.frames[t][1]["weight"] = 0.6, 0.4
    s = ep.episode_statistics({1: e, 2: e2}, beta=0.5, eps=0.05, t_span=60.0, decisions=[2.5, 3.5, 4.5, 5.2, 9.0])
    assert s["n_episodes"] == 2 and s["episodes_per_min"] == pytest.approx(2.0)
    assert s["close_reasons"] == {"resolved": 1, "timeout": 1}
    assert s["resolved_fraction"] == 0.5
    assert s["duration_s"]["max"] == pytest.approx(2.05)
    assert "resolved_by_appearance_fraction" not in s and not hasattr(ep, "resolved_by_appearance")
    d = s["decisions"]
    assert d["counts"] == {"open_ambiguous": 2, "open_resolved": 1, "resolved_before": 1, "no_episode": 1}
    assert d["fraction_residual_ambiguous"] == pytest.approx(0.4)


def test_branch_truth_and_reliability_on_crossing():
    gt, frames, trk = crossing_world()
    dg = det_gt_map(frames, match_run(gt, frames, 0.75, 0.1))
    mot = evaluate(gt, trk, EvalConfig()).mot
    e = make_episode()
    eps_ = {1: e}
    ident = ep.track_identities(eps_, trk.times, mot["matches"], 1.0)
    assert ident == {(1, 10): 0, (1, 11): 1}
    truth = ep.branch_truth_fn(dg, ident)
    assert truth(e, 2.5, 0) is True and truth(e, 2.5, 1) is False
    # a miss is correct only if the identity has no detection that frame
    e.frames[2.5][0]["assign"] = {10: -1, 11: 1}
    assert truth(e, 2.5, 0) is False
    e.frames[2.5][0]["assign"] = {10: 0, 11: 1}
    res = ep.evaluate_episodes(eps_, truth=truth, n_bins=10)
    top = res["reliability_top"]
    assert top["n"] == len(e.frames)
    assert all(b["freq"] == 1.0 for b in top["bins"])        # the top branch is always the truth here
    rel = {round(b["mean_p"], 3): b["freq"] for b in res["reliability_all"]["bins"]}
    assert rel[0.995] == 1.0 and rel[0.005] == 0.0
    assert res["committed_correct"] == {"n": 1, "fraction": 1.0}      # top branch of the resolved episode
    e.close_reason = "timeout"                                          # not resolved: nothing was committed
    assert ep.evaluate_episodes(eps_, truth=truth)["committed_correct"]["n"] == 0
    e.close_reason = "resolved"
    # flipped truth (tracks were really swapped): the confident branch is wrong
    ident_sw = {(1, 10): 1, (1, 11): 0}
    res2 = ep.evaluate_episodes(eps_, truth=ep.branch_truth_fn(dg, ident_sw))
    assert res2["reliability_top"]["bins"][-1]["freq"] == 0.0 and res2["committed_correct"]["fraction"] == 0.0


def _synthetic_calibrated(n=6000, seed=0, sharpen=None):
    rng = np.random.RandomState(seed)
    episodes, correct = {}, {}
    for i in range(n):
        p = rng.uniform(0.5, 1.0)                     # the model's belief in its top branch
        top = rng.randint(2)
        correct[i] = top if rng.rand() < p else 1 - top
        q = p if sharpen is None else sharpen(p)      # reported weight
        e = ep.Episode(i)
        e.frames[0.0] = OrderedDict([(top, {"weight": q, "assign": {1: 0}}), (1 - top, {"weight": 1 - q, "assign": {1: 1}})])
        episodes[i] = e
    return episodes, (lambda e, t, b: b == correct[e.id])


def test_reliability_of_calibrated_generator_is_diagonal():
    eps_, truth = _synthetic_calibrated()
    res = ep.evaluate_episodes(eps_, truth=truth, n_bins=8)
    for key in ("reliability_all", "reliability_top"):
        r = res[key]
        assert r["ece"] < 0.03
        for b in r["bins"]:
            assert b["ci_lo"] - 0.02 <= b["mean_p"] <= b["ci_hi"] + 0.02
    assert res["reliability_top"]["n"] == 6000 and res["reliability_all"]["n"] == 12000


def test_overconfident_generator_is_flagged():
    eps_, truth = _synthetic_calibrated(sharpen=lambda p: 0.5 + 0.5 * np.sqrt((p - 0.5) * 2.0))
    r = ep.evaluate_episodes(eps_, truth=truth, n_bins=8)["reliability_top"]
    assert r["ece"] > 0.06
    assert all(b["freq"] < b["mean_p"] for b in r["bins"][1:-1])


def test_cli_end_to_end(tmp_path):
    gt, frames, trk = crossing_world()
    write_gt_csv(str(tmp_path / "gt.csv"), gt)
    write_detections_csv(str(tmp_path / "det.csv"), frames)
    write_tracker_csv(str(tmp_path / "trk.csv"), trk)
    ep.write_episodes_csv(str(tmp_path / "ep.csv"), [make_episode()])
    with open(str(tmp_path / "dec.csv"), "w") as f:
        f.write("t\n2.5\n3.5\n")
    out = str(tmp_path / "out")
    assert ep.main(["--episodes", str(tmp_path / "ep.csv"), "--gt", str(tmp_path / "gt.csv"),
                    "--detections", str(tmp_path / "det.csv"), "--tracker", str(tmp_path / "trk.csv"),
                    "--decisions", str(tmp_path / "dec.csv"), "--out-dir", out]) == 0
    r = json.load(open(os.path.join(out, "episodes.json")))
    assert r["stats"]["n_episodes"] == 1 and r["committed_correct"]["fraction"] == 1.0
    assert r["stats"]["decisions"]["n"] == 2
    assert os.path.getsize(os.path.join(out, "reliability.png")) > 1000
    assert "Reliability" in open(os.path.join(out, "episodes_report.md")).read()
    with pytest.raises(SystemExit):
        ep.main(["--episodes", str(tmp_path / "ep.csv"), "--out-dir", out])
