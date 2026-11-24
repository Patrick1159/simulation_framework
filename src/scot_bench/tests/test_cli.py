import json
import os

import numpy as np

from scot_bench import cli
from scot_bench.io_csv import write_camera_csv, write_gt_csv, write_tracker_csv
from scot_bench.scenario import dump_scenario, make_crossing_scenario
from scot_bench.trajectory import build_trajectories, trajectories_to_gt

from test_evaluation import CFG, _simulate


def test_cli_end_to_end(tmp_path, capsys):
    scn = make_crossing_scenario()
    scn.map_bounds = [-8.0, 8.0, -8.0, 8.0]
    sp = str(tmp_path / "s.yaml")
    dump_scenario(scn, sp)
    assert cli.main(["validate", sp]) == 0
    gt = trajectories_to_gt(build_trajectories(scn))
    gp, cp = str(tmp_path / "gt.csv"), str(tmp_path / "cam.csv")
    write_gt_csv(gp, gt)
    t = np.arange(0, 16.0001, 0.05)
    write_camera_csv(cp, t, np.stack([np.full_like(t, -1.0), -6.0 + t], axis=1), np.full_like(t, np.pi / 2))
    out = str(tmp_path / "labels.json")
    assert cli.main(["label", "--gt", gp, "--camera", cp, "--scenario", sp, "--out", out]) == 0
    lab = json.load(open(out))
    assert len(lab["events"]) == 1
    capsys.readouterr()
    assert cli.main(["survivability", "--gt", gp, "--scenario", sp, "--d-sample", "1.0", "--t-max", "10"]) == 0
    s = json.loads(capsys.readouterr().out)
    assert 0.0 < s["S"] <= 10.0 and s["n_cells"] > 0 and s["source"] == "gt" and s["t_max"] == 10.0
    assert cli.main(["survivability", "--scenario", sp, "--d-sample", "1.0", "--t-max", "10"]) == 0   # pre-run, from the script
    p = json.loads(capsys.readouterr().out)
    assert p["source"] == "script" and abs(p["S"] - s["S"]) < 0.3
    g2, f2 = _simulate(n_ped=2, n_frames=60)
    write_gt_csv(gp, g2)
    tp = str(tmp_path / "trk.csv")
    write_tracker_csv(tp, f2)
    assert cli.main(["evaluate", "--gt", gp, "--tracker", tp, "--sigma-a", "0.3"]) == 0
    res = json.loads(capsys.readouterr().out)
    assert res["mot"]["mota"] == 1.0 and "0.0" in res["predictive"]
