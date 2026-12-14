"""pytest for the per-episode extras wiring in process_run.sh and for batch/coverage.py on a tiny synthetic run. The shell block between the markers
'# ---- extras' and 'RC=0' of process_run.sh is sourced on its own (the rest needs ROS and a container); python = the interpreter running pytest
(numpy, pandas)."""
import json
import os
import subprocess
import sys
import textwrap


ARENA = os.path.dirname(os.path.abspath(__file__))
PR = os.path.join(ARENA, "process_run.sh")


def block():
    s = open(PR).read()
    return s[s.index("# ---- extras"):s.index("\nRC=0\n")]


def make_run(tmp, scene="/scripts/scenes/fb/A4-M1I6c/x.yaml", variant="scot"):
    R = tmp / "run_3"
    (R / "csv").mkdir(parents=True)
    (R / "metrics_args.txt").write_text("--run-dir /r --scene %s --goal-tol 0.5 " % scene)
    (R / "frontend_variant.txt").write_text(variant + "\n")
    (R / "planning_metrics.json").write_text("{}")
    # GT: one mover (1 m/s along x, 3 m ahead of the camera at the origin), one static person far away; planner slot 0.4 m off the mover, one false slot
    ts = [0.0, 0.1, 0.2]
    (R / "csv" / "gt.csv").write_text("t,id,x,y,vx,vy\n" + "".join("%s,1,%s,0,1,0\n%s,2,-20,5,0,0\n" % (t, 3 + t, t) for t in ts))
    (R / "csv" / "camera_optical.csv").write_text("t,x,y,yaw\n" + "".join("%s,0,0,0\n" % t for t in ts))
    (R / "csv" / "slots.csv").write_text("t,x,y\n" + "".join("%s,%s,0.4\n%s,10,10\n" % (t, 3 + t, t) for t in ts))
    return R


def run_block(R, extras="auto", force="0"):
    script = textwrap.dedent("""
        set -u
        log() { echo "[log] $*" >&2; }
        SD=%s; SCOT_PY=%s; EXTRAS=%s; FORCE=%s
        %s
        extras_wanted "%s" || { echo NOT_WANTED; exit 0; }
        run_extras "%s"; echo RC=$?
    """) % (ARENA, sys.executable, extras, force, block(), R, R)
    return subprocess.run(["bash", "-c", script], capture_output=True, text=True)


def test_extras_wanted(tmp_path):
    R = make_run(tmp_path, scene="/scripts/scenes/other/x.yaml")
    assert "NOT_WANTED" in run_block(R).stdout
    assert "NOT_WANTED" in run_block(R, extras="0").stdout
    assert "RC=" in run_block(R, extras="1").stdout
    (tmp_path / "b").mkdir()
    assert "RC=" in run_block(make_run(tmp_path / "b")).stdout          # a scenes/fb scene: on by default


def test_coverage_json(tmp_path):
    R = make_run(tmp_path)
    r = run_block(R)
    assert "RC=0" in r.stdout, r.stderr
    d = json.load(open(R / "extras" / "coverage.json"))
    assert set(d) == {"cov_n", "mov_n", "fp_slots", "slot_msgs", "vis_movers", "rule"}
    assert (d["cov_n"], d["mov_n"], d["slot_msgs"], d["fp_slots"]) == (3, 3, 3, 3)    # mover covered at every stamp; the far slot is a static FP
    assert not (R / "extras" / "INCOMPLETE").exists()


def test_missing_output_flagged(tmp_path):
    R = make_run(tmp_path)
    os.remove(R / "csv" / "gt.csv")                # coverage.py fails -> RC=1, a warning, and the flag that keeps the run's files
    r = run_block(R)
    assert "RC=1" in r.stdout and "extras/coverage.json missing" in r.stderr
    assert (R / "extras" / "INCOMPLETE").exists()
