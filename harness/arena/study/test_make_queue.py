"""pytest for make_queue.py: the generated lines equal the old generator's output (omen scratch/fb/make_queue_fb.py -> queue_fb.txt, and the 12-02
ablation / baseline queues) with the old SCOT --v11-arg list removed. Fixtures in tests_data/ are those omen files with the 8-argument list stripped.
Needs only pyyaml + numpy (make_scenes imports them) and scenes/fb (the generator reads duration/seed from the scene files)."""
import gzip
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import make_queue as Q  # noqa: E402

D = os.path.join(HERE, "tests_data")


def fixture(name):
    f = os.path.join(D, name)
    op = gzip.open if name.endswith(".gz") else open
    with op(f, "rt") as fh:
        return [l for l in fh.read().splitlines() if l.strip()]


def test_fb_queue_identical_to_old_generator():
    new = Q.lines(["gt", "scot", "dodt", "fapp"], "20261130")
    old = fixture("queue_fb_20261130_noV11.txt.gz")
    assert len(new) == len(old) == 1548
    assert new == old                     # same lines, same order


def test_scot_line_has_no_v11_list():
    assert not any("--v11-arg" in l for l in Q.lines(["gt", "scot", "dodt", "fapp"], "20261130"))


def test_baseline_queue_dodtl():
    new = {l.split()[0]: l for l in Q.lines(["fapp", "dodt", "dodtl"], "20261201")}
    old = fixture("queue_fb_dodtl_20261201.txt.gz")
    assert len(old) == len(new) == 1161
    assert [l.split()[0] for l in old] == [l.split()[0] for l in Q.lines(["fapp", "dodt", "dodtl"], "20261201")]
    assert all(new[l.split()[0]] == l for l in old)


@pytest.mark.parametrize("abl,tag,date,name", [("box", "nopt", "20261202", "queue_ab_nopt_20261202_noV11.txt"),
                                               ("norematch", "norm", "20261202", "queue_ab_norm_20261202_noV11.txt")])
def test_ablation_rows(abl, tag, date, name):
    new = {l.split()[0]: l for l in Q.lines(["scot"], date, prefix="ab", ablation=abl, tag=tag)}
    old = fixture(name)
    assert len(old) == 175
    for l in old:                         # the 175 GT-solvable scenes are a subset of the 387
        i = l.split()[0]
        assert new.get(i) == l, i


def test_cli_cell_and_seed_filter(capsys):
    assert Q.main(["--cell", "A4-M1I6c", "--seeds", "3", "--arms", "gt"]) == 0
    out = capsys.readouterr().out.splitlines()
    assert out and all(l.startswith("fb-A4-M1I6c-s3-gt-20261130 ") for l in out)
