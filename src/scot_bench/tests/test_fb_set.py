"""scenes/fb set (round 3): fb_cells.yaml describes every fb file, MANIFEST.md5 matches the files, make_scenes.py rebuilds a base scene and an identical-skin copy
byte-identically. The full 387-scene regeneration is `make_scenes.py --all --out DIR --check` in the image (crowd scenes take minutes each)."""
import hashlib
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
STUDY = os.path.abspath(os.path.join(HERE, "..", "..", "..", "harness", "arena", "study"))
sys.path.insert(0, STUDY)
import make_scenes as S              # noqa: E402
import make_study_scenes as M        # noqa: E402

FB = S.FB_DIR


def _manifest():
    return S.read_manifest(os.path.join(FB, S.MANIFEST))


def test_set_covers_fb_and_manifest():
    cells, mxs, np_major = S.load_set()
    assert set(np_major) == set(mxs)
    want = {"%s/%s" % (e["key"], S.file_name(e, s)) for e in cells for s in e["seeds"]}
    have = {"%s/%s" % (d, f) for d in os.listdir(FB) if os.path.isdir(os.path.join(FB, d)) for f in os.listdir(os.path.join(FB, d)) if f.endswith(".yaml")}
    assert len(cells) == 60 and len(want) == 387 and want == have == set(_manifest())
    for e in cells:
        assert e["cell"] in mxs[e["profile"]]["cell_by_id"], e["key"]


@pytest.mark.parametrize("rel", sorted(_manifest())[:400:97])
def test_manifest_md5(rel):
    assert hashlib.md5(open(os.path.join(FB, rel), "rb").read()).hexdigest() == _manifest()[rel]


def test_identical_copy_matches_fb():
    t = open(os.path.join(FB, "A4-M1I7c", "study1_M1_I7c_s5.yaml")).read()
    assert M.identical_copy(t) == open(os.path.join(FB, "A4-M1I7cid", "study1_M1_I7c_s5_id.yaml")).read()


def test_make_scenes_rebuilds_a_scene_and_skips_the_other_numpy(tmp_path):
    # base (profile v1) was built with numpy 2.x, the v2 families in the image (numpy 1.x): rebuild one scene of this python's profile, skip the other
    v1_here = int(np.__version__.split(".")[0]) == 2
    base, b = ("base-M1I1lowS1", "3", "base-M1I1lowS1/study1_M1_I1_low_S1_s3.yaml"), ("B-M2I4lowS1", "9", "B-M2I4lowS1/study1_M2_I4_low_S1_s9.yaml")
    (key, seed, rel), (other, oseed, _) = (base, b) if v1_here else (b, base)
    assert S.main(["--cell", key, "--seeds", seed, "--out", str(tmp_path), "--jobs", "1", "--check"]) == 0
    assert open(tmp_path / rel).read() == open(os.path.join(FB, rel)).read()
    assert S.main(["--cell", other, "--seeds", oseed, "--out", str(tmp_path / "x"), "--jobs", "1"]) == 3
    assert not (tmp_path / "x").exists() or not any((tmp_path / "x").rglob("*.yaml"))
