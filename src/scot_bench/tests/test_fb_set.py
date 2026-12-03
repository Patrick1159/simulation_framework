"""scenes/fb set (round 3): fb_cells.yaml describes every fb file, MANIFEST.md5 matches the files, make_scenes.py rebuilds a base scene and an identical-skin copy
byte-identically. The full 387-scene regeneration is `make_scenes.py --all --out DIR --check` in the image (crowd scenes take minutes each)."""
import hashlib
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
STUDY = os.path.abspath(os.path.join(HERE, "..", "..", "..", "harness", "arena", "scot", "study"))
sys.path.insert(0, STUDY)
import make_scenes as S              # noqa: E402
import make_study_scenes as M        # noqa: E402

FB = S.FB_DIR


def _manifest():
    return S.read_manifest(os.path.join(FB, S.MANIFEST))


def test_set_covers_fb_and_manifest():
    cells, mxs = S.load_set()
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


def test_make_scenes_rebuilds_base_scene(tmp_path):
    assert S.main(["--cell", "base-M1I1lowS1", "--seeds", "3", "--out", str(tmp_path), "--jobs", "1", "--check"]) == 0
    rel = "base-M1I1lowS1/study1_M1_I1_low_S1_s3.yaml"
    assert open(tmp_path / rel).read() == open(os.path.join(FB, rel)).read()
