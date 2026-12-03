import csv
import re
import types

import numpy as np
import pytest

from scot_bench import skin_variants as sv
from scot_bench.ros_mapping import scot_tracks_to_rows, yaw_from_quaternion

DAE = """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <library_effects>
    <effect id="sweater-effect"><profile_COMMON><technique sid="common"><phong>
      <emission><color sid="emission">0 0 0 1</color></emission>
      <diffuse><color sid="diffuse">0.200000 0.400000 0.800000 1</color></diffuse>
    </phong></technique></profile_COMMON></effect>
    <effect id="jeans-effect"><profile_COMMON><technique sid="common"><phong>
      <diffuse><color sid="diffuse">0.1 0.1 0.3 1</color></diffuse>
    </phong></technique></profile_COMMON></effect>
    <effect id="skin-effect"><profile_COMMON><technique sid="common"><phong>
      <diffuse><color sid="diffuse">0.8 0.6 0.5 1</color></diffuse>
    </phong></technique></profile_COMMON></effect>
  </library_effects>
  <library_materials>
    <material id="sweater-material" name="sweater"><instance_effect url="#sweater-effect"/></material>
    <material id="jeans-material" name="jeans"><instance_effect url="#jeans-effect"/></material>
    <material id="skin-mat-material" name="skin-mat"><instance_effect url="#skin-effect"/></material>
  </library_materials>
  <library_geometries><geometry id="g"><mesh><source id="p"><float_array id="pa" count="3">0.1 0.2 0.3</float_array></source></mesh></geometry></library_geometries>
</COLLADA>
"""


def test_delta_e2000_reference_pair():
    # Sharma, Wu, Dalal (2005) test data, pair 1
    assert sv.delta_e2000([50.0, 2.6772, -79.7751], [50.0, 0.0, -82.7485]) == pytest.approx(2.0425, abs=1e-4)
    assert sv.delta_e2000([50.0, 2.5, 0.0], [73.0, 25.0, -18.0]) == pytest.approx(27.1492, abs=1e-3)


def test_lab_roundtrip():
    for rgb in ([0.2, 0.4, 0.8], [0.9, 0.1, 0.1], [0.5, 0.5, 0.5]):
        assert np.allclose(sv.lab_to_srgb(sv.srgb_to_lab(rgb)), rgb, atol=1e-6)


@pytest.mark.parametrize("metric", ["de76", "de2000"])
@pytest.mark.parametrize("target", [3.0, 10.0, 25.0])
def test_find_variant_hits_target(metric, target):
    base = np.array([0.2, 0.4, 0.8])
    new = sv.find_variant(base, target, metric)
    assert np.all(new >= 0) and np.all(new <= 1)
    got = sv.METRICS[metric](sv.srgb_to_lab(base), sv.srgb_to_lab(new))
    assert got == pytest.approx(target, abs=1e-3)


def test_grey_falls_back_to_lightness():
    new = sv.find_variant(np.array([0.5, 0.5, 0.5]), 10.0, "de2000")
    got = sv.delta_e2000(sv.srgb_to_lab([0.5, 0.5, 0.5]), sv.srgb_to_lab(new))
    assert got == pytest.approx(10.0, abs=1e-3)


def test_make_variants_edits_only_named_diffuse(tmp_path):
    base = tmp_path / "base" / "SKIN_test.dae"
    base.parent.mkdir()
    base.write_text(DAE)
    out = tmp_path / "out"
    rows = sv.make_variants(str(base), ["sweater", "jeans"], [5.0, 20.0], str(out), metric="de2000")
    assert len(rows) == 4
    for r in rows:
        assert abs(r["dE2000"] - r["target_dE"]) < 0.01   # re-read from the written file
    v = (out / "SKIN_test_dE20.dae").read_text()
    # everything except the two diffuse numbers of sweater/jeans is byte-identical
    ma, mb = sv.list_materials(DAE), sv.list_materials(v)
    assert mb["skin-mat"]["rgba"] == ma["skin-mat"]["rgba"]
    assert mb["sweater"]["rgba"][:3] != ma["sweater"]["rgba"][:3]
    assert mb["sweater"]["rgba"][3] == 1.0
    mask = lambda text: re.sub(r"<diffuse>.*?</diffuse>", "<diffuse/>", text, flags=re.S)
    assert mask(v) == mask(DAE)          # everything outside the diffuse elements is byte-identical
    assert v.count("<diffuse>") == 3
    # skin-level delta E between base and variant = max over edited materials
    assert sv.skin_delta_e(DAE, v, ["sweater", "jeans"]) == pytest.approx(20.0, abs=0.01)
    assert sv.skin_delta_e(DAE, v, ["skin-mat"]) == pytest.approx(0.0, abs=1e-9)
    with open(out / "SKIN_test_delta_e_table.csv") as f:
        table = list(csv.DictReader(f))
    assert len(table) == 4 and {r["material"] for r in table} == {"sweater", "jeans"}
    with pytest.raises(KeyError):
        sv.make_variants(str(base), ["shoes"], [5.0], str(tmp_path / "o2"))


def test_scot_tracks_to_rows_and_yaw():
    mk = lambda sec: types.SimpleNamespace(to_sec=lambda: sec)
    mode = types.SimpleNamespace(weight=0.7, x=[1, 2, 3, 4], P=list(range(16)))
    trk = types.SimpleNamespace(id=7, existence=0.9, modes=[mode, mode])
    msg = types.SimpleNamespace(header=types.SimpleNamespace(stamp=mk(12.5)), tracks=[trk])
    rows = scot_tracks_to_rows(msg)
    assert len(rows) == 2 and rows[0][:4] == [12.5, 7, 0, 0.7] and rows[1][2] == 1 and rows[0][-1] == 0.9
    assert len(rows[0]) == 4 + 4 + 16 + 1
    empty = types.SimpleNamespace(header=msg.header, tracks=[])
    r = scot_tracks_to_rows(empty)
    assert len(r) == 1 and r[0][1] == -1
    q = types.SimpleNamespace(x=0.0, y=0.0, z=np.sin(0.4), w=np.cos(0.4))
    assert yaw_from_quaternion(q) == pytest.approx(0.8)


def test_scot_tracks_to_rows_accepts_old_and_new_type_name():
    """Bags recorded before the move carry `umap/ScotTrackArray`; new ones `frontend_msgs/ScotTrackArray`.
    The offline readers select by topic and read fields, never the type string."""
    import pathlib
    mk = lambda sec: types.SimpleNamespace(to_sec=lambda: sec)
    mode = types.SimpleNamespace(weight=1.0, x=[1, 2, 3, 4], P=list(range(16)))
    trk = types.SimpleNamespace(id=3, existence=1.0, modes=[mode])
    hdr = types.SimpleNamespace(stamp=mk(1.0))
    rows = {name: scot_tracks_to_rows(types.SimpleNamespace(_type=name, header=hdr, tracks=[trk]))
            for name in ("umap/ScotTrackArray", "frontend_msgs/ScotTrackArray")}
    assert rows["umap/ScotTrackArray"] == rows["frontend_msgs/ScotTrackArray"]
    # no reader compares a message type string
    root = pathlib.Path(__file__).resolve().parents[1]
    for f in [root / "src/scot_bench/ros_mapping.py", root / "scripts/bag_to_csv.py",
              root.parents[1] / "harness/arena/arena_metrics.py"]:
        if f.exists():
            t = f.read_text()
            assert "_type ==" not in t and "msg_type" not in t, f


def test_out_of_range_base_colour_is_clipped(tmp_path):
    dae = DAE.replace("0.1 0.1 0.3 1", "0.5 1.5 1.5 1")  # stock Arena jeans has 1.5 channels
    p = tmp_path / "s.dae"
    p.write_text(dae)
    rows = sv.make_variants(str(p), ["jeans"], [10.0], str(tmp_path / "o"))
    assert rows[0]["base_clipped"] is True
    assert rows[0]["dE2000"] == pytest.approx(10.0, abs=0.01)
