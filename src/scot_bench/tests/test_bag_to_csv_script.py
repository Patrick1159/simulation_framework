"""Runs scripts/bag_to_csv.py main() against a fake rosbag/tf2_ros/rospy (no ROS needed)."""
import csv
import importlib.util
import json
import math
import os
import sys
import types

import numpy as np
import pytest

from test_bag_mapping import boxes_msg, optical_to_world_rotation, stamp

SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts", "bag_to_csv.py")


def quat_z(yaw):
    return types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def tf_msg(t, x, y, yaw):
    return types.SimpleNamespace(transform=types.SimpleNamespace(
        translation=types.SimpleNamespace(x=x, y=y, z=0.5), rotation=quat_z(yaw)))


@pytest.fixture
def script(monkeypatch):
    # optical frame = base_link rotated so that z looks along base_link x: R_opt = Rz(yaw) * R_fixed
    def lookup(target, source, st):
        if source == "camera_optical":
            R = optical_to_world_rotation(0.0)
            # quaternion of R (axis-angle via scipy keeps the test honest)
            from scipy.spatial.transform import Rotation
            qx, qy, qz, qw = Rotation.from_matrix(R).as_quat()
            return types.SimpleNamespace(transform=types.SimpleNamespace(
                translation=types.SimpleNamespace(x=1.0, y=0.0, z=0.6),
                rotation=types.SimpleNamespace(x=qx, y=qy, z=qz, w=qw)))
        return tf_msg(st.to_sec(), 1.0, 0.0, 0.0)

    class Buffer:
        def __init__(self, cache_time=None, debug=True): pass   # the signature of tf2_ros.Buffer
        def set_transform(self, tr, who): pass
        def set_transform_static(self, tr, who): pass
        def lookup_transform(self, target, source, st): return lookup(target, source, st)

    msgs = [("/umap/3D_bounding_boxes", boxes_msg(1.0, [4], [(0.2, 0.0, 2.0)]), None),
            ("/umap/3D_bounding_boxes", boxes_msg(1.1, [], []), None),
            ("/d435/camera_info", types.SimpleNamespace(K=[550.0, 0, 320, 0, 551.0, 240, 0, 0, 1], width=640, height=480), None),
            ("/scot/tracks", types.SimpleNamespace(header=types.SimpleNamespace(stamp=stamp(1.0)), tracks=[]), None),
            ("/pedsim_simulator/simulated_agents", types.SimpleNamespace(
                header=types.SimpleNamespace(stamp=stamp(1.0)),
                agent_states=[types.SimpleNamespace(id=0, pose=types.SimpleNamespace(position=types.SimpleNamespace(x=3.0, y=0.2)),
                                                    twist=types.SimpleNamespace(linear=types.SimpleNamespace(x=0.0, y=0.0)))]), None),
            ("/tf", types.SimpleNamespace(transforms=[]), None)]

    class Bag:
        def __init__(self, path): pass
        def __enter__(self): return self
        def __exit__(self, *a): return False
        def read_messages(self, topics=None):
            for m in msgs:
                if topics is None or m[0] in topics:
                    yield m

    mods = {"rosbag": types.SimpleNamespace(Bag=Bag),
            "rospy": types.SimpleNamespace(Duration=lambda s: s, logwarn_once=lambda *a: None),
            "tf2_ros": types.SimpleNamespace(Buffer=Buffer)}
    for k, v in mods.items():
        monkeypatch.setitem(sys.modules, k, v)
    spec = importlib.util.spec_from_file_location("bag_to_csv_under_test", SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_script_writes_detection_files(script, tmp_path):
    out = str(tmp_path / "o")
    script.main(["x.bag", "--out-dir", out, "--camera-info-topic", "/d435/camera_info"])
    rows = list(csv.DictReader(open(os.path.join(out, "detections.csv"))))
    assert [r["det_id"] for r in rows] == ["4", "-1"]
    # camera at (1, 0, 0.6) looking along +x: 2 m forward, 0.2 m right (-y)
    assert (float(rows[0]["x"]), float(rows[0]["y"]), float(rows[0]["z"])) == pytest.approx((3.0, -0.2, 0.6), abs=1e-9)
    assert float(rows[0]["cz"]) == 2.0
    cam = list(csv.DictReader(open(os.path.join(out, "camera_optical.csv"))))
    assert len(cam) == 2 and float(cam[0]["yaw"]) == pytest.approx(0.0, abs=1e-9)
    meta = json.load(open(os.path.join(out, "meta.json")))
    assert meta["fx"] == 550.0 and meta["n_det_frames"] == 2 and meta["image_width"] == 640
    assert os.path.exists(os.path.join(out, "gt.csv")) and os.path.exists(os.path.join(out, "tracker.csv"))
    with pytest.raises(SystemExit):
        script.main(["x.bag", "--out-dir", out])


def test_script_image_box_columns_and_misalignment(script, tmp_path, monkeypatch):
    """2D boxes of the same stamp give box_from_2d=1; a misaligned list is counted and reconstructed."""
    from test_bag_mapping import _msg2d, _forward_box
    fb = _forward_box(0, 40, 100, 300, 3.0, 3.4, fx=550.0, fy=551.0, px=320, py=240)
    b3 = boxes_msg(1.0, [4], [fb[:3]], sizes=[fb[3:]])
    b3b = boxes_msg(1.1, [4], [fb[:3]], sizes=[fb[3:]])
    msgs = [("/umap/3D_bounding_boxes", b3, None), ("/umap/3D_bounding_boxes", b3b, None),
            ("/umap/2D_bounding_boxes", _msg2d(1.0, [4], [(0, 100, 40, 200)]), None),
            ("/umap/2D_bounding_boxes", _msg2d(1.1, [4, 9], [(0, 100, 40, 200), (5, 5, 5, 5)]), None),   # misaligned
            ("/d435/camera_info", types.SimpleNamespace(K=[550.0, 0, 320, 0, 551.0, 240, 0, 0, 1], width=640, height=480), None)]

    class Bag2:
        def __init__(self, path): pass
        def __enter__(self): return self
        def __exit__(self, *a): return False
        def read_messages(self, topics=None):
            for m in msgs:
                if topics is None or m[0] in topics:
                    yield m
    monkeypatch.setattr(script.rosbag, "Bag", Bag2)
    out = str(tmp_path / "o2")
    script.main(["x.bag", "--out-dir", out, "--camera-info-topic", "/d435/camera_info"])
    rows = list(csv.DictReader(open(os.path.join(out, "detections.csv"))))
    assert [r["box_from_2d"] for r in rows] == ["1", "0"]
    assert float(rows[0]["u_max"]) == 40.0 and float(rows[1]["u_max"]) == pytest.approx(40.0, abs=1e-3)
    assert float(rows[0]["img_w"]) == 640.0
    meta = json.load(open(os.path.join(out, "meta.json")))
    assert (meta["n_det_frames_box_from_2d"], meta["n_det_frames_box_from_3d"], meta["n_det_frames_box_misaligned"]) == (1, 1, 1)


def _f64(rows, names=None, ncols=None, flat=False):
    """std_msgs/Float64MultiArray stand-in: layout.dim[0] = rows, dim[1] = cols (label = comma list), data row-major."""
    dim = lambda size, label: types.SimpleNamespace(size=size, label=label, stride=0)
    ncols = ncols if ncols is not None else (len(rows[0]) if rows else len(names or []))
    if flat:
        return types.SimpleNamespace(layout=types.SimpleNamespace(dim=[]), data=[v for r in rows for v in r])
    return types.SimpleNamespace(layout=types.SimpleNamespace(dim=[dim(len(rows), "tracks"), dim(ncols, ",".join(names or []))]),
                                 data=[v for r in rows for v in r])


def test_script_freespace_logs(script, tmp_path, monkeypatch):
    """tracks_debug / freespace_stats / slots / static_lethal: decoded, an empty frame writes nothing, a malformed frame is skipped and counted."""
    T = lambda t: types.SimpleNamespace(stamp=stamp(t))
    names = ["t", "track_id", "x"]
    grid = types.SimpleNamespace(header=T(2.0), data=[0, 100, 0, 0, 254, 0], info=types.SimpleNamespace(
        width=3, resolution=0.5, origin=types.SimpleNamespace(position=types.SimpleNamespace(x=10.0, y=20.0))))
    obs = lambda i, r, g, p: types.SimpleNamespace(id=i, pose=types.SimpleNamespace(position=types.SimpleNamespace(x=i + 0.5, y=-1.0)), radius=r,
                                                   gaussians=[0] * g, probabilities=[p] * g)
    msgs = [("/scot/tracks_debug", _f64([], names, ncols=3), None),                             # empty frame first: header still known
            ("/scot/tracks_debug", _f64([[1.0, 7.0, 0.1], [1.0, 8.0, 0.2]], names), None),
            ("/scot/tracks_debug", types.SimpleNamespace(layout=_f64([[1.0] * 3], names).layout, data=[1.0, 2.0]), None),   # malformed
            ("/scot/freespace_stats", _f64([list(range(10))], None, flat=True), None),
            ("/doa_obstacles_tmpc", types.SimpleNamespace(header=T(1.5), obstacles=[obs(3, 0.3, 2, 0.6), obs(4, 0.0, 0, 0.0)]), None),
            ("/scot_arena/static_costmap_3hz", grid, None)]

    class Bag3:
        def __init__(self, path): pass
        def __enter__(self): return self
        def __exit__(self, *a): return False
        def read_messages(self, topics=None):
            for m in msgs:
                if topics is None or m[0] in topics:
                    yield m
    monkeypatch.setattr(script.rosbag, "Bag", Bag3)
    out = str(tmp_path / "o3")
    script.main(["x.bag", "--out-dir", out])
    rd = lambda n: list(csv.DictReader(open(os.path.join(out, n))))
    td = rd("tracks_debug.csv")
    assert [(r["t"], r["track_id"], r["x"]) for r in td] == [("1.0", "7.0", "0.1"), ("1.0", "8.0", "0.2")]
    assert [float(v) for v in rd("freespace_stats.csv")[0].values()] == list(range(10)) and list(rd("freespace_stats.csv")[0])[:3] == ["t", "mode", "depth_ok"]
    sl = rd("slots.csv")
    assert [(r["slot"], r["id"], r["radius"], r["n_modes"], r["prob0"]) for r in sl] == [("0", "3", "0.3", "2", "0.6"), ("1", "4", "0.0", "0", "nan")]
    lt = [(float(r["t"]), float(r["x"]), float(r["y"])) for r in rd("static_lethal.csv")]
    assert lt == [(2.0, 10.75, 20.25), (2.0, 10.75, 20.75)]            # cells (row 0, col 1) and (row 1, col 1)
    meta = json.load(open(os.path.join(out, "meta.json")))
    assert meta["tracks_debug_rows"] == 2 and meta["tracks_debug_frames_bad"] == 1


def test_script_without_freespace_topics_writes_none(script, tmp_path):
    out = str(tmp_path / "o4")
    script.main(["x.bag", "--out-dir", out])
    for n in ("tracks_debug.csv", "freespace_stats.csv", "slots.csv", "static_lethal.csv"):
        assert not os.path.exists(os.path.join(out, n))
