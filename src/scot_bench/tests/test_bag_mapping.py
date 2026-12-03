import math
import types

import numpy as np
import pytest

from scot_bench.io_csv import (CAMERA_OPTICAL_HEADER, DET_HEADER, CameraTrack, DetFrame, load_camera_optical_csv,
                               load_detections_csv)
from csv_writers import write_camera_optical_csv, write_detections_csv
from scot_bench.ros_mapping import (appearance_result_to_rows, boxes3d_to_det_rows, camera_optical_row,
                                    quat_to_matrix, transform_to_rt)


def stamp(sec):
    return types.SimpleNamespace(to_sec=lambda: sec)


def boxes_msg(sec, ids, xyz, sizes=None, frame="camera_optical"):
    n = len(ids)
    sizes = sizes or [(0.5, 1.7, 0.4)] * n
    return types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=stamp(sec), frame_id=frame), box_ids=list(ids),
        image_width=640, image_height=480, x=[p[0] for p in xyz], y=[p[1] for p in xyz], z=[p[2] for p in xyz],
        width=[s[0] for s in sizes], height=[s[1] for s in sizes], thickness=[s[2] for s in sizes], mask=[])


def optical_to_world_rotation(yaw, pitch=0.0):
    """Optical frame (x right, y down, z forward) of a camera heading `yaw`, looking `pitch` up."""
    fwd = np.array([math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), math.sin(pitch)])
    right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    down = np.cross(fwd, right)
    return np.stack([right, down, fwd], axis=1)


def test_quaternion_matrix():
    q = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(0.3), w=math.cos(0.3))
    R = quat_to_matrix(q)
    assert R[:2, :2] == pytest.approx(np.array([[math.cos(0.6), -math.sin(0.6)], [math.sin(0.6), math.cos(0.6)]]))
    tf = types.SimpleNamespace(transform=types.SimpleNamespace(
        translation=types.SimpleNamespace(x=1.0, y=2.0, z=3.0), rotation=q))
    R2, t2 = transform_to_rt(tf)
    assert np.allclose(R2, R) and np.allclose(t2, [1, 2, 3])


def test_boxes_to_rows_transform_and_camera_axes_kept():
    R = optical_to_world_rotation(math.pi / 2)             # camera looks along +y
    t = np.array([1.0, -2.0, 0.6])
    msg = boxes_msg(12.5, [7, 9], [(0.5, 0.1, 3.0), (-1.0, 0.0, 5.0)])
    rows = boxes3d_to_det_rows(msg, R, t)
    assert len(rows) == 2 and len(rows[0]) == len(DET_HEADER)
    r = dict(zip(DET_HEADER, rows[0]))
    assert (r["t"], r["det_id"]) == (12.5, 7)
    assert (r["cx"], r["cy"], r["cz"]) == pytest.approx((0.5, 0.1, 3.0))           # camera axes kept
    # 3 m forward = +3 in world y; 0.5 m to the right of a camera looking +y = +0.5 in world x
    assert (r["x"], r["y"], r["z"]) == pytest.approx((1.0 + 0.5, -2.0 + 3.0, 0.6 - 0.1))
    assert (r["width"], r["height"], r["thickness"]) == (0.5, 1.7, 0.4)
    row = camera_optical_row(12.5, R, t)
    assert row == pytest.approx([12.5, 1.0, -2.0, math.pi / 2, 0.6, 0.0])
    assert len(row) == len(CAMERA_OPTICAL_HEADER)
    assert camera_optical_row(0.0, optical_to_world_rotation(0.4, 0.2), t)[3:6:2] == pytest.approx([0.4, 0.2])


def test_empty_and_inconsistent_messages():
    R, t = np.eye(3), np.zeros(3)
    rows = boxes3d_to_det_rows(boxes_msg(1.0, [], []), R, t)
    assert len(rows) == 1 and rows[0][1] == -1 and math.isnan(rows[0][2])
    bad = boxes_msg(1.0, [1, 2], [(0, 0, 1), (0, 0, 2)])
    bad.z = [1.0]
    assert boxes3d_to_det_rows(bad, R, t) is None


def test_csv_roundtrip_with_empty_frame(tmp_path):
    R, t = optical_to_world_rotation(0.0), np.array([0.0, 0.0, 0.5])
    rows = boxes3d_to_det_rows(boxes_msg(1.0, [3], [(0.0, 0.0, 2.0)]), R, t)
    rows += boxes3d_to_det_rows(boxes_msg(1.1, [], []), R, t)
    frames = [DetFrame(r[0], [r[1]], r[2:5], r[5:8], r[8:11]) if r[1] >= 0 else DetFrame(r[0], [], [], [], [])
              for r in rows]
    p = str(tmp_path / "d.csv")
    write_detections_csv(p, frames)
    back = load_detections_csv(p)
    assert [len(f) for f in back] == [1, 0] and back[0].odom[0] == pytest.approx([2.0, 0.0, 0.5])
    assert back[0].cam[0] == pytest.approx([0.0, 0.0, 2.0])
    c = CameraTrack([1.0, 1.1], [[0, 0], [0.1, 0]], [0.0, 0.0], [0.5, 0.5], [0.0, 0.0])
    pc = str(tmp_path / "c.csv")
    write_camera_optical_csv(pc, c)
    cb = load_camera_optical_csv(pc)
    assert cb.index(1.1) == 1 and cb.index(5.0) == -1 and cb.z[0] == 0.5


def test_csv_loaders_reject_a_file_without_their_header(tmp_path):
    """A corrupt csv (no header, foreign header) raises, so the metrics block that reads it is marked metrics_error; a header-only file is empty, not an error."""
    from scot_bench.io_csv import TRACKER_HEADER, load_camera_csv, load_gt_csv, load_tracker_csv
    bad = tmp_path / "bad.csv"
    for text in ("garbage\n", "", "t,x,y\n1.0,2,3\n"):
        bad.write_text(text)
        for load in (load_tracker_csv, load_detections_csv, load_gt_csv, load_camera_csv, load_camera_optical_csv):
            with pytest.raises(ValueError, match="header lacks"):
                load(str(bad))
    ok = tmp_path / "ok.csv"
    ok.write_text(",".join(TRACKER_HEADER) + "\n")
    assert len(load_tracker_csv(str(ok))) == 0
    ok.write_text(",".join(DET_HEADER) + "\n")
    assert load_detections_csv(str(ok)) == []


def test_appearance_result_rows():
    emb = [types.SimpleNamespace(data=[0.6, 0.8]), types.SimpleNamespace(data=[])]
    msg = types.SimpleNamespace(header=types.SimpleNamespace(stamp=stamp(3.0)), det_ids=[4, 5], valid=[True, False],
                                embeddings=emb)
    assert appearance_result_to_rows(msg) == [[3.0, 4, 1, 0.6, 0.8], [3.0, 5, 0]]


# ------------------------------------------------------------ image-box columns (2026-11-07)
def _forward_box(u_x, u_w, y_up, y_down, d_near, d_far, fx=337.2, fy=337.2, px=320.5, py=240.5):
    """umap::boxGeometryFromUVBox (box_geometry.h) in Python: the published (cx,cy,cz,w,h,t)."""
    uc, vc = u_x + u_w / 2.0, (y_up + y_down) / 2.0
    xf, yf = (uc - px) * d_near / fx, (vc - py) * d_near / fy
    fn = math.sqrt(xf * xf + yf * yf + d_near * d_near)
    tv = (d_far - d_near) * fn / d_near
    sc = (fn + tv / 2.0) / fn
    return (xf * sc, yf * sc, d_near * sc, max(0.1, u_w * d_near / fx), max(0.1, (y_down - y_up) * d_near / fy), max(0.1, tv))


def test_box_px_from_3d_inverts_the_detector_geometry():
    from scot_bench.ros_mapping import box_px_from_3d
    for (u_x, u_w, y_up, y_down, dn, df) in [(0, 40, 100, 300, 3.0, 3.4), (600, 40, 200, 330, 5.5, 6.0),
                                              (250, 30, 150, 280, 2.0, 2.45), (10, 200, 120, 340, 4.0, 4.9)]:
        cx, cy, cz, w, h, t = _forward_box(u_x, u_w, y_up, y_down, dn, df)
        got = box_px_from_3d(cx, cy, cz, w, h, t, 337.2, 337.2, 320.5, 240.5)
        assert got == pytest.approx((u_x, u_x + u_w, y_up, y_down), abs=1e-6)
    assert all(math.isnan(v) for v in box_px_from_3d(0.0, 0.0, -1.0, 0.3, 1.0, 0.4, 337.2, 337.2, 320.5, 240.5))


def _msg2d(sec, ids, boxes, w=640, h=480):
    return types.SimpleNamespace(header=types.SimpleNamespace(stamp=stamp(sec)), box_ids=list(ids), image_width=w, image_height=h,
                                 x=[b[0] for b in boxes], y=[b[1] for b in boxes],
                                 width=[b[2] for b in boxes], height=[b[3] for b in boxes])


def test_det_rows_image_box_columns():
    from scot_bench.ros_mapping import BoxMisalignment
    R, t = np.eye(3), np.zeros(3)
    fb = _forward_box(0, 40, 100, 300, 3.0, 3.4)
    msg = boxes_msg(1.0, [0, 1], [fb[:3], (0.0, 0.0, 4.0)], sizes=[fb[3:], (0.4, 1.7, 0.4)])
    r2d = boxes3d_to_det_rows(msg, R, t, _msg2d(1.0, [0, 1], [(0, 100, 40, 200), (300, 100, 20, 200)]), (337.2, 337.2, 320.5, 240.5))
    d = dict(zip(DET_HEADER, r2d[0]))
    assert (d["u_min"], d["u_max"], d["img_w"], d["img_h"], d["box_from_2d"]) == (0, 40, 640, 480, 1)
    r3d = boxes3d_to_det_rows(msg, R, t, None, (337.2, 337.2, 320.5, 240.5))
    d = dict(zip(DET_HEADER, r3d[0]))
    assert (d["u_min"], d["u_max"], d["box_from_2d"]) == (pytest.approx(0, abs=1e-6), pytest.approx(40, abs=1e-6), 0)
    rn = boxes3d_to_det_rows(msg, R, t)
    assert math.isnan(rn[0][len(DET_HEADER) - 7]) and len(rn[0]) == len(DET_HEADER)
    with pytest.raises(BoxMisalignment):                       # different length
        boxes3d_to_det_rows(msg, R, t, _msg2d(1.0, [0], [(0, 100, 40, 200)]))
    with pytest.raises(BoxMisalignment):                       # same length, different ids
        boxes3d_to_det_rows(msg, R, t, _msg2d(1.0, [0, 5], [(0, 100, 40, 200), (300, 100, 20, 200)]))
    empty = boxes3d_to_det_rows(boxes_msg(2.0, [], []), R, t)
    assert len(empty) == 1 and len(empty[0]) == len(DET_HEADER) and empty[0][1] == -1
