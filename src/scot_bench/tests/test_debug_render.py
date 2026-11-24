"""End-to-end smoke test of the run debugger on a synthetic 2 s fake bag (no ROS)."""
import os
import shutil
import subprocess

import numpy as np
import pytest

from scot_bench.debug_data import ImageRec, decode_depth_compressed, image_from_msg
from scot_bench.debug_panels import DebugRenderer, RenderOpts
from scot_bench.debug_render import load_run, render_run
from debug_synth import (FakeSource, NS, compressed_depth_msg, header, make_arena_messages, make_messages, pack_jpeg,
                         rgb_array)

SIZE = (960, 540)


def test_compressed_depth_decoder_roundtrip():
    d = np.full((48, 64), 3.0, np.float32)
    d[10:20, 10:20] = np.nan
    msg = compressed_depth_msg(1.0, d)
    out = decode_depth_compressed(msg.format, msg.data)
    assert np.isnan(out[12, 12]) and out[0, 0] == pytest.approx(3.0, rel=1e-2)


def test_raw_images_are_repacked():
    rgb = rgb_array(0.0, 64, 48)
    raw = NS(header=header(1.0), height=48, width=64, encoding="rgb8", is_bigendian=0, step=192, data=rgb.tobytes())
    rec = image_from_msg("rgb", raw, 1.0)
    assert rec.fmt == "jpeg" and rec.decode().shape == (48, 64, 3)
    dep = (np.full((48, 64), 2.0, np.float32)).tobytes()
    rawd = NS(header=header(1.0), height=48, width=64, encoding="32FC1", is_bigendian=0, step=256, data=dep)
    recd = image_from_msg("depth", rawd, 1.0)
    assert recd.decode()[5, 5] == pytest.approx(2.0, abs=1e-3)


def test_load_run_extracts_streams():
    run, tmap = load_run(FakeSource(make_messages(2.0)))
    assert tmap["rgb"] == "/dbg/rgb/compressed" and tmap["gt"] == "/obstacles" and tmap["app_res"] == "/scot/appearance_result"
    assert run.t_start == pytest.approx(100.0) and run.t_end > 101.9
    assert len(run.tracks) == 20 and len(run.tmpc) == 20 and run.goal[0] == 6
    assert len(run.image_stamps["rgb"]) == 20 and run.K.fx == pytest.approx(554.38)
    T = run.tf_cam(100.5)                       # camera in odom: robot at x=0.25 plus 0.1
    assert T[0, 3] == pytest.approx(0.35, abs=1e-6)
    assert len(run.planned) == 20 and len(run.cand[0].lines) == 2
    assert run.tracks[12].tracks[0].weights.tolist() == [0.6, 0.4]


def test_frame_has_overlays_and_expected_size():
    run, _ = load_run(FakeSource(make_messages(2.0)))
    ren = DebugRenderer(run, ["rgb", "depth", "bev", "ts"], RenderOpts(title="synthetic"), 100.0, 102.0,
                        size=SIZE, n_frames=20)
    t = 101.3
    rgb = ImageRec(t, "rgb", pack_jpeg(rgb_array(t)), "jpeg")
    dep = image_from_msg("depth", compressed_depth_msg(t, np.full((480, 640), 3.0, np.float32)), t)
    # use the stamps of the real fake images so boxes / tracks line up
    frame = ren.render(t, rgb, dep, index=13)
    assert frame.shape == (SIZE[1], SIZE[0], 3) and frame.dtype == np.uint8
    assert frame.std() > 10
    # image overlays: 2-D detection box, track box, appearance request are present on the RGB panel
    kinds = [type(a).__name__ for a in ren._dyn["rgb"]]
    assert kinds.count("Rectangle") >= 2
    ecs = {tuple(np.round(a.get_edgecolor()[:3], 2)) for a in ren._dyn["rgb"] if type(a).__name__ == "Rectangle"}
    assert (0.0, 1.0, 1.0) in ecs                                       # cyan detection box
    assert len(ren._dyn["bev"]) > 10                                    # GT, tracks, ellipses, predictions, labels
    assert "missing" not in ren.foot_txt.get_text() or "appearance" not in ren.foot_txt.get_text()


def _ffprobe_frames(path):
    exe = shutil.which("ffprobe")
    if not exe:
        return None
    out = subprocess.run([exe, "-v", "error", "-count_frames", "-select_streams", "v:0", "-show_entries",
                          "stream=nb_read_frames", "-of", "csv=p=0", path], stdout=subprocess.PIPE,
                         universal_newlines=True).stdout.strip()
    return int(out) if out.isdigit() else None


def test_smoke_video_end_to_end(tmp_path):
    out = str(tmp_path / "debug.mp4")
    res = render_run(FakeSource(make_messages(2.0)), out, fps=10.0, size=SIZE, log=lambda s: None)
    assert res["frames"] in (20, 21)
    assert res["missing_topics"] and "app_req" not in res["missing_topics"]
    if res["encoder"] in ("ffmpeg", "cv2"):
        assert os.path.getsize(out) > 5000
        n = _ffprobe_frames(out)
        if n is not None:
            assert n == res["frames"]
    else:                                                                 # no encoder: PNG sequence
        pngs = sorted(os.listdir(str(tmp_path / "debug_frames")))
        assert len(pngs) == res["frames"]


def test_png_fallback_and_time_window(tmp_path):
    res = render_run(FakeSource(make_messages(2.0)), str(tmp_path / "x.mp4"), fps=5.0, t0=0.5, t1=1.5, size=SIZE,
                     encoder="png", log=lambda s: None)
    frames = os.listdir(str(tmp_path / "x_frames"))
    assert len(frames) == res["frames"] == 6


def test_bag_without_debug_topics_still_renders(tmp_path):
    """Old bags: no images / boxes / planner topics / appearance: panels are skipped with a note."""
    full = make_messages(2.0, with_images=False, with_perception=False, with_planner=False)
    msgs = [m for m in full if m[0] not in ("/obstacles",)]
    run, _ = load_run(FakeSource(msgs))
    ren = DebugRenderer(run, ["rgb", "depth", "bev", "ts"], RenderOpts(), 100.0, 102.0, size=SIZE, n_frames=3)
    frame = ren.render(101.0, None, None, index=0)
    assert frame.shape == (SIZE[1], SIZE[0], 3)
    txt = ren.foot_txt.get_text()
    assert "rgb image" in txt and "depth image" in txt and "/scot/tracks" in txt and "ground truth" in txt
    res = render_run(FakeSource(msgs), str(tmp_path / "old.mp4"), fps=2.0, size=SIZE, encoder="png",
                     log=lambda s: None)                              # no camera: regular grid
    assert res["frames"] == 5
    assert "tracks" in res["missing_topics"]


def test_single_panel_subsets(tmp_path):
    for panels in (["bev"], ["ts"], ["rgb"], ["bev", "ts"]):
        res = render_run(FakeSource(make_messages(1.0)), str(tmp_path / ("p_" + "_".join(panels) + ".mp4")),
                         panels=panels, fps=5.0, size=(640, 360), encoder="png", log=lambda s: None)
        assert res["frames"] >= 5


def test_record_debug_topic_names_resolve():
    """The /dbg/* names written by run_avoidance_exp.sh --record-debug are preferred over the raw ones."""
    from scot_bench.debug_data import resolve_topics
    avail = {"/dbg/rgb/compressed", "/dbg/depth/compressedDepth", "/dbg/boxes3d", "/umap/3D_bounding_boxes",
             "/dbg/mpc_planner/planned_trajectory", "/mpc_planner/planned_trajectory",
             "/dbg/mpc_planner/optimized_trajectories", "/dbg/mpc_planner/guidance_trajectories"}
    m = resolve_topics(avail)
    assert (m["rgb"], m["depth"], m["boxes3d"]) == ("/dbg/rgb/compressed", "/dbg/depth/compressedDepth", "/dbg/boxes3d")
    assert m["planned"] == "/dbg/mpc_planner/planned_trajectory"
    assert m["cand"] == "/dbg/mpc_planner/optimized_trajectories" and m["guid"] == "/dbg/mpc_planner/guidance_trajectories"


def test_arena_topic_names_resolve():
    """Arena-Rosnav run bag: /jackal namespace; every role resolves, v1 names still win when both exist."""
    from scot_bench.debug_data import resolve_topics
    avail = {"/jackal/odom", "/jackal/rgbd/rgb/image_raw/compressed", "/jackal/rgbd/depth/cdepth/compressedDepth",
             "/jackal/rgbd/depth/camera_info", "/jackal/rgbd/rgb/camera_info", "/jackal/cmd_vel", "/mpc/cmd_vel_raw",
             "/scot_arena/goal", "/pedsim_simulator/simulated_agents", "/umap/2D_bounding_boxes",
             "/umap/3D_bounding_boxes", "/scot/tracks", "/mpc_planner/planned_trajectory",
             "/mpc_planner/guidance_constraints/optimized_trajectories", "/mpc_planner/guidance_planner/trajectories",
             "/doa_obstacles_tmpc", "/mpc/status", "/scot/safety_stop", "/tf", "/tf_static"}
    m = resolve_topics(avail)
    assert m["odom"] == "/jackal/odom" and m["cmd"] == "/jackal/cmd_vel" and m["goal"] == "/scot_arena/goal"
    assert m["rgb"] == "/jackal/rgbd/rgb/image_raw/compressed"
    assert m["depth"] == "/jackal/rgbd/depth/cdepth/compressedDepth"
    assert m["camera_info"] == "/jackal/rgbd/rgb/camera_info"
    assert m["boxes3d"] == "/umap/3D_bounding_boxes" and m["gt"] == "/pedsim_simulator/simulated_agents"
    assert m["cand"] == "/mpc_planner/guidance_constraints/optimized_trajectories"
    assert m["guid"] == "/mpc_planner/guidance_planner/trajectories"
    assert m["planned"] == "/mpc_planner/planned_trajectory"
    assert {k for k, v in m.items() if not v} == {"perception_ok", "tracker_ms", "app_req", "app_res", "costmap", "free"}   # costmap/free: static-channel layers, not in this fixture
    assert resolve_topics(avail | {"/odom"})["odom"] == "/odom"          # v1 name preferred when both exist


def test_arena_bag_frames_and_panels(tmp_path):
    """Frames come from the bag: odom frame '/jackal/odom' (slash), camera frame from the detections; the
    image overlays, BEV and time series all get data (no 'missing' role for the Arena name set)."""
    src = FakeSource(make_arena_messages(2.0))
    run, tmap = load_run(src)
    assert run.world_frame == "jackal/odom" and run.cam_frame == "jackal/rgbd_camera_optical_frame"
    assert len(run.odom.t) > 50 and len(run.image_stamps["rgb"]) == 20 and len(run.image_stamps["depth"]) == 20
    assert run.goal[0] == 6 and run.K is not None and run.K.fx == pytest.approx(554.38)
    assert run.gt is not None and run.gt.ids == [101]
    assert len(run.cmd.t) > 50 and len(run.cmd_raw.t) > 50
    T = run.tf_cam(100.5)                                  # base 0.25 + camera mount 0.1, through '/jackal/...' frames
    assert T is not None and T[0, 3] == pytest.approx(0.35, abs=1e-6)
    ren = DebugRenderer(run, ["rgb", "depth", "bev", "ts"], RenderOpts(title="arena"), 100.0, 102.0, size=SIZE,
                        n_frames=20)
    t = 101.3
    frame = ren.render(t, ImageRec(t, "rgb", pack_jpeg(rgb_array(t)), "jpeg"),
                       image_from_msg("depth", compressed_depth_msg(t, np.full((480, 640), 3.0, np.float32)), t), index=13)
    assert frame.shape == (SIZE[1], SIZE[0], 3)
    ecs = {tuple(np.round(a.get_edgecolor()[:3], 2)) for a in ren._dyn["rgb"] if type(a).__name__ == "Rectangle"}
    assert (0.0, 1.0, 1.0) in ecs and len([a for a in ren._dyn["rgb"] if type(a).__name__ == "Rectangle"]) >= 2
    assert len(ren._dyn["bev"]) > 10
    assert not any("odometry" in m or "goal" in m or "image" in m or "/cmd_vel" in m for m in ren.missing), ren.missing
    res = render_run(src, str(tmp_path / "arena.mp4"), fps=5.0, size=(640, 360), encoder="png", log=lambda s: None)
    assert res["missing_essential"] == [] and res["world_frame"] == "jackal/odom"
    assert not any("role 'odom'" in l or "role 'rgb'" in l or "role 'gt'" in l for l in res["missing_roles"])


def test_unresolved_role_is_reported_loudly(tmp_path):
    """Bag with an odometry topic under a name the candidate list does not know: ERROR line with the
    same-type topic as hint, instead of a silently empty panel."""
    from scot_bench.debug_render import check_roles
    msgs = [(("/other/odom" if t == "/odom" else t), m, tb) for t, m, tb in make_messages(1.0)]
    src = FakeSource(msgs)
    src.topic_types = lambda: {"/other/odom": "nav_msgs/Odometry"}
    lines = []
    res = render_run(src, str(tmp_path / "x.mp4"), panels=["bev", "ts"], fps=5.0, size=(640, 360), encoder="png",
                     log=lines.append)
    assert any(l.startswith("ERROR role 'odom'") and "/other/odom" in l and "--topic odom=" in l for l in lines)
    assert len(res["missing_essential"]) == 1
    _, ess = check_roles(res["topics"], src.topics(), ["bev"])
    assert len(ess) == 1
