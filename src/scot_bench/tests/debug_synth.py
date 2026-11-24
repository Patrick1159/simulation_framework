"""Synthetic ROS-like messages (SimpleNamespace) for the run-debugger tests. No ROS needed."""
import math
import struct
import io
import types

import numpy as np

from scot_bench.debug_data import pack_jpeg

NS = types.SimpleNamespace
T0 = 100.0


def stamp(sec):
    return NS(to_sec=lambda: sec, secs=int(sec), nsecs=int(round((sec - int(sec)) * 1e9)))


def header(sec, frame=""):
    return NS(stamp=stamp(sec), frame_id=frame, seq=0)


def quat_z(yaw):
    return NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def pt(x, y, z=0.0):
    return NS(x=x, y=y, z=z)


# camera optical frame (x right, y down, z forward) in a base_link whose x points forward, z up
OPT_Q = (-0.5, 0.5, -0.5, 0.5)


def tf_msg(sec, parent, child, trans, quat):
    return NS(transforms=[NS(header=header(sec, parent), child_frame_id=child,
                             transform=NS(translation=pt(*trans), rotation=NS(x=quat[0], y=quat[1], z=quat[2], w=quat[3])))])


def robot_x(t):
    return 0.5 * (t - T0)


def gt_pos(t):
    return np.array([3.0, 0.8 - 0.5 * (t - T0)])


def marker_segments(points, rgba, t):
    mk = []
    for a, b in zip(points[:-1], points[1:]):
        mk.append(NS(action=0, type=5, points=[pt(*a), pt(*b)], color=NS(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])))
    return NS(header=header(t, "map"), markers=mk)


def compressed_depth_msg(sec, depth_m, A=500.0, B=5.0):
    from PIL import Image
    d = np.where(np.isfinite(depth_m), A / np.clip(depth_m, 1e-3, None) + B, 0).astype(np.uint16)
    b = io.BytesIO()
    Image.fromarray(d).save(b, format="PNG")
    return NS(header=header(sec, "d435_link"), format="32FC1; compressedDepth png",
              data=struct.pack("<iff", 0, A, B) + b.getvalue())


def rgb_array(t, w=640, h=480):
    img = np.zeros((h, w, 3), np.uint8)
    img[:] = (90, 120, 150)
    cx = int(320 + 100 * math.sin(t))
    img[200:420, cx - 40:cx + 40] = (200, 60, 60)
    return img


def make_messages(duration=2.0, with_images=True, with_perception=True, with_planner=True):
    """-> sorted list of (topic, msg, t_bag)."""
    out = []
    add = lambda topic, msg, t: out.append((topic, msg, t))  # noqa: E731
    add("/tf_static", tf_msg(T0, "base_link", "d435_color_optical_frame", (0.1, 0, 0.18), OPT_Q), T0)
    add("/tf_static", tf_msg(T0, "odom", "world", (0, 0, 0), (0, 0, 0, 1)), T0)
    n = int(duration * 30) + 1
    for i in range(n):
        t = T0 + i / 30.0
        q = quat_z(0.0)
        add("/tf", tf_msg(t, "odom", "base_link", (robot_x(t), 0, 0), (q.x, q.y, q.z, q.w)), t)
        add("/odom", NS(header=header(t, "odom"), pose=NS(pose=NS(position=pt(robot_x(t), 0), orientation=q)),
                        twist=NS(twist=NS(linear=pt(0.5, 0), angular=pt(0, 0, 0.05)))), t)
        add("/mpc/cmd_vel_raw", NS(linear=pt(0.5, 0), angular=pt(0, 0, 0.05)), t)
        add("/cmd_vel", NS(linear=pt(0.5 if t < T0 + 1.5 else 0.0, 0), angular=pt(0, 0, 0.05)), t)
        add("/mpc/status", NS(header=header(t), success=True, solve_time_ms=3.0 + math.sin(t), cost=1.0,
                              status_text=""), t)
        add("/scot/perception_ok", NS(data=True), t)
        add("/scot/safety_stop", NS(data=t >= T0 + 1.5), t)
        add("/obstacles", NS(header=header(t, "world"), obstacles=[NS(
            id=0, position=pt(*gt_pos(t)), velocity=pt(0, -0.5), radius=0.3)]), t)
    add("/move_base_simple/goal", NS(header=header(T0), pose=NS(position=pt(6, 0), orientation=quat_z(0))), T0)
    add("/d435/camera_info", NS(header=header(T0, "d435_link"), K=[554.38, 0, 320.5, 0, 554.38, 240.5, 0, 0, 1],
                                width=640, height=480), T0)
    if with_perception:
        for i in range(int(duration * 10)):
            t = T0 + i / 10.0
            p = gt_pos(t) + np.array([0.05, 0.02])
            P = np.diag([0.04, 0.09, 0.02, 0.02]).flatten().tolist()
            modes = [NS(weight=1.0, x=[p[0], p[1], 0.0, -0.5], P=P)]
            if t > T0 + 1.0:
                modes = [NS(weight=0.6, x=[p[0], p[1], 0.0, -0.5], P=P),
                         NS(weight=0.4, x=[p[0] + 0.6, p[1] + 0.3, 0.1, -0.4], P=P)]
            tr = NS(id=3, status=1, mover=True, existence=0.93, radius=0.3, z=0.9, height=1.7, last_update=t,
                    modes=modes, episode_id=1 if len(modes) > 1 else -1, ambiguity_mass=0.4 if len(modes) > 1 else 0.0,
                    n_candidates=2, appearance_margin=float("nan"))
            add("/scot/tracks", NS(header=header(t, "odom"), tracks=[tr]), t)
            add("/scot/tracker_ms", NS(data=2.0 + 0.1 * i), t)
            # detections: optical frame of the camera at 0.1 m ahead of base, height 0.18
            pc = np.array([gt_pos(t)[0] - robot_x(t) - 0.1, 0.0, 0.0])
            xo = -(gt_pos(t)[1])           # optical x = -base y
            add("/umap/3D_bounding_boxes", NS(header=header(t, "d435_color_optical_frame"), box_ids=[0],
                                              image_width=640, image_height=480, x=[xo], y=[-0.72], z=[pc[0]],
                                              width=[0.5], height=[1.7], thickness=[0.4], mask=[]), t)
            u = 320 + 554.38 * xo / pc[0]
            add("/umap/2D_bounding_boxes", NS(header=header(t, "d435_color_optical_frame"), box_ids=[0], image_width=640,
                                              image_height=480, x=[int(u - 40)], y=[120], width=[80], height=[260]), t)
            # modes handed to the planner
            gs, probs = [], []
            for k, m in enumerate(modes):
                poses = []
                for s in range(10):
                    poses.append(NS(pose=NS(position=pt(m.x[0] + m.x[2] * 0.2 * s, m.x[1] + m.x[3] * 0.2 * s),
                                            orientation=quat_z(-math.pi / 2))))
                gs.append(NS(mean=NS(poses=poses), major_semiaxis=[0.2 + 0.03 * s for s in range(10)],
                             minor_semiaxis=[0.1 + 0.01 * s for s in range(10)]))
                probs.append(m.weight * 0.93)
            add("/doa_obstacles_tmpc", NS(header=header(t, "odom"), obstacles=[NS(
                id=3, pose=NS(position=pt(p[0], p[1])), gaussians=gs, probabilities=probs)]), t)
            if i == 5:
                add("/scot/appearance_request", NS(header=header(t, "d435_color_optical_frame"), det_ids=[0],
                                                   box_x=[int(u - 40)], box_y=[120], box_w=[80], box_h=[260],
                                                   depth_min=[1.0], depth_max=[3.0], reason=[1]), t)
                add("/scot/appearance_result", NS(header=header(t), det_ids=[0], valid=[True], embeddings=[]), t + 0.05)
    if with_planner:
        for i in range(int(duration * 10)):
            t = T0 + i / 10.0
            xs = [(robot_x(t) + 0.3 * s, 0.05 * s * s * 0.1) for s in range(12)]
            add("/mpc_planner/planned_trajectory", marker_segments(xs, (0.5, 0.5, 0.5, 0.2), t), t)
            cands = marker_segments(xs, (131 / 255., 10 / 255., 72 / 255., 1.0), t)
            alt = marker_segments([(x, -y - 0.5) for x, y in xs], (0.2, 0.6, 0.3, 1.0), t)
            cands.markers += alt.markers
            add("/mpc_planner/guidance_constraints/optimized_trajectories", cands, t)
    if with_images:
        for i in range(int(duration * 10)):
            t = T0 + i / 10.0
            add("/dbg/rgb/compressed", NS(header=header(t, "d435_link"), format="jpeg",
                                          data=pack_jpeg(rgb_array(t))), t)
            d = np.full((480, 640), 4.0, np.float32)
            d[200:420, 280:360] = 2.0
            add("/dbg/depth/compressedDepth", compressed_depth_msg(t, d), t)
    out.sort(key=lambda r: r[2])
    return out


class FakeSource:
    """Implements the debug_render source interface on an in-memory message list."""

    IMAGE_TOPICS = ("/dbg/rgb/compressed", "/dbg/depth/compressedDepth", "/d435/image_raw/compressed",
                    "/d435/depth/image_raw/compressedDepth")

    def __init__(self, msgs):
        self.msgs = msgs

    def topics(self):
        return {t for t, _, _ in self.msgs}

    def iter_messages(self, topics):
        s = set(topics)
        for t, m, tb in self.msgs:
            if t in s:
                yield t, m, tb

    def iter_image_stamps(self, topic):
        for t, m, _ in self.msgs:
            if t == topic:
                yield m.header.stamp.to_sec()

    def iter_images(self, topic, stamps):
        for t, m, tb in self.msgs:
            if t == topic and int(round(m.header.stamp.to_sec() * 1e6)) in stamps:
                yield m, tb


def make_arena_messages(duration=2.0, **kw):
    """make_messages() re-labelled the way an Arena-Rosnav run bag looks: namespace /jackal, slashed odom /
    base_link frame ids in /tf (and none in /tf_static), `map -> jackal/odom` static, camera optical frame
    jackal/rgbd_camera_optical_frame, pedsim AgentStates with string ids, /scot_arena/goal."""
    ren = {"/odom": "/jackal/odom", "/cmd_vel": "/jackal/cmd_vel", "/move_base_simple/goal": "/scot_arena/goal",
           "/dbg/rgb/compressed": "/jackal/rgbd/rgb/image_raw/compressed",
           "/dbg/depth/compressedDepth": "/jackal/rgbd/depth/cdepth/compressedDepth",
           "/d435/camera_info": "/jackal/rgbd/rgb/camera_info"}
    optical = "jackal/rgbd_camera_optical_frame"
    out = []
    for topic, msg, t in make_messages(duration, **kw):
        if topic == "/obstacles":                                   # -> pedsim_msgs/AgentStates
            o = msg.obstacles[0]
            msg = NS(header=header(t, "odom"), agent_states=[NS(
                id="ped101", pose=NS(position=o.position), twist=NS(linear=o.velocity))])
            topic = "/pedsim_simulator/simulated_agents"
        elif topic == "/odom":
            msg.header.frame_id = "/jackal/odom"
            msg.child_frame_id = "/jackal/base_link"
        elif topic in ("/tf", "/tf_static"):
            tr = msg.transforms[0]
            if tr.child_frame_id == "base_link":                    # dynamic odom -> base_link
                tr.header.frame_id, tr.child_frame_id = "/jackal/odom", "/jackal/base_link"
            elif tr.child_frame_id == "d435_color_optical_frame":
                tr.header.frame_id, tr.child_frame_id = "jackal/base_link", optical
            else:                                                   # odom -> world: identity map -> jackal/odom
                tr.header.frame_id, tr.child_frame_id = "map", "jackal/odom"
        elif topic.startswith("/umap/") or topic == "/scot/appearance_request":
            msg.header.frame_id = optical
        elif topic == "/jackal/rgbd/rgb/camera_info" or topic == "/d435/camera_info":
            msg.header.frame_id = optical
        elif topic == "/dbg/rgb/compressed":
            msg.header.frame_id, msg.format = optical, "rgb8; jpeg compressed bgr8"
        elif topic == "/dbg/depth/compressedDepth":
            msg.header.frame_id = optical
        out.append((ren.get(topic, topic), msg, t))
    return out
