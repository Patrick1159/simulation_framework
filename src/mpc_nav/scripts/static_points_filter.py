#!/usr/bin/env python3
"""Static-channel point filter: /umap/nonground_points minus the footprints of what the adapter exports -> /scot/static_points.

Input   nonground cloud (camera frame, umap `static_cloud`), the adapter's published ObstacleArray (/doa_obstacles_tmpc).
Output  /scot/static_points: same frame and stamp, same points except those inside the footprint of any exported mode: a disc of radius
        r_i + `body_half_width_m` around the mode's centre. r_i = the obstacle's own radius ObstacleGMM.radius (an obstacle with
        radius <= 0, an old publisher, gets `exclusion_radius_m`); body_half_width_m = 0.32 m = half of the lateral width of the walking actor
        skin, measured on the Arena actor skins (linear blend skinning of the skin DAE with the walk animation DAE, max over the gait cycle:
        0.29-0.32 m over the eight skins measured; the old fixed 0.10 m margin was smaller than the body the disc does not cover).
        Time alignment: every exported mode is a constant-velocity track published at `now` (poses at now + (k+1) dt); its centre is moved
        to the CLOUD's stamp (scot_static.mode_centers: x(t_cloud) = x(now) + v (t_cloud - now), backwards when the cloud is older than the
        message) before the footprint test, so the footprint sits where the exported pedestrian is when the depth image was taken.
        costmap_2d marks/clears from the filtered cloud.
        /scot/static_filter_stats (Float64MultiArray): [cloud_stamp, publish_time, n_in, n_removed, n_centres, proc_ms].
        Optional measurement (`~leak_log`, default <RUN_DIR>/static_leak.csv, needs the simulator's GT agents on `~gt_agents_topic`; it does
        not change the output): per cloud, the number of non-ground points within `leak_radius_m` (0.7 m) of any GT pedestrian (GT interpolated to the
        cloud stamp), not on the known static world (within 0.15 m of a known wall / rack / clutter cell, same map as the static decay gate), before the filter (n_in_near), after it (n_leak), and what the old rule (r_i + 0.10 m) would have left (n_leak_old_rule), the nearest
        distance of a leaking point to the camera, and the distance between each GT pedestrian and the nearest exported centre (align_err_mean /
        align_err_max, the time-alignment error of the exported pose at the cloud stamp).
The ground cloud needs no filtering (clearing only) and goes to the costmap directly. Rule and maths: scot_static.py.
No obstacle message yet = nothing exported = nothing removed. An obstacle message older than `t_stale` s is ignored for points
newer than it by more than that (the adapter republishes at 20 Hz; silence means it is down, and nothing is exported).
"""
import csv
import os
import re
import sys
import time
from collections import deque

import numpy as np
import rospy
import tf2_ros
from mpc_planner_msgs.msg import ObstacleArray
from pedsim_msgs.msg import AgentStates
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64MultiArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scot_static as ss  # noqa: E402
import static_leak as sl  # noqa: E402

BODY_HALF_WIDTH_M = 0.32     # m, see the module docstring (measured, not tuned)
AGENT_ID_RE = re.compile(r'^ped(\d+)$')
LEAK_COLUMNS = ('t_cloud', 'n_in', 'n_in_near_all', 'n_in_near', 'n_leak', 'n_leak_old_rule', 'n_leak_exported', 'n_leak_unexported', 'leak_min_cam_dist', 'n_gt', 'n_centres',
                'align_err_mean', 'align_err_max')


def cloud_to_xyz(msg):
    """(n,3) float32 array of a PointCloud2 with float32 x,y,z fields (any layout)."""
    off = {f.name: f.offset for f in msg.fields}
    dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                   'offsets': [off['x'], off['y'], off['z']], 'itemsize': msg.point_step})
    n = msg.width * msg.height
    a = np.frombuffer(msg.data, dtype=dt, count=n)
    return np.stack([a['x'], a['y'], a['z']], axis=1)


def xyz_to_cloud(header, xyz):
    msg = PointCloud2()
    msg.header = header
    msg.height, msg.width = 1, xyz.shape[0]
    from sensor_msgs.msg import PointField
    msg.fields = [PointField('x', 0, PointField.FLOAT32, 1), PointField('y', 4, PointField.FLOAT32, 1),
                  PointField('z', 8, PointField.FLOAT32, 1)]
    msg.is_bigendian = False
    msg.point_step, msg.row_step = 12, 12 * xyz.shape[0]
    msg.is_dense = True
    msg.data = np.ascontiguousarray(xyz, dtype='<f4').tobytes()
    return msg


class StaticPointsFilter:
    def __init__(self):
        p = rospy.get_param
        self.track_frame = p('~track_frame', 'odom')
        self.radius = float(p('~exclusion_radius_m', 0.40))   # fallback for r_i <= 0: planner obstacle_radius 0.3 + 0.1
        self.body_hw = float(p('~body_half_width_m', BODY_HALF_WIDTH_M))   # added to every obstacle's own radius: the actor body is wider than the disc
        self.margin = self.body_hw + float(p('~exclusion_margin_m', 0.0))  # removal radius = r_i + margin
        self.old_margin = 0.10                                # the former rule, only for the leak comparison
        self.dt = float(p('~dt', 0.2))                        # spacing of the adapter's predicted poses
        self.t_stale = float(p('~t_stale', 0.5))
        self.in_topic = p('~input_topic', '/umap/nonground_points')
        self.obs_topic = p('~obstacles_topic', '/doa_obstacles_tmpc')
        self.out_topic = p('~output_topic', '/scot/static_points')
        self.stats_topic = p('~stats_topic', '/scot/static_filter_stats')
        self.tf_timeout = float(p('~tf_timeout_s', 0.1))
        self.last_obs = None
        self.leak_radius = float(p('~leak_radius_m', 0.7))
        run_dir = os.environ.get('RUN_DIR', '')
        leak_path = p('~leak_log', '') or (os.path.join(run_dir, 'static_leak.csv') if run_dir and os.path.isdir(run_dir) else '')
        self.gt = sl.GtBuffer()
        self.known = None
        smap = p('~static_map_dir', '') or rospy.get_param('/static_decay_gate/static_map_dir', '')
        if leak_path and smap:
            try:
                hd = p('~harness_dir', '') or rospy.get_param('/static_decay_gate/harness_dir', '/scripts')
                sys.path.insert(0, hd)
                from known_static import KnownStatic
                self.known = KnownStatic(smap, p('~clutter_csv', '') or rospy.get_param('/static_decay_gate/clutter_csv', ''))
            except Exception as e:  # noqa: BLE001
                rospy.logwarn('static_points_filter: no known static map for the leak log (%r): wall points near a pedestrian count as leak', e)
        self.leak_f = self.leak_w = None
        if leak_path:
            try:
                from pedsim_msgs.msg import AgentStates
                self.leak_f = open(leak_path, 'w', newline='')
                self.leak_w = csv.writer(self.leak_f)
                self.leak_w.writerow(LEAK_COLUMNS)
                rospy.Subscriber(p('~gt_agents_topic', '/pedsim_simulator/simulated_agents'), AgentStates, self.on_gt, queue_size=50)
            except Exception as e:  # noqa: BLE001
                rospy.logwarn('static_points_filter: leak log disabled: %r', e)
                self.leak_f = self.leak_w = None
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.pub = rospy.Publisher(self.out_topic, PointCloud2, queue_size=2)
        self.stats_pub = rospy.Publisher(self.stats_topic, Float64MultiArray, queue_size=10)
        rospy.Subscriber(self.obs_topic, ObstacleArray, self.on_obstacles, queue_size=1)
        rospy.Subscriber(self.in_topic, PointCloud2, self.on_cloud, queue_size=1, buff_size=2 ** 24)
        self.n_frames = self.n_tf_fail = 0
        self.n_removed_total = self.n_in_total = 0
        rospy.on_shutdown(self.summary)
        rospy.loginfo("static_points_filter: %s - footprints(%s, r_i + %.2f m body half width, fallback %.2f m, centres moved to the cloud stamp) -> %s, track frame %s, leak log %s",
                      self.in_topic, self.obs_topic, self.margin, self.radius, self.out_topic, self.track_frame, leak_path or '(off)')

    def on_obstacles(self, msg):
        self.last_obs = msg

    def on_gt(self, msg):
        d = {}
        for a in msg.agent_states:
            m = AGENT_ID_RE.match(str(a.id))
            if m:
                d[int(m.group(1))] = (a.pose.position.x, a.pose.position.y)
        if d:
            self.gt.add(msg.header.stamp.to_sec(), d)

    def exported_modes(self, obs_msg):
        """([(p0, p1)], [radius]) of every mode of every exported obstacle (radius = the obstacle's ObstacleGMM.radius);
        the obstacle pose is the mode-0 position at `now`."""
        modes, radii = [], []
        for o in obs_msg.obstacles:
            for g in o.gaussians:
                poses = g.mean.poses
                if not poses:
                    continue
                p0 = (poses[0].pose.position.x, poses[0].pose.position.y)
                p1 = (poses[1].pose.position.x, poses[1].pose.position.y) if len(poses) > 1 else None
                modes.append((p0, p1))
                radii.append(float(o.radius))
        return modes, radii

    def on_cloud(self, msg):
        t0 = time.time()
        xyz = cloud_to_xyz(msg)
        n_in = xyz.shape[0]
        centers, n_removed = np.zeros((0, 2)), 0
        out = xyz
        radii_ex = radii_old = np.zeros(0)
        obs = self.last_obs
        R = tr_xyz = None
        if n_in:
            try:
                tf = self.tf_buffer.lookup_transform(self.track_frame, msg.header.frame_id, msg.header.stamp, rospy.Duration(self.tf_timeout))
                q, tr = tf.transform.rotation, tf.transform.translation
                R, tr_xyz = ss.quat_to_rot(q.x, q.y, q.z, q.w), (tr.x, tr.y, tr.z)
            except tf2_ros.TransformException as e:
                if obs is not None and msg.header.stamp.to_sec() - obs.header.stamp.to_sec() <= self.t_stale:
                    # fail loudly, do NOT pass the unfiltered cloud on silently: it would double count; drop the frame
                    self.n_tf_fail += 1
                    rospy.logerr_throttle(2.0, "static_points_filter: no TF %s <- %s at the cloud stamp, frame DROPPED: %s",
                                          self.track_frame, msg.header.frame_id, e)
                    return
        t_pts = msg.header.stamp.to_sec()
        world = None
        if R is not None:
            world = ss.transform_points(xyz.astype(np.float64), R, tr_xyz)
        if obs is not None and n_in and R is not None:
            t_obs = obs.header.stamp.to_sec()
            if t_pts - t_obs <= self.t_stale:
                modes, radii = self.exported_modes(obs)
                centers = ss.mode_centers(modes, t_obs, t_pts, self.dt)   # time alignment: CV state moved to the cloud stamp
                radii_ex = ss.exclusion_radii(radii, self.radius, self.margin)
                radii_old = ss.exclusion_radii(radii, self.radius, self.old_margin)
                mask = ss.inside_footprints(world[:, :2], centers, radii_ex)
                out, n_removed = xyz[~mask], int(mask.sum())
        self.pub.publish(xyz_to_cloud(msg.header, out))
        self.n_frames += 1
        self.n_in_total += n_in
        self.n_removed_total += n_removed
        self.stats_pub.publish(Float64MultiArray(data=[t_pts, rospy.Time.now().to_sec(), n_in, n_removed, len(centers), (time.time() - t0) * 1e3]))
        if self.leak_w is not None and world is not None:
            gt = self.gt.at(t_pts)
            if gt is not None:
                try:
                    g_xy = np.array([gt[i] for i in sorted(gt)], float).reshape(-1, 2)
                    m_new = ss.inside_footprints(world[:, :2], centers, radii_ex) if len(centers) else np.zeros(n_in, bool)
                    m_old = ss.inside_footprints(world[:, :2], centers, radii_old) if len(centers) else np.zeros(n_in, bool)
                    ks_mask = None
                    if self.known is not None:     # points within 0.15 m of a known static cell (7 x 7 lookups at 0.05 m) are the wall / rack, not a body
                        near_gt = sl.near_any(world[:, :2], g_xy, self.leak_radius)
                        ks_mask = np.zeros(n_in, bool)
                        if near_gt.any():
                            idx = np.nonzero(near_gt)[0]
                            off = np.arange(-3, 4) * 0.05
                            hit = np.zeros(idx.size, bool)
                            for dx in off:
                                for dy in off:
                                    hit |= self.known.lookup(world[idx, 0] + dx, world[idx, 1] + dy)
                            ks_mask[idx] = hit
                    c = sl.leak_counts(world[:, :2], m_new, m_old, g_xy, centers, tr_xyz[:2], self.leak_radius, known_static=ks_mask)
                    c['t_cloud'] = t_pts
                    self.leak_w.writerow([('%.4f' % c[k]) if isinstance(c[k], float) else c[k] for k in LEAK_COLUMNS])
                    self.leak_f.flush()
                except Exception as e:  # noqa: BLE001  (measurement only: never break the filter)
                    rospy.logwarn_throttle(10.0, 'static_points_filter: leak log failed: %r', e)

    def summary(self):
        rospy.loginfo("static_points_filter: frames %d, points in %d, removed (inside exported footprints) %d, TF failures %d",
                      self.n_frames, self.n_in_total, self.n_removed_total, self.n_tf_fail)
        if self.leak_f:
            self.leak_f.close()


if __name__ == '__main__':
    rospy.init_node('static_points_filter')
    StaticPointsFilter()
    rospy.spin()
