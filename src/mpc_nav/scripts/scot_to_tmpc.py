#!/usr/bin/env python3
"""SCOT v2 -> T-MPC adapter.

/scot/tracks (umap/ScotTrackArray) -> mpc_planner_msgs/ObstacleArray.

* The latest belief is kept and republished by a timer at `rate` Hz,
  propagated to now (latency compensation, exact CV, same sigma_a as the
  tracker).  There is no watchdog that publishes an empty array: an empty
  /scot/tracks message means "observed, nothing tracked", the absence of
  messages means "unknown" and is signalled by /scot/perception_ok = False.
* Nothing is published before the first /scot/tracks message.
* Every exported track is passed on with its existence probability (TENTATIVE, CONFIRMED and
  COASTING alike); there is no existence threshold here.  The planner weighs a mode by
  p_h = w_h * r and avoids it only if eps_h = eps / (M_kept * p_h) < 1 (see scot_bridge.allocate_risk),
  so a low-existence track gets a small ellipsoid (chi = -2 ln eps_h) and r <= eps gets none.
* The solver has a fixed number of obstacle slots (max_obstacles).  If the tracks need more
  pseudo-obstacles than that, the adapter keeps a subset chosen by ~selection ('topk_nearest': nearest
  tracks; 'risk': p_h * P(reach), see scot_bridge.select_tracks) and reports how many tracks it dropped
  on ~dropped_topic.
* export_level 'det' (non-SCOT front ends, no uncertainty): constant-velocity mean path from the mode state propagated to
  now, major/minor semi-axes exactly 0 at every step, probability 1 (planner: DETERMINISTIC obstacle, chi = 1).
  Latency compensation, slot selection and /scot/perception_ok are the same code path as for SCOT.
* Every obstacle carries its own disc radius (ObstacleGMM.radius = ScotTrack.radius + delta, all export levels; the front ends
  fill ScotTrack.radius, delta = stage-discretisation margin, scot_bridge.chord_margin, about 0.09 m).  A radius <= 0 makes the
  planner use its config obstacle_radius.
* ~diag_gtfilter (default false, harness flag --diag-gtfilter): DIAGNOSTIC ground-truth slot filter, see scot_bridge.gt_filter_specs.
  Removes every exported slot not within ~diag_gtfilter_radius (1 m) of a GT pedestrian (~gt_topic, pedsim agents) at the output stamp,
  after the slot construction and before the slot budget; publishes [stamp, slots in, slots removed, GT count] on /scot/diag_gtfilter.
  Never a method arm; results carry the label diag_gtfilter.
* All maths is in scot_bridge.py (ROS-free, unit tested).
"""

import math
import os
import sys

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, Quaternion
from mpc_planner_msgs.msg import Gaussian, ObstacleArray, ObstacleGMM
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32MultiArray, Int32
from umap.msg import ScotTrackArray
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scot_bridge as bridge  # noqa: E402


def yaw_to_quaternion(yaw):
    return Quaternion(x=0.0, y=0.0, z=math.sin(0.5 * yaw), w=math.cos(0.5 * yaw))


class ScotToTmpc:
    def __init__(self):
        p = rospy.get_param
        self.N = int(p('~N', 30))
        self.dt = float(p('~dt', 0.2))
        self.rate = float(p('~rate', 20.0))
        self.t_dead = float(p('~t_dead', 0.5))
        self.export_level = p('~export_level', '2a')
        self.export_variant = p('~export_variant', 'existence')  # existence | confirmed (scot_bridge.export_existence)
        self.sigma_a = float(p('~sigma_a', 0.15))       # same as scot_tracker.yaml (calibrated 0.15)
        self.kappa = float(p('~kappa', 2.0))            # P scale of level 1b
        self.r_robot = float(p('~r_robot', 0.18))       # [m] for the merge gap and the slot priority
        self.r_obstacle = float(p('~r_obstacle', 0.3))  # [m] planner obstacle_radius (slot priority only)
        # must equal the planner's settings.yaml (the planner reads CONFIG, not ROS params)
        self.risk = float(p('~risk', 0.05))             # probabilistic.risk (eps)
        self.max_obstacles = int(p('~max_obstacles', 12))
        self.selection = p('~selection', 'topk_nearest')  # slot rule when pseudo-obstacles > max_obstacles
        self.v_max = float(p('~v_max', 1.5))            # robot speed bound: slot priority and the stage margin below
        # Planner safety margin delta (ONE place, every front end passes through this adapter): the planner constrains the robot only at the
        # stage nodes (dt = 0.2 s), so between two nodes it may cut into an obstacle by up to the chord depth (scot_bridge.chord_margin).
        # Every exported obstacle radius r_i > 0 is inflated by delta, so the planner keeps r_robot + r_i + delta at the nodes while the
        # collision criterion of the metrics stays r_robot + r_i.  R = r_robot + r_ped is that criterion for the nominal pedestrian radius,
        # v_c = robot v_max + largest scripted pedestrian speed (scene generator SPEED_PERSON upper end, 1.4 m/s).  An obstacle with
        # radius <= 0 keeps the planner's config obstacle_radius unchanged (0.3 m, no delta added).  The static channel (costmap /
        # decomp half-spaces) does not read ObstacleGMM.radius and is unaffected.
        self.r_ped = float(p('~r_ped', 0.25))           # [m] nominal pedestrian radius of the collision criterion
        self.v_ped_max = float(p('~v_ped_max', 1.4))    # [m/s] largest scripted pedestrian speed
        self.margin_delta = bridge.chord_margin(self.r_robot + self.r_ped, self.v_max + self.v_ped_max, self.dt)
        self.odom_topic = p('~odom_topic', '/odom')
        self.dropped_topic = p('~dropped_topic', '/scot/export_dropped')
        self.min_axis = float(p('~min_axis', 0.01))     # [m] semi-axis floor
        self.target_frame = p('~target_frame', 'odom')
        # ~tracks_topic: the front end's ScotTrackArray (SCOT: /scot/tracks, gt/dodt/fapp: /frontend/tracks); ~input_topic = old name
        self.input_topic = p('~tracks_topic', p('~input_topic', '/scot/tracks'))
        self.output_topic = p('~output_topic', '/doa_obstacles_tmpc')
        self.ok_topic = p('~perception_ok_topic', '/scot/perception_ok')
        self.publish_markers = p('~publish_markers', True)
        self.marker_topic = p('~marker_topic', '/scot_obstacles_tmpc_markers')
        assert self.export_variant in bridge.EXPORT_VARIANTS, \
            "export_variant must be one of %s" % (bridge.EXPORT_VARIANTS,)
        assert self.export_level in bridge.EXPORT_LEVELS, \
            "export_level must be one of %s" % (bridge.EXPORT_LEVELS,)
        assert self.N >= 2 and self.dt > 0.0 and self.rate > 0.0 and self.t_dead > 0.0
        assert self.selection in bridge.SELECTIONS, "selection must be one of %s" % (bridge.SELECTIONS,)
        assert 0.0 < self.risk < 1.0 and self.max_obstacles >= 1 and self.v_max > 0.0

        # DIAGNOSTIC ground-truth slot filter (scot_bridge.gt_filter_specs; never a method arm, label `diag_gtfilter`). Default off: nothing
        # below is created or read then, the adapter is unchanged.
        self.diag_gtfilter = bool(p('~diag_gtfilter', False))
        self.gtfilter_radius = float(p('~diag_gtfilter_radius', bridge.GTFILTER_RADIUS))
        self.gt_topic = p('~gt_topic', '/pedsim_simulator/simulated_agents')
        self.gt_stats = {'cycles': 0, 'in': 0, 'removed': 0, 'gt_missing': 0}
        if self.diag_gtfilter:
            from gt_frontend import agent_track_id
            from pedsim_msgs.msg import AgentStates
            self._agent_track_id = agent_track_id
            self.gt = bridge.GtBuffer()
            self.gt_stats_pub = rospy.Publisher('/scot/diag_gtfilter', Float32MultiArray, queue_size=5)
            self.gt_sub = rospy.Subscriber(self.gt_topic, AgentStates, self.on_gt_agents, queue_size=50)
            rospy.logwarn("scot_to_tmpc: DIAG diag_gtfilter ACTIVE: every exported slot farther than %.2f m from a ground-truth pedestrian "
                          "(%s) is removed before the slot budget. Diagnostic only, not a method arm.", self.gtfilter_radius, self.gt_topic)

        self.cfg = dict(export_level=self.export_level, N=self.N, dt=self.dt,
                        sigma_a=self.sigma_a, kappa=self.kappa,
                        r_robot=self.r_robot, min_axis=self.min_axis)
        self.last = None
        self.robot_xy = None   # latest odom position (frame = target_frame), only used when slots run out

        self.pub = rospy.Publisher(self.output_topic, ObstacleArray, queue_size=1)
        self.ok_pub = rospy.Publisher(self.ok_topic, Bool, queue_size=1)
        self.dropped_pub = rospy.Publisher(self.dropped_topic, Int32, queue_size=1)
        if self.publish_markers:
            self.marker_pub = rospy.Publisher(self.marker_topic, MarkerArray, queue_size=1)
        self.sub = rospy.Subscriber(self.input_topic, ScotTrackArray, self.on_tracks,
                                    queue_size=1)
        self.odom_sub = rospy.Subscriber(self.odom_topic, Odometry, self.on_odom, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate), self.on_timer)

        rospy.loginfo("scot_to_tmpc: %s -> %s, level=%s, N=%d dt=%.2f rate=%.0f Hz, "
                      "t_dead=%.2f s, sigma_a=%.2f, export_variant=%s, slots=%d (selection %s, risk %.3f, v_max %.2f, odom %s), "
                      "stage margin delta=%.4f m (r_ped %.2f, v_ped_max %.2f)",
                      self.input_topic, self.output_topic, self.export_level, self.N,
                      self.dt, self.rate, self.t_dead, self.sigma_a, self.export_variant, self.max_obstacles, self.selection, self.risk,
                      self.v_max, self.odom_topic, self.margin_delta, self.r_ped, self.v_ped_max)

    def on_tracks(self, msg):
        self.last = msg

    def on_gt_agents(self, msg):   # diag_gtfilter only
        d = {}
        for s in msg.agent_states:
            i = self._agent_track_id(s.id)
            if i is not None:
                d[i] = (s.pose.position.x, s.pose.position.y, s.twist.linear.x, s.twist.linear.y)
        self.gt.push(msg.header.stamp.to_sec(), d)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.robot_xy = (p.x, p.y)

    # ------------------------------------------------------------------
    def _track_in(self, tr, t_state, existence):
        modes = []
        for m in tr.modes:
            modes.append(bridge.Mode(float(m.weight), np.array(m.x, dtype=float),
                                     np.array(m.P, dtype=float).reshape(4, 4)))
        return bridge.TrackIn(id=int(tr.id), existence=float(existence),
                              radius=float(tr.radius), z=float(tr.z),
                              t_state=t_state, modes=modes)

    def _to_msg(self, spec, now):
        stamp = rospy.Time.from_sec(now)
        obs = ObstacleGMM()
        obs.id = spec['id']
        obs.pose.position.x, obs.pose.position.y = spec['pos']
        obs.pose.position.z = spec['z']
        obs.pose.orientation = yaw_to_quaternion(spec['heading'])
        # per-obstacle disc radius (ScotTrack.radius) + stage margin delta; 0: planner config obstacle_radius (left as is)
        obs.radius = spec['radius'] + self.margin_delta if spec['radius'] > 0.0 else 0.0
        for m in spec['modes']:
            g = Gaussian()
            g.mean.header.stamp = stamp
            g.mean.header.frame_id = self.target_frame
            for (px, py, yaw, major, minor) in m['steps']:
                ps = PoseStamped()
                ps.header.stamp = stamp
                ps.header.frame_id = self.target_frame
                ps.pose.position.x, ps.pose.position.y = px, py
                ps.pose.position.z = spec['z']
                ps.pose.orientation = yaw_to_quaternion(yaw)  # major-axis direction
                g.mean.poses.append(ps)
                g.major_semiaxis.append(major)  # 1-sigma std along the major axis [m]
                g.minor_semiaxis.append(minor)
            obs.gaussians.append(g)
            obs.probabilities.append(m['prob'])  # w_h * existence
        return obs

    def on_timer(self, _event):
        last = self.last
        if last is None:
            return  # nothing received yet: "unknown", publish nothing
        now = rospy.Time.now().to_sec()
        t_state = last.header.stamp.to_sec()

        ok = bridge.perception_ok(now, t_state, self.t_dead)
        self.ok_pub.publish(Bool(data=ok))
        if not ok:
            rospy.logwarn_throttle(2.0, "scot_to_tmpc: /scot/tracks stale (%.2f s > t_dead=%.2f s); "
                                   "publishing aged belief, perception_ok=False",
                                   now - t_state, self.t_dead)

        if last.header.frame_id and last.header.frame_id != self.target_frame:
            rospy.logwarn_throttle(5.0, "scot_to_tmpc: tracks in frame '%s', expected '%s'",
                                   last.header.frame_id, self.target_frame)

        out = ObstacleArray()
        out.header.stamp = rospy.Time.from_sec(now)
        out.header.frame_id = self.target_frame
        specs = []
        for tr in last.tracks:
            # variant 'existence': p = w_h * r, tentative tracks included; 'confirmed': tentative tracks are not
            # exported and r = 1 (NaN / non-positive existence carries no mass in either: skipped)
            r = bridge.export_existence(self.export_variant, tr.status, tr.existence)
            if r is None or (self.export_variant == 'confirmed' and not tr.existence > 0.0):
                continue
            spec = bridge.track_to_spec(self._track_in(tr, t_state, r), now, self.cfg)
            if spec is not None:
                specs.append(spec)

        if self.diag_gtfilter:   # DIAGNOSTIC (default off): drop every slot that is not at a GT pedestrian, before the slot budget
            gt_xy = self.gt.positions_at(now)
            n_in = len(specs)
            specs, n_removed = bridge.gt_filter_specs(specs, gt_xy or [], self.gtfilter_radius)
            self.gt_stats['cycles'] += 1
            self.gt_stats['in'] += n_in
            self.gt_stats['removed'] += n_removed
            self.gt_stats['gt_missing'] += int(gt_xy is None)
            if gt_xy is None:
                rospy.logwarn_throttle(5.0, "scot_to_tmpc: diag_gtfilter has no usable ground truth on %s: every slot removed", self.gt_topic)
            self.gt_stats_pub.publish(Float32MultiArray(data=[now, n_in, n_removed, -1.0 if gt_xy is None else len(gt_xy)]))

        n_total = bridge.sum_pseudo_obstacles(specs, self.risk)
        if n_total > self.max_obstacles and self.robot_xy is None:
            # cannot rank by urgency without the robot position: leave the choice to the planner's own
            # (distance-only) truncation, and say so
            rospy.logwarn_throttle(2.0, "scot_to_tmpc: %d pseudo-obstacles > max_obstacles=%d and no odometry on %s: "
                                   "publishing all, the planner truncates by distance",
                                   n_total, self.max_obstacles, self.odom_topic)
            kept, n_dropped = specs, 0
        else:
            kept, n_dropped, _ = bridge.select_tracks(
                specs, self.risk, self.max_obstacles, self.robot_xy, self.v_max, self.dt,
                self.r_obstacle + self.r_robot, self.selection)
            if n_dropped:
                rospy.logwarn_throttle(2.0, "scot_to_tmpc: %d pseudo-obstacles of %d tracks > max_obstacles=%d: "
                                       "dropped %d track(s) by %s (kept %d)",
                                       n_total, len(specs), self.max_obstacles, n_dropped, self.selection, len(kept))
        self.dropped_pub.publish(Int32(data=n_dropped))

        markers = MarkerArray() if self.publish_markers else None
        mid = 0
        for spec in kept:
            out.obstacles.append(self._to_msg(spec, now))
            if markers is not None:
                for m in spec['modes']:
                    markers.markers.append(self._marker(mid, spec, m, now))
                    mid += 1
        self.pub.publish(out)
        if markers is not None:
            self.marker_pub.publish(markers)

    def _marker(self, mid, spec, mode, now):
        px, py, yaw, major, minor = mode['steps'][0]
        mk = Marker()
        mk.header.frame_id = self.target_frame
        mk.header.stamp = rospy.Time.from_sec(now)
        mk.ns = "scot_tmpc"
        mk.id = mid
        mk.type = Marker.CYLINDER
        mk.action = Marker.ADD
        mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = px, py, spec['z']
        mk.pose.orientation = yaw_to_quaternion(yaw)
        mk.scale.x, mk.scale.y, mk.scale.z = 2.0 * major, 2.0 * minor, 0.05  # 1-sigma ellipse
        mk.color.r, mk.color.g, mk.color.b = 1.0, 0.5, 0.0
        mk.color.a = float(min(1.0, 0.2 + 0.8 * mode['prob']))
        mk.lifetime = rospy.Duration(0.2)
        return mk


if __name__ == '__main__':
    rospy.init_node('scot_to_tmpc')
    ScotToTmpc()
    rospy.spin()
