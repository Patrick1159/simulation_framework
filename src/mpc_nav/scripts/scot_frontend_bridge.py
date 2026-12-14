#!/usr/bin/env python3
"""Bridge of the SCOT front end (run flags `--frontend scot` and `scot_norematch`) to the harness front-end interface.

SCOT (package `umap` of the SCOT tree, started in the namespace /scot_frontend by its arena.launch)
publishes umap/TrackerDetailArray on /scot_frontend/rematch/tracker_details. This node turns it into frontend_msgs/ScotTrackArray on /frontend/tracks, the
interface every non-SCOT front end has (see scot_arena.launch, gt_frontend.py), so that scot_to_tmpc.py (deterministic export) feeds T-MPC.
It runs in the framework workspace (frontend_msgs) with the SCOT front end `umap` on the path (TrackerDetail(Array) is read from it).

* One ScotTrack per TrackerDetail. id = tracker_id. status = CONFIRMED if confidence >= 1.0 (the track is dynamic), else
  TENTATIVE (0.5 = early-published candidate). With the adapter's default export variant `existence` both are exported (p = existence = 1);
  with `confirmed` the tentative ones are dropped. mover = true, existence = 1, last_update = last_update_time.
* Geometry. position and velocity are in the frame of the array header (odom: the launch sets REMATCH_OUTPUT_FRAME odom; any other frame is
  refused). box_dimensions is (width, height, thickness) along the OPTICAL axes x, y, z of the detection. The front end
  measures width and height and publishes thickness = width (umap `segtrack.box_size`). For a level camera y is vertical, so the horizontal
  footprint is (x, z): radius = 0.5 * hypot(dim.x, dim.z), the circle that encloses it (the rule of the DODT and FAPP front ends; for a box as
  deep as wide 0.5 * sqrt(2) * width), height = dim.y. z = position.z (odom). With legacy/mask_radius the fine stage sets TrackerDetail.radius (median of the
  track's valid FastSAM-mask radii; 0 = none yet, or the switch is off): radius = that value when > 0, else the box value above (delta and scot_to_tmpc are unchanged).
* Mode: one, weight 1, x = [px, py, vx, vy] at the header stamp (the KF state is propagated to the message stamp = the depth frame's sensor
  stamp), P = diag(sigma2_xx, sigma2_yy, sigma2_vxvx, sigma2_vyvy) (the det export ignores P; kept so a covariance export is possible).
* Timing / emptiness (never publish an empty heartbeat while tracks exist). SCOT emits a details message only for depth frames in
  which its coarse tracker has a dynamic obstacle, and its latency often exceeds 0.25 s, so a message is frequently
  LATE relative to the depth frame it describes. The bridge therefore keeps the newest tracker set (`TrackHold`) and, at every output, publishes
  the held tracks predicted to the CURRENT time t_now with their own velocity (x + v * (t_now - stamp), horizontal and vertical components as
  published; the diagonal of P grows by dt^2 * sigma_vv). Output stamp = t_now (rospy.Time.now(), the clock scot_to_tmpc uses), so the planner
  adapter, which propagates from the header stamp, sees positions already at the output time. Outputs: immediately when a details message
  arrives, and once per depth frame (camera_info) as the heartbeat. A track is dropped only when its LIFECYCLE age exceeds its coast limit
  coast_s = MAX_TRACKER_AGE of the fine stage (rematch_node, arena.yaml: 1.0 s; the stage itself erases the tracker then). The coast
  bounds lifecycle age, not transport latency: the age is a_prod + (t_now - t_recv), where a_prod = msg_stamp - last_update is the
  track's age at the front end's message stamp (the tracker's own last_update_time, falling back to the message stamp) and t_now - t_recv is the
  time the message has been held at this bridge (t_recv = bridge time at which it arrived). A message that took 1.5 s to arrive therefore keeps
  its tracks (a_prod = 0); only a track that was already coasting at production, or a bridge that has gone without a new message, loses them.
  The prediction is unchanged: to t_now from the message stamp, so the transport latency is still extrapolated, just not counted against the coast.
  A late details message is never discarded: it replaces the held set if its stamp is newer than the held stamp; an older or duplicate message never
  overwrites newer state (counted, not published). An empty array is published only when nothing is held (nothing received yet, front end reported
  an empty set, or every track exceeded its coast limit).

The conversion is ROS-free (`detail_to_fields`, `TrackHold`) and unit tested (test/test_scot_frontend_bridge.py); rospy and the messages are imported in run().
"""
import math

STATUS_TENTATIVE, STATUS_CONFIRMED = 0, 1


def footprint_radius(dims_xyz):
    """Disc radius [m] of the detection's horizontal footprint from the optical-axis extents (x lateral, y vertical, z depth): the circle that
    encloses the x-z rectangle, as the DODT and FAPP front ends compute theirs (bf_baselines dodt_logger / fapp_logger)."""
    return 0.5 * math.hypot(float(dims_xyz[0]), float(dims_xyz[2]))


def detail_to_fields(d):
    """TrackerDetail (any object with the msg's attributes) -> dict of the ScotTrack fields. No ROS."""
    # switch mask radius (legacy/mask_radius): TrackerDetail.radius = the median of the track's valid mask radii, 0 = no sample yet or the switch is off -> today's box radius
    r_mask = float(getattr(d, "radius", 0.0))
    r = r_mask if math.isfinite(r_mask) and r_mask > 0.0 else footprint_radius((d.box_dimensions.x, d.box_dimensions.y, d.box_dimensions.z))
    if not math.isfinite(r) or r < 0.0:
        r = 0.0   # 0 = the planner's configured obstacle radius
    P = [0.0] * 16
    for k, v in enumerate((d.sigma2_xx, d.sigma2_yy, d.sigma2_vxvx, d.sigma2_vyvy)):
        v = float(v)
        P[5 * k] = v if math.isfinite(v) and v >= 0.0 else 0.0
    return dict(
        id=int(d.tracker_id),
        status=STATUS_CONFIRMED if float(d.confidence) >= 1.0 else STATUS_TENTATIVE,
        mover=True, existence=1.0, radius=r,
        z=float(d.position.z), vz=float(getattr(d.velocity, "z", 0.0)), height=float(d.box_dimensions.y),
        last_update=float(d.last_update_time),
        x=[float(d.position.x), float(d.position.y), float(d.velocity.x), float(d.velocity.y)],
        P=P)


def _finite(v, default=0.0):
    v = float(v)
    return v if math.isfinite(v) else default


def predict_fields(f, dt):
    """Constant-velocity prediction of one ScotTrack field dict by dt seconds (dt >= 0): x + v dt for the horizontal position and for z (vz as
    published); velocity and everything else unchanged; the diagonal of P grows by dt^2 * sigma_vv (position variance from velocity variance)."""
    g = dict(f)
    x = f["x"]
    g["x"] = [x[0] + x[2] * dt, x[1] + x[3] * dt, x[2], x[3]]
    g["z"] = f["z"] + f.get("vz", 0.0) * dt
    P = list(f["P"])
    P[0] += dt * dt * P[10]
    P[5] += dt * dt * P[15]
    g["P"] = P
    return g


class TrackHold:
    """The newest tracker set of the front end, republished predicted to the output time.

    on_details(stamp, tracks, t_recv) -> True if the message became the held state, False if it was older than or equal to the held stamp (counted
        in stats["stale_details"], never overwrites). `tracks` = list of detail_to_fields dicts (position/velocity at `stamp`, `last_update`);
        `t_recv` = bridge time (rospy.Time.now()) at which the message arrived. A new message replaces the held state and resets t_recv.
        An EMPTY list newer than the held state clears it (the front end reports nothing tracked).
    tracks_at(t_now)  -> the held tracks predicted to t_now (list of field dicts, sorted by id); a track whose lifecycle age
        a_prod + (t_now - t_recv) exceeds coast_s is dropped from the output and from the held state, where a_prod = stamp - last_update >= 0
        (last_update missing, non-finite or after the stamp: a_prod = 0). The prediction horizon is t_now - stamp (transport latency included),
        which is not charged to the coast. Empty list only if nothing is held.
    """
    def __init__(self, coast_s=1.0, eps=1e-6):
        self.coast_s, self.eps = float(coast_s), float(eps)
        self.stamp = -math.inf
        self.t_recv = -math.inf
        self.tracks = []
        self.stats = {"details": 0, "stale_details": 0, "heartbeats": 0, "empty_heartbeats": 0, "coast_dropped": 0}

    def on_details(self, stamp, tracks, t_recv):
        if stamp <= self.stamp + self.eps:
            self.stats["stale_details"] += 1
            return False
        self.stamp = stamp
        self.t_recv = float(t_recv)
        self.tracks = [dict(t) for t in tracks]
        self.stats["details"] += 1
        return True

    def tracks_at(self, t_now):
        out, keep = [], []
        for t in self.tracks:
            lu = t.get("last_update", self.stamp)
            if not math.isfinite(lu) or lu > self.stamp:
                lu = self.stamp       # no usable own update time: the message stamp
            a_prod = self.stamp - lu                       # lifecycle age at production (>= 0)
            held = max(0.0, t_now - self.t_recv)           # time held at the bridge
            if a_prod + held > self.coast_s + self.eps:
                self.stats["coast_dropped"] += 1
                continue
            keep.append(t)
            out.append(predict_fields(t, max(0.0, t_now - self.stamp)))
        self.tracks = keep
        return sorted(out, key=lambda t: t["id"])

    def heartbeat(self, t_now):
        out = self.tracks_at(t_now)
        self.stats["heartbeats"] += 1
        if not out:
            self.stats["empty_heartbeats"] += 1
        return out


def run():
    import rospy
    from sensor_msgs.msg import CameraInfo
    from frontend_msgs.msg import ScotTrack, ScotTrackArray, ScotTrackMode
    from umap.msg import TrackerDetailArray

    rospy.init_node("scot_frontend_bridge")
    details_topic = rospy.get_param("~details_topic", "/scot_frontend/rematch/tracker_details")
    info_topic = rospy.get_param("~camera_info_topic", "/scot_disc/rgbd/depth/camera_info")
    out_topic = rospy.get_param("~output_topic", "/frontend/tracks")
    frame = rospy.get_param("~frame", "odom")
    hold = TrackHold(float(rospy.get_param("~coast_s", 1.0)))
    pub = rospy.Publisher(out_topic, ScotTrackArray, queue_size=10)
    bad = {"frame": 0}
    last_out = {"t": -math.inf}

    def publish():
        t_now = rospy.Time.now().to_sec()
        t_now = max(t_now, last_out["t"])   # monotone output stamps
        last_out["t"] = t_now
        out = ScotTrackArray()
        out.header.stamp = rospy.Time.from_sec(t_now)
        out.header.frame_id = frame
        for f in hold.heartbeat(t_now):
            tk = ScotTrack()
            tk.id, tk.status, tk.mover, tk.existence = f["id"], f["status"], f["mover"], f["existence"]
            tk.radius, tk.z, tk.height, tk.last_update = f["radius"], f["z"], f["height"], f["last_update"]
            tk.episode_id = -1
            tk.ambiguity_mass = 0.0
            tk.n_candidates = 1
            tk.appearance_margin = float("nan")
            m = ScotTrackMode()
            m.weight, m.x, m.P = 1.0, f["x"], f["P"]
            tk.modes = [m]
            out.tracks.append(tk)
        pub.publish(out)

    def on_details(msg):
        if msg.header.frame_id != frame:
            bad["frame"] += 1
            rospy.logerr_throttle(5.0, "scot_frontend_bridge: tracker_details in frame '%s', expected '%s' (set REMATCH_OUTPUT_FRAME): dropped",
                                  msg.header.frame_id, frame)
            return
        t_recv = rospy.Time.now().to_sec()
        if hold.on_details(msg.header.stamp.to_sec(), [detail_to_fields(d) for d in msg.trackers], t_recv):
            publish()
        else:
            rospy.logwarn_throttle(5.0, "scot_frontend_bridge: older/duplicate tracker_details (stamp %.3f <= held %.3f): ignored (%d so far)",
                                   msg.header.stamp.to_sec(), hold.stamp, hold.stats["stale_details"])

    def on_info(_info):
        publish()   # heartbeat: the held tracks predicted to now (empty only if nothing is held)

    rospy.Subscriber(details_topic, TrackerDetailArray, on_details, queue_size=20)
    rospy.Subscriber(info_topic, CameraInfo, on_info, queue_size=20)
    rospy.loginfo("scot_frontend_bridge: %s + %s (heartbeat of the held tracks predicted to now, coast %.2f s) -> %s, frame %s",
                  details_topic, info_topic, hold.coast_s, out_topic, frame)

    def report():
        rospy.loginfo("scot_frontend_bridge: stats %s bad_frame %d", hold.stats, bad["frame"])
    rospy.on_shutdown(report)
    rospy.spin()


if __name__ == "__main__":
    run()
