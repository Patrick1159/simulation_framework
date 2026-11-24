#!/usr/bin/env python3
"""Record an image topic to an H.264 mp4 at a fixed 10 Hz of SIM time, straight from the ROS topic (no frames on disk: the omen root disk has little free space).
Args (private params): ~topic (sensor_msgs/Image), ~out (mp4 path; <out>.csv gets frame index, sim time, time since GO), ~fps 10, ~size "640x480", ~label (burned into the corner).
Frames are taken on a fixed grid of 1/fps sim seconds (the first image at or after each grid time). Time since GO = sim time minus the stamp at which the latched /scot_arena/go arrived
(shown as `t_go`; negative before GO). The file is finalised on SIGINT / shutdown: stop the node with SIGINT BEFORE a hard kill (arena_scot_run.sh stop_videos does).
cv2 `avc1` (H.264 through the system libavcodec); rgb8 / bgr8 / mono8 images; other sizes are resized to ~size."""
import csv
import sys

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import Empty


def main():
    rospy.init_node("arena_video_rec", anonymous=True)
    P = lambda k, d=None: rospy.get_param("~" + k, d)  # noqa: E731
    topic, out, fps, label = P("topic"), P("out"), float(P("fps", 10.0)), P("label", "")
    W, H = [int(v) for v in str(P("size", "640x480")).split("x")]
    wr = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"avc1"), fps, (W, H))
    if not wr.isOpened():
        rospy.logfatal("cannot open %s for writing (avc1)", out)
        return 3
    f = open(out + ".csv", "w", newline="")
    cw = csv.writer(f)
    cw.writerow(["frame", "sim_t", "t_go"])
    st = {"next": None, "n": 0, "t_go": None}
    rospy.Subscriber("/scot_arena/go", Empty, lambda m: st.update(t_go=rospy.Time.now().to_sec()), queue_size=1)

    def cb(m):
        t = rospy.Time.now().to_sec()
        dt = 1.0 / fps
        if st.get("next") is None:
            st["next"] = t
        if t < st["next"] - 0.25 * dt:      # grid of dt sim seconds, a frame up to dt/4 early still counts (a 10 Hz camera jitters by ~1 ms: a strict test dropped every second frame)
            return
        st["next"] = st["next"] + dt if t <= st["next"] + dt else t + dt
        a = np.frombuffer(m.data, np.uint8)
        if m.encoding in ("rgb8", "bgr8"):
            im = a.reshape(m.height, m.width, 3)
            if m.encoding == "rgb8":
                im = im[:, :, ::-1]
        elif m.encoding == "mono8":
            im = cv2.cvtColor(a.reshape(m.height, m.width), cv2.COLOR_GRAY2BGR)
        else:
            rospy.logerr_throttle(5.0, "unsupported encoding %s", m.encoding)
            return
        im = np.ascontiguousarray(im)
        if (m.width, m.height) != (W, H):
            im = cv2.resize(im, (W, H))
        tg = None if st["t_go"] is None else t - st["t_go"]
        txt = "%s  sim %.1f s  t_go %s" % (label, t, "-" if tg is None else "%+.1f" % tg)
        cv2.putText(im, txt, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(im, txt, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        wr.write(im)
        cw.writerow([st["n"], "%.3f" % t, "" if tg is None else "%.3f" % tg])
        st["n"] += 1

    rospy.Subscriber(topic, Image, cb, queue_size=2, buff_size=2 ** 24)
    rospy.loginfo("recording %s -> %s at %.1f Hz sim time", topic, out, fps)
    rospy.spin()
    wr.release()
    f.close()
    rospy.loginfo("closed %s: %d frames", out, st["n"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
