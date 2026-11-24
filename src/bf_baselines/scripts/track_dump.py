#!/usr/bin/env python3
"""Record umap/ScotTrackArray messages (/frontend/tracks) of a live front end to CSV (verification of dodt_live / fapp_live).
One row per track: t_recv (sim time of arrival), stamp (header.stamp), frame (message index), n (tracks in the message), id,
x, y, vx, vy of the single mode.  An empty message gives one row with id=-1 and NaN states (so frames are not lost).
usage: track_dump.py <out.csv> [topic]"""
import sys
import rospy
from umap.msg import ScotTrackArray

out = sys.argv[1]
topic = sys.argv[2] if len(sys.argv) > 2 else "/frontend/tracks"
rospy.init_node("bf_track_dump", anonymous=True)
f = open(out, "w")
f.write("t_recv,stamp,frame,n,id,x,y,vx,vy\n")
k = [0]


def cb(m):
    t = rospy.Time.now().to_sec()
    s = m.header.stamp.to_sec()
    n = len(m.tracks)
    if n == 0:
        f.write("%.6f,%.6f,%d,0,-1,nan,nan,nan,nan\n" % (t, s, k[0]))
    for tr in m.tracks:
        x = tr.modes[0].x
        f.write("%.6f,%.6f,%d,%d,%d,%.7f,%.7f,%.7f,%.7f\n" % (t, s, k[0], n, tr.id, x[0], x[1], x[2], x[3]))
    k[0] += 1
    if k[0] % 20 == 0:
        f.flush()


rospy.Subscriber(topic, ScotTrackArray, cb, queue_size=1000)
rospy.on_shutdown(f.close)
rospy.spin()
