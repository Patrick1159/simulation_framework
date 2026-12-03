#!/usr/bin/env python3
"""Dump the depth images of a run's raw.bag for the offline tracker replay (DOA umap/test/track_replay.cpp --evidence).

usage: extract_depth.py RUN_DIR/raw.bag OUT_DIR [--topic /scot_disc/rgbd/depth/image_raw] [--stride 2]

One file per image: OUT_DIR/<stamp in us>.bin = int32 width, int32 height, float32 mm_per_unit(=1.0), then width*height uint16
depth in millimetres (0 = invalid / NaN / beyond range), the image subsampled by `stride` (nearest). Needs only numpy and the
pure-python `rosbags` package (no ROS). Record the topic with --rec-depth (arena_scot_run.sh).
"""
import argparse
import os
import struct

import numpy as np
from pathlib import Path

from rosbags.highlevel import AnyReader


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("out")
    ap.add_argument("--topic", default=None, help="default: /scot_arena/depth_15hz (REC_DEPTH=1) or any depth/image_raw")
    ap.add_argument("--stride", type=int, default=2)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    n = 0
    with AnyReader([Path(a.bag)]) as r:
        conns = [c for c in r.connections if (c.topic == a.topic if a.topic else c.topic.endswith(("depth_15hz", "depth/image_raw")))]
        if not conns:
            raise SystemExit("no depth image topic in the bag (record it with REC_DEPTH=1)")
        for conn, _t, raw in r.messages(connections=conns):
            m = r.deserialize(raw, conn.msgtype)
            h, w = m.height, m.width
            if m.encoding == "32FC1":
                img = np.frombuffer(bytes(m.data), dtype=np.float32).reshape(h, w)
                mm = np.where(np.isfinite(img) & (img > 0), np.clip(img * 1000.0, 0, 65535), 0)
            elif m.encoding == "16UC1":
                mm = np.frombuffer(bytes(m.data), dtype=np.uint16).reshape(h, w).astype(np.float64)
            else:
                raise SystemExit("unsupported depth encoding " + m.encoding)
            mm = mm[:: a.stride, :: a.stride].astype(np.uint16)
            stamp_us = int(round((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9) * 1e6))
            with open(os.path.join(a.out, "%d.bin" % stamp_us), "wb") as f:
                f.write(struct.pack("<iif", mm.shape[1], mm.shape[0], 1.0))
                f.write(mm.tobytes())
            n += 1
    print("wrote %d depth images to %s" % (n, a.out))


if __name__ == "__main__":
    main()
