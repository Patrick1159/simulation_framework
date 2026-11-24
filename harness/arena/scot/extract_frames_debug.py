import rosbag, sys, numpy as np, cv2
bag, out = sys.argv[1], sys.argv[2]; tt = [float(x) for x in sys.argv[3:]]
b = rosbag.Bag(bag); t0 = b.get_start_time()
want = {"rgb": "/scot_disc/rgbd/rgb/image_raw/compressed", "depth": "/scot_disc/rgbd/depth/cdepth/compressedDepth"}
got = {}
for topic, m, ts in b.read_messages(topics=list(want.values())):
    s = ts.to_sec() - t0
    for t in tt:
        key = (topic, t)
        if key not in got and s >= t:
            got[key] = m
for (topic, t), m in got.items():
    if "compressedDepth" in topic:
        d = cv2.imdecode(np.frombuffer(m.data[12:], np.uint8), cv2.IMREAD_UNCHANGED)
        print("depth", t, d.shape, d.dtype, float(d.min()), float(d.max()))
        v = np.clip(d.astype(np.float32) / max(float(d.max()), 1) * 255, 0, 255).astype(np.uint8)
        cv2.imwrite("%s_depth_%d.png" % (out, t), cv2.applyColorMap(v, cv2.COLORMAP_JET))
    else:
        im = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
        cv2.imwrite("%s_rgb_%d.png" % (out, t), im); print("rgb", t, im.shape)
