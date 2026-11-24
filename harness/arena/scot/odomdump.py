import rosbag, sys, math
b = rosbag.Bag(sys.argv[1])
last = -10
for t, m, ts in [(t, m, ts) for t, m, ts in b.read_messages(topics=["/scot_disc/odom"])]:
    s = ts.to_sec()
    if s - last >= 2.0:
        last = s
        p = m.pose.pose.position
        print("%.1f x=%.2f y=%.2f v=%.2f" % (s, p.x, p.y, m.twist.twist.linear.x))
for t, m, ts in b.read_messages(topics=["/scot_arena/goal"]):
    print("goal", ts.to_sec(), m.pose.position.x, m.pose.position.y)
