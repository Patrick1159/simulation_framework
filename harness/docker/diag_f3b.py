"""F3: from a bag, how many coarse frames are non-empty and how old are they on arrival (what SAM's max_stale sees)."""
import sys, rosbag
b = rosbag.Bag(sys.argv[1])
ages, n, nonempty = [], 0, 0
for _, m, t in b.read_messages(topics=["/tracker/dynamic_obstacles"]):
    n += 1; nonempty += bool(m.box_ids)
    if m.box_ids: ages.append((t - m.header.stamp).to_sec())
cnt = {tp: info.message_count for tp, info in b.get_type_and_topic_info()[1].items()}
ages.sort()
q = lambda p: ages[min(len(ages) - 1, int(p * len(ages)))] if ages else float("nan")
print(f"  coarse msgs={n} nonempty={nonempty} ({100.0*nonempty/max(n,1):.0f}%)")
print(f"  nonempty age on arrival: p50={q(.5):.3f}s p90={q(.9):.3f}s max={q(1):.3f}s  frac>0.15s={sum(a>0.15 for a in ages)/max(len(ages),1):.2f}")
for tp in ["/model_output/obstacles_sam", "/model_output/obstacles_clip", "/model_output/obstacles", "/rematch/tracker_details", "/doa_obstacles_tmpc", "/mpc/status", "/cmd_vel"]:
    print(f"  {tp:32s} {cnt.get(tp, 0)}")
