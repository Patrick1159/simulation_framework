# Published once per sensor frame, also when empty (empty = observed, nothing tracked).
# header.stamp = sensor time all states refer to; header.frame_id = odom.
# Absence of messages means "unknown", never "no obstacles".
Header header
ScotTrack[] tracks
