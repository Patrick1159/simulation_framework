#!/usr/bin/env python3
"""scot_realbag_to_scorer.py <out_dir>: frozen-SCOT real-bag replay -> the frozen scorer's tracker CSV in the LEGACY camera frame.
fine_tracks.csv.gz rows with published == 1 are what the fine stage publishes (= the rows statistics.py logged; checked on run
rmid-devslow-20261126: 1685 rows, identical values). Columns stamp, track_id, x, y, z, vx, vy, vz (optical frame, forced by the launch) ->
time, tracker_id, pos_*, vel_* after the fixed R of apply_R.py (legacy_x = z_opt, legacy_y = -x_opt, legacy_z = -y_opt; RERUN_RECIPE).
time = the image header stamp, as statistics.py. Writes <out>/scorer/scot_legacy.csv. Score with tracker_frame 'camera' (the SCOT v1 protocol)."""
import gzip, csv, os, sys
out = sys.argv[1].rstrip('/'); os.makedirs(out + '/scorer', exist_ok=True)
n = m = 0
with gzip.open(out + '/kf_log/fine_tracks.csv.gz', 'rt') as f, open(out + '/scorer/scot_legacy.csv', 'w') as g:
    g.write('time,tracker_id,pos_x,pos_y,pos_z,vel_x,vel_y,vel_z\n')
    for r in csv.DictReader(f):
        n += 1
        if r['published'] != '1': continue
        x, y, z, vx, vy, vz = (float(r[k]) for k in ('x', 'y', 'z', 'vx', 'vy', 'vz'))
        g.write(f"{r['stamp']},{r['track_id']},{z},{-x},{-y},{vz},{-vx},{-vy}\n"); m += 1
print(f'{m} published of {n} rows -> {out}/scorer/scot_legacy.csv')
