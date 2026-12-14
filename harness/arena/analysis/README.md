Offline analysis of Arena run dirs (a run dir = .../arena/run_N with csv/ from bag_to_csv, scene.yaml, raw.bag).
- `inj_check.py RUN_DIR OUT.json` (container, rosbag): measured error injection of an `--inject` run (/frontend/tracks_raw vs /frontend/tracks); run per run by `run_queue_arena_par.sh` with `CLEAN_RUN=1`.
- `radius_check.py RUN_DIR [RUN_DIR...]` (container, rosbag; the core is ROS-free and tested in `test_radius_check.py`): radius distribution of the exported obstacles / tracks and the alarm line.
- `extract_depth.py RAW.bag OUT_DIR` (container): the raw depth images of a `--rec-depth` run, for offline replays.
