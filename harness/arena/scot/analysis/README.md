Offline analysis of Arena run dirs (a run dir = .../scot_v2/run_N with csv/ from bag_to_csv, scene.yaml, raw.bag).
- `inj_check.py RUN_DIR OUT.json` (container, rosbag): measured error injection of an `--inject` run (/frontend/tracks_raw vs /frontend/tracks); run per run by `run_queue_arena_par.sh` with `CLEAN_RUN=1`.
- `radius_check.py RUN_DIR [RUN_DIR...]` (container, rosbag; the core is ROS-free and tested in `test_radius_check.py`): radius distribution of the exported obstacles / tracks and the alarm line.
- `extract_depth.py RAW.bag OUT_DIR` (container): the raw depth images of a `--rec-depth` run, for offline replays.
The late-confirmation diagnosis scripts of 2026-11-06/07 (`latency_chain.py`, `hit_rate_by_range.py`, `occlusion_check.py`, `ghost_movers.py`, `i10_check.py`) were deleted 2026-12-02 (no reader; `scot_bench.latency` is the tested latency chain).
Older analysis scripts (`run_summary.py`, `replay_report.py`, `fs_eval.py`, the pilot, g1 and baseline_failrate sets) are in `archive/harness_analysis/harness/arena/scot/analysis/`.
