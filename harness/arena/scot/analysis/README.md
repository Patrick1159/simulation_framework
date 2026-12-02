Offline analysis of Arena run dirs (laptop, needs `pip install rosbags numpy pyyaml`; a run dir = .../scot_v2/run_N with csv/ from bag_to_csv, scene.yaml, raw.bag).
- `latency_chain.py RUN_DIR` — per GT pedestrian: FOV entry → first detection → first track / confirmed / mover → first planner obstacle (from /scot/tracks, /doa_obstacles_tmpc).
- `hit_rate_by_range.py RUN_DIR [RUN_DIR...]` — detector hit rate (nearest det < 0.6 m) per 1 m range bin + expected pixel width of a 0.30 m body (fx 337, Arena camera).
- `occlusion_check.py RUN_DIR PED_ID` — line-of-sight vs scene occluders, hit/miss changes over time.
Written 2026-11-06 for the late-confirmation diagnosis (.planning/2026-11-06-n1-impl/findings.md).
- `ghost_movers.py RUN [RUN...]` (2026-11-07, Part C): from the bag, which published tracks / planner obstacles are NOT near a GT pedestrian (static boxes tracked as movers). RUN = dir name under `$RUNS_BASE` (default `.planning/2026-11-06-n1-impl/partc_runs/`). Needs `rosbags`.
- Range columns in `latency_chain.py`, `hit_rate_by_range.py`, `occlusion_check.py` are axial depth z (optical axis) since 2026-11-07, as everywhere else.

Older analysis scripts (`run_summary.py`, `replay_report.py`, `fs_eval.py`, the pilot, g1 and baseline_failrate sets) are in `archive/harness_analysis/harness/arena/scot/analysis/`.