# Baseline fail-rate re-record (2026-11-17, task from session scot-re-b5)
Queues for run_queue_arena_par.sh: same scenes and args as the G1 streams, plus --rec-depth (raw depth bagged, unthrottled).
- pilot6.queue: 6 runs (3 g1p2, 3 head-on A/B); depth bags kept.
- g1p2_80.queue: the 80 g1p2 runs (4 maps x s11-s20 x C/E), args of SCOT_re/.planning/2026-11-06-n1-impl/g1/phase2.queue.
- old34.queue: the 34 older G1 streams (imm / qd / sm / sm2 / pc), args from each source run's cmd.txt, --record-debug dropped.
Analysis and results: SCOT_re/.planning/2026-11-06-n1-impl/baseline_failrate/.
- pc-* lines (arena_cross_off0.6_v1.2_{A,B}, default map) carry --no-map-check: the harness's pre-launch free-space check (map_check.py) did not exist
  when the source runs arena-scot-20261107-r{1,2,3}-* were made (no map_check.json there) and now fails only because the scripted pedestrians
  leave the map bounds near the end of the 21 s check horizon (map_check.json of q-bfpilot-20261117-pc-r1-B2: route free, pedestrians_free false).
- SKIPPED (4 of 34): imm-corridor-A, imm-corridor-B, qd-corridor-A, qd-corridor-B. Scene arena_cross_arena_corridor_v1.2_{A,B}.yaml is rejected
  by the current scene validator (visible_before_motion: peds 101/102 wait in view of the robot start pose, 4.5 / 5.1 m, without a pre_roll),
  a check added after the source runs (their scene_check.json says OK). Checked offline with scot_bench.validator for all 34 lines (the other
  30 pass); pilot run q-bfpilot-20261117-imm-corridor-B hit it live (spawn timeout after 4 min).
- Batches (disk: ~130 MB per depth bag, 15 GB free, floor 5 GB): rec1.queue = old34 (30 active) + g1p2 s11–s15 (40) = 70 runs;
  rec2.queue = g1p2 s16–s20 (40), launched after rec1's bags are processed or space is freed.
