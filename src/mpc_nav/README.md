# mpc_nav

Perception-to-planner glue of the closed loop. No planner of its own: the planner is T-MPC (`src/mpc_planner`).

Arena closed loop (`harness/arena/scot/scot_arena.launch`):

| Script | Role |
|---|---|
| `gt_frontend.py` | GT front end: simulator pedestrian states with ray occlusion and the known static map, published as `umap/ScotTrackArray` on `/frontend/tracks` |
| `v11_to_scotarray.py` | SCOT front end bridge: `/v11/rematch/tracker_details` to `/frontend/tracks` |
| `scot_to_tmpc.py` + `scot_bridge.py` | adapter `/frontend/tracks` to `/doa_obstacles_tmpc` (`mpc_planner_msgs/ObstacleArray`): best mode, constant velocity moved to now, probability 1, semi-axes 0 (deterministic export); latency compensation, stage margin, slot budget (`max_obstacles`), `/scot/perception_ok`. `scot_bridge.py` holds the ROS-free maths and is unit-tested |
| `safety_gate.py` | forwards the planner's `cmd_vel` only while `/scot/perception_ok` is fresh |
| `scot_static.py`, `static_decay_gate.py`, `static_points_filter.py`, `static_leak.py` | static channel (non-ground depth points to the planner's static obstacles) and its leak diagnostic |

Real robot (kept, not part of the Arena path): `launch/real_world_tmpc.launch` with `scripts/doa_to_tmpc.py` (UMAP tracker details to
T-MPC obstacles) and `launch/rviz/mpc.rviz`; see `docs/real_world_handbook.md`.

`msg/MPCStatus.msg`: per-solve status published by the T-MPC node on `/mpc/status` (read by `arena_metrics.py`).

Tests: `pytest src/mpc_nav/test` (ROS-free except `test_doa_to_tmpc.py`, which needs `rospy` and `umap`).
The CasADi MPC, `exp_tui`, the old bridges (`doa_to_obstacles`, `dodt_to_tmpc`, `fapp_to_tmpc`), their launches and the messages `Obstacle`, `ObstacleArray`
were removed on 2026-12-02; they are in git history (commit 866384e and earlier).
