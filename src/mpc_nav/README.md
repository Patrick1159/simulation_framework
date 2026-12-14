# mpc_nav

Perception-to-planner glue of the closed loop. No planner of its own: the planner is T-MPC (`src/mpc_planner`).

Arena closed loop (`harness/arena/scot_arena.launch`):

| Script | Role |
|---|---|
| `gt_frontend.py` | GT front end (named "oracle (camera-limited)" in its logs): simulator pedestrian states with ray occlusion and the known static map, published as `frontend_msgs/ScotTrackArray` on `/frontend/tracks` |
| `scot_frontend_bridge.py` | SCOT front end bridge: `/scot_frontend/rematch/tracker_details` to `/frontend/tracks` |
| `scot_to_tmpc.py` + `scot_bridge.py` | adapter `/frontend/tracks` to `/planner/obstacles` (`mpc_planner_msgs/ObstacleArray`): best mode, constant velocity moved to now, probability 1, semi-axes 0 (deterministic export); latency compensation, stage margin, slot budget (`max_obstacles`), `/scot/perception_ok`. `scot_bridge.py` holds the ROS-free maths and is unit-tested |
| `safety_gate.py` | forwards the planner's `cmd_vel` only while `/scot/perception_ok` is fresh |
| `scot_static.py`, `static_decay_gate.py`, `static_points_filter.py` | static channel (non-ground depth points to the planner's static obstacles) |

`msg/MPCStatus.msg`: per-solve status published by the T-MPC node on `/mpc/status` (read by `arena_metrics.py`).

Tests: `pytest src/mpc_nav/test` (ROS-free).
