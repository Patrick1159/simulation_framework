# Topics of the SCOT Arena closed loop used by scot_debug (probed 2026-11-24 in a live run, container scot-arena:noetic, front end v11vel)

Probe: `rostopic list` (165 topics) and `rostopic type` / `rostopic echo -n1 <topic>` in the container of `dbg-P1s1011-v11vel-20261124-232435`. Frames: the world frame is `odom` (= `map` = Gazebo world, identity); `/scot_disc/odom` carries the header frame `scot_disc/odom` (identity to `odom`).

| Topic | Type | Frame | Used for | In the bag (replay) |
|---|---|---|---|---|
| `/scot_disc/rgbd/rgb/image_raw` | sensor_msgs/Image | camera | RViz image panel "Robot RGB" (compressed transport) | no |
| `/v11/umap/visualization/bbox_rgb_visualization` | sensor_msgs/Image | | RViz image panel "v1.1 detections on RGB" (the masktrack node publishes no mask / tracked-point image; `/v11/model_output/obstacles_sam` is umap/Obstacles, not an image) | no |
| `/scot_disc/rgbd/depth/points` | sensor_msgs/PointCloud2 | `scot_disc/rgbd_camera_optical_frame` | input of the decimator in `scot_debug_viz.py` (every 8th point, 4 Hz) | no |
| `/scot_debug/cloud` | sensor_msgs/PointCloud2 | camera | output of the decimator, RViz depth cloud | n/a |
| `/frontend/tracks` | frontend_msgs/ScotTrackArray | `odom` | SCOT tracks: id, status, mover, radius, modes[].x = [px, py, vx, vy] | yes |
| `/pedsim_simulator/simulated_agents` | pedsim_msgs/AgentStates (`agent_states[]`) | `odom` | GT pedestrians (id, pose, twist) | yes |
| `/scot_disc/odom` | nav_msgs/Odometry | `scot_disc/odom` | robot position, speed, min distance to GT | yes |
| `/v11/umap/3D_bounding_boxes` | umap/BoundingBoxes3D | camera optical | v1.1 3-D detections, drawn as cubes by `scot_debug_viz.py` (scale = width, height, thickness) | yes |
| `/scot_debug/markers` | visualization_msgs/MarkerArray | `odom` | everything of `scot_debug_viz.py`: track discs, ids, velocity arrows, 1 s predictions, GT discs, robot, camera FOV, min-distance text, 3-D detections | n/a |
| `/input/reference_path` | nav_msgs/Path | `odom` | T-MPC reference path | yes |
| `/mpc_planner/planned_trajectory` | visualization_msgs/MarkerArray | | T-MPC planned trajectory | no |
| `/mpc_planner/obstacle_predictions` | visualization_msgs/MarkerArray | `map` | planner-side obstacle predictions (off by default, large) | no |
| `/scot_obstacles_tmpc_markers` | visualization_msgs/MarkerArray | `odom` | obstacles as the planner receives them (off by default) | no (`/doa_obstacles_tmpc` is in the bag, not drawn) |
| `/scot_arena/static_costmap_planner_3hz` | nav_msgs/OccupancyGrid | `odom` | static channel costmap (3 Hz throttle of `/static_costmap/planner_costmap`, recorded in the bag) | yes |
| `/map` | nav_msgs/OccupancyGrid | `map` | static map (walls, racks) | no |

Other topics that exist and can be added in RViz by hand: `/scot_disc/visualize/model` (robot model markers), `/v11/rematch/visualization/tracked_obstacles` and `/v11/rematch/visualization/text_markers` (v1.1 fine tracker markers), `/v11/rematch/obstacle_paths` (v1.1 paths), `/umap/nonground_points`, `/scot/static_points`, `/mpc_planner/guidance_planner/trajectories`, `/mpc_planner/robot_area`.

The bag (`raw.bag` of a run) records no images and no point clouds, so a replay shows tracks, GT, robot, 3-D detections, reference path; the two image panels and the cloud stay empty.
