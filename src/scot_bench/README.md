# scot_bench

Scene, evaluation and metric modules of the closed-loop harness (ROS-free core, Python 3.8+; numpy, scipy, pyyaml).
Import from `src/scot_bench/src` (or `pip install -e .`); tests: `python3 -m pytest src/scot_bench/tests` from the repository root (some of them read the scene set and maps under `harness/arena`).

| Module | Purpose |
|---|---|
| `scenario`, `trajectory`, `validator` | scenario YAML (generated `timed` trajectories; `waypoints` and `crossing` for scenes written by hand), scripted pedestrians, validity checks |
| `labeler`, `difficulty`, `survivability` | crossing events, occlusion/FOV intervals, survivability, association difficulty |
| `motion`, `waypoint_graph`, `crowd_sim` | pedestrian paths and speed programs, routes on the free space of a map, crowd background by an offline social-force simulation |
| `study_primitives`, `study_checks`, `scene_stats` | builders of the scene matrix (one per interaction), checks of a built scene, nominal-robot statistics of a scene |
| `skin_variants` | recolour of a pedestrian skin to a target CIELAB difference |
| `evaluation`, `mot` | MOTA/IDF1/IDSW vs GT (one implementation; the test cross-checks it against py-motmetrics when installed) |
| `latency`, `collision_attribution`, `static_layout`, `geometry`, `io_csv`, `ros_mapping` | latency chain, collision attribution, static layer, geometry, CSV readers, ROS message mappings |
| `scripts/bag_to_csv.py` | bag -> CSV files below (needs ROS) |

## CSV files written by `bag_to_csv.py` (one directory per run)

| File | Columns |
|---|---|
| `gt.csv` | `t,id,x,y,vx,vy` (pedsim AgentStates, in the world frame) |
| `tracker.csv` | `t,track_id,mode_idx,weight,x0..x3,P0..P15,existence` (sentinel row `track_id=-1` for an empty frame) |
| `camera.csv` | `t,x,y,yaw` of `--camera-frame` (forward-pointing frame) at every tracks stamp |
| `detections.csv` | `t,det_id,cx,cy,cz,x,y,z,width,height,thickness,u_min,u_max,v_min,v_max,img_w,img_h,box_from_2d` from `/umap/3D_bounding_boxes`. `cx,cy,cz` = centroid in the camera optical frame as published (x right, y down, z forward), `x,y,z` = same point in `--world-frame` with TF at the message stamp (`/tf`, `/tf_static` from the bag). `det_id` = `box_ids[i]` (what the tracker uses). Empty frame: one row with `det_id=-1`, NaN fields. Frames with failed TF are skipped and counted in `meta.json`. |
| `camera_optical.csv` | `t,x,y,yaw,z,pitch`: pose of the optical frame at each detection stamp; `yaw` = heading of the optical z axis (viewing direction) |
| `meta.json` | `fx,fy,cx,cy,width,height` (needs `--camera-info-topic`), image size from the boxes message, counts. |
| `slots.csv` | `t,slot,id,x,y,radius,n_modes,prob0`: the planner's obstacle slots (`/planner/obstacles`); only if the topic is in the bag |
| `static_lethal.csv` | `t,x,y` of the occupied cells of the static channel's costmap (`/scot_arena/static_costmap_3hz`); only if the topic is in the bag |
