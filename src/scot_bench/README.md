# scot_bench

Scene, evaluation and metric modules of the closed-loop harness (ROS-free core, Python 3.8+; numpy, scipy, pyyaml).
Run from `src/scot_bench/src` (or `pip install -e .`); pytest: `python -m pytest tests`.
The tracker calibration and replay-evaluation stack (`calibrate*`, `episodes`, `cli`, `detmatch`, `stats`, `plots`, `motion_review`) and the
old debug renderer (`debug_*`, `render_run.py`) were removed on 2026-12-02; they are in git history (866384e and earlier).

| Module | Purpose |
|---|---|
| `scenario`, `trajectory`, `validator` | scenario YAML, scripted pedestrians, validity checks |
| `labeler`, `difficulty`, `survivability` | crossing events, occlusion/FOV intervals, survivability, association difficulty |
| `evaluation`, `mot` | MOTA/IDF1/IDSW vs GT (one implementation; the test cross-checks it against py-motmetrics when installed) |
| `latency`, `collision_attribution`, `static_layout`, `geometry`, `io_csv` | latency chain, collision attribution, static layer, geometry, CSV readers |
| `scripts/bag_to_csv.py` | bag -> CSV files below (needs ROS) |

## CSV files written by `bag_to_csv.py` (one directory per run)

| File | Columns |
|---|---|
| `gt.csv` | `t,id,x,y,vx,vy` (pedsim AgentStates; frame assumed = world frame, TO VERIFY ON ARENA) |
| `tracker.csv` | `t,track_id,mode_idx,weight,x0..x3,P0..P15,existence` (sentinel row `track_id=-1` for an empty frame) |
| `camera.csv` | `t,x,y,yaw` of `--camera-frame` (forward-pointing frame) at every tracks stamp |
| `detections.csv` | `t,det_id,cx,cy,cz,x,y,z,width,height,thickness` from `/umap/3D_bounding_boxes`. `cx,cy,cz` = centroid in the camera optical frame as published (x right, y down, z forward), `x,y,z` = same point in `--world-frame` with TF at the message stamp (`/tf`, `/tf_static` from the bag). `det_id` = `box_ids[i]` (what the tracker uses). Empty frame: one row with `det_id=-1`, NaN fields. Frames with failed TF are skipped and counted in `meta.json`. |
| `camera_optical.csv` | `t,x,y,yaw,z,pitch`: pose of the optical frame at each detection stamp; `yaw` = heading of the optical z axis (viewing direction) |
| `meta.json` | `fx,fy,cx,cy,width,height` (needs `--camera-info-topic`), image size from the boxes message, counts. |
| `appearance.csv` | `t,det_id,valid,e0..e{D-1}` from `--appearance-topic` (AppearanceResult), optional |
