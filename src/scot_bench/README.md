# scot_bench

Scene, evaluation and calibration tools for the SCOT v2 tracker (ROS-free core, Python 3.8+; numpy, scipy,
pyyaml, matplotlib (Agg, optional: plots are skipped without it), motmetrics optional).
Run from `src/scot_bench/src` (or `pip install -e .`): `python -m scot_bench.<module> ...`; pytest: `python -m pytest tests`.

| Module | Purpose |
|---|---|
| `scenario`, `trajectory`, `validator` | scenario YAML, scripted pedestrians, validity checks |
| `labeler`, `difficulty` | crossing events, occlusion/FOV intervals, survivability |
| `evaluation`, `predictive`, `mot` | MOTA/IDF1/IDSW, NEES, mixture NLL, coverage vs GT |
| `calibrate` | P_D(axial depth), clutter density lambda_fa and measurement noise from GT -> YAML block |
| `calibrate_appearance` | same/different-identity cosine statistics -> appearance LLR parameters |
| `calibrate_motion` | prediction motion model (CV vs bounded-velocity OU) by multi-horizon predictive likelihood |
| `episodes` | evaluation of the tracker's ambiguity-episode log (reliability, statistics) |
| `scripts/bag_to_csv.py` | bag -> CSV files below (needs ROS) |

## CSV files written by `bag_to_csv.py` (one directory per run)

| File | Columns |
|---|---|
| `gt.csv` | `t,id,x,y,vx,vy` (pedsim AgentStates; frame assumed = world frame, TO VERIFY ON ARENA) |
| `tracker.csv` | `t,track_id,mode_idx,weight,x0..x3,P0..P15,existence` (sentinel row `track_id=-1` for an empty frame) |
| `camera.csv` | `t,x,y,yaw` of `--camera-frame` (forward-pointing frame) at every tracks stamp |
| `detections.csv` | `t,det_id,cx,cy,cz,x,y,z,width,height,thickness` from `/umap/3D_bounding_boxes`. `cx,cy,cz` = centroid in the camera optical frame as published (x right, y down, z forward), `x,y,z` = same point in `--world-frame` with TF at the message stamp (`/tf`, `/tf_static` from the bag). `det_id` = `box_ids[i]` (what the tracker uses). Empty frame: one row with `det_id=-1`, NaN fields. Frames with failed TF are skipped and counted in `meta.json`. |
| `camera_optical.csv` | `t,x,y,yaw,z,pitch`: pose of the optical frame at each detection stamp; `yaw` = heading of the optical z axis (viewing direction) |
| `meta.json` | `fx,fy,cx,cy,width,height` (needs `--camera-info-topic`), image size from the boxes message, counts. `calibrate` reads `fx` here (default 554.38). |
| `appearance.csv` | `t,det_id,valid,e0..e{D-1}` from `--appearance-topic` (AppearanceResult), optional |

The noise model of `umap/scot/cv_filter.h::measurementCovariance` is defined in camera axes:
`sigma_lat = z*sigma_px/fx`, `sigma_depth = depth_quad*z^2`, plus `sigma_body^2` isotropic. `calibrate`
fits exactly these three numbers (and reports bias); the output YAML keys are `noise.sigma_px`,
`noise.depth_quad`, `noise.sigma_body`, `noise.fx`, plus `lambda_fa`, `p_d_table_range`, `p_d_table_value`.

## Calibration commands

```
python -m scot_bench.calibrate --run-dir RUN [--run-dir RUN2 ...] --out-dir OUT \
    [--scenario scenario.yaml] [--fov-deg 86 --min-depth 0.3 --max-depth 7.0] [--match-gate 0.75] \
    [--bias-mode include|remove] [--n-boot 100]
python -m scot_bench.calibrate_appearance --embeddings RUN/appearance.csv --detections RUN/detections.csv \
    --gt RUN/gt.csv --out-dir OUT_APP --run-id RUN
```
`OUT` must not exist or be empty. Outputs: `calibration.yaml` (merge into `scot_tracker.yaml`; carries
the run ids), `calibration.json`, `calibration_report.md`, `p_d.png`, `residuals.png`, `clutter.png`.
Defaults of FOV/depth equal `scot_tracker.yaml` (`fov_half_angle_deg` 43, `fov_max_depth` 7). **Sensing range = axial depth z** (distance along the optical axis, as the depth camera clips and the detector's `max_dist` limits; a point at z 6.9 m, bearing 40 deg, Euclidean 9 m, is in range of a 7 m camera): labeler `in_fov`/occlusion, P_D(depth) bins, clutter density (per m^2 of FOV area `tan(fov/2)(z_max^2 - z_min^2)`) all use it. Scene yaml `camera.min_depth` / `camera.max_depth` (before 2026-11-07 `min_range` / `max_range`, same values; both are read, both written). Legacy flags `--min-range/--max-range` still work. Occluder
polygons and pedestrian radii come from `--scenario` or `<run-dir>/scenario.yaml`; occluders that are
not listed there appear as missed detections (P_D biased low).

## Motion model for prediction

```
python -m scot_bench.calibrate_motion --gt RUN/gt.csv --out-dir OUT_MOT --self-consistent [--sigma-meas 0.10]
python -m scot_bench.calibrate_motion --gt eth_obsmat.txt --fps 25 --horizons 0.4 0.8 1.2 2 4 6 --out-dir OUT_ETH --self-consistent
```
Fits `cv` (sigma_a), `ou` (tau_c, sigma; mean as CV, covariance F_cv P F_cv^T + Q_ou) and `ou_zero`
(velocity mean decays to rest) on train ids and scores held-out ids at tau in {0.2, 0.5, 1, 2, 3, 4, 6} s: log
score, coverage of the 1-eps region (target 0.95), mean 1-sigma semi-axis, ellipse radius, RMSE. The report
contains the closed-form F/Q and ready-to-paste C++/Python code. Output keys: `motion_model`, `motion_sigma_a`
or `motion_tau_c` + `motion_sigma`.

`--self-consistent` (recommended): the Kalman filter that produces the initial states (x, P) uses the same motion
model as the predictor, and its parameters are iterated to the fitted ones (relative change < 1 %, at most 20
iterations; the sequence is printed and written to `motion_report.md` / `motion.json`). Without it the filter is a
fixed CV filter with `--filter-sigma-a` (default 1.0), which on ETH/UCY data gave held-out coverage 0.996-0.999 of
the 95 % region at all horizons and an extra predictor noise fitted to 0 (the filter's own P is already too wide);
a manual fixed point on zara01 was sigma_a ~ 0.16 with coverage 0.95-0.97. With the option `--filter-sigma-a` is only
the start value. The update is damped (geometric mean of old filter value and fit) because the plain update can
2-cycle from a far start. Bootstrap CIs keep the converged filter fixed.

## Episode CSV (`episode_log_path` of the tracker)

Header: `t,episode_id,branch_idx,weight,track_id,det_id,event,note`

* `event` = `row`: one row per frame, per branch, per track of the episode: `t` = sensor stamp, `weight` =
  normalised branch weight after the frame update, `det_id` = `box_ids` value the track took in that branch, `-1` =
  missed. `branch_idx` is the RANK of the branch by weight in that frame (0 = top), not a persistent id: a branch
  can change rank between frames, so branches are only compared within a frame. Weights of one frame sum to 1.
* `event` = `episode_open` / `episode_close`: `branch_idx`, `track_id`, `det_id` are `-1`; `note` is the reason
  (close: `resolved` = max weight reached 1-beta*eps, `separated`, `timeout`). The close row names no branch; the
  committed branch of a `resolved` episode is the top branch (rank 0) of its last `row` frame.
* Also accepted: the 6-column file `t,episode_id,branch_idx,weight,track_id,det_id` (open/close = first/last
  frame) and the older 8-column file with `reason` instead of `note` and events `open` / `close`.
* Evaluation (`python -m scot_bench.episodes --episodes ep.csv --out-dir OUT [--gt --detections --tracker]
  [--decisions dec.csv | --labels labels.json]`): counts, durations, close reasons, episodes per minute,
  resolved fraction, residual ambiguity at decision times (`dec.csv` has a column `t`; `labels.json` from
  `cli label` gives the decision-relevant events), and with GT + detections + tracker.csv the per-frame reliability
  diagram of branch weights (all branches and top branch) and correctness of the committed branch of resolved
  episodes. Branch truth is per frame; a track's identity is its GT match in the 2 s before the episode opened.
  Resolution is judged against `beta*eps` (`--beta`, `--eps`, defaults 0.5, 0.05).
* No resolved-by-appearance fraction: the log has no appearance rows, and a jump of the top weight cannot be told
  from kinematic resolution without them, so the statistic is not computed.
