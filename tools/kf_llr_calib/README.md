# kf_llr_calib

Offline calibration for the SCOT v1.1 filter (K1/K2) and the LLR association cost (K4), spec `.planning/2026-11-23-kf-llr/spec.md` section 3.
Python 3, numpy / pandas / scipy / matplotlib. Development data only (spec section 4): `calib.py` refuses paths that name the three test bags,
and `gt_from_bag.py` reads only `multi_3_occlusion.bag`.

## Files

| file | role |
|---|---|
| `calib.py` | the calibration CLI (four outputs + `report.md`) |
| `gt_from_bag.py` | real-data GT adapter: mocap in `multi_3_occlusion.bag` -> `gt.csv` (`t,gt_id,x,y,z`) and `cam_pose.csv`, runs on omen (ROS python + numpy only) |
| `to_optical_frame.py` | test helper: rewrites a `make_synthetic.py` dir into the camera optical frame (for `--up-axis -y`) |
| `task_metrics.py` | EPA@1s and the other task metrics; `--cam-pose` switches to the world frame (moving camera, Arena); tests in `test_task_metrics_epa.py` |
| `arena_task_metrics.py` | one Arena run dir -> GT / camera-pose / common-frame csv -> `task_metrics.py --cam-pose` (`<run>/eval_world/`) |
| `make_synthetic.py` | synthetic K6 logs from a correctly specified KF with known q, R(z), appearance model (test only; independent of `calib.py`) |

## Usage

```
python3 calib.py --run-dir <dir with the six K6 *.csv.gz> --gt gt.csv --backbone clip_vitb32 --domain real \
    --cam-pose cam_pose.csv --out <new dir>
```
`--up-axis` (default `z`; `-y` for the camera optical frame, x right / y down / z forward): the log-frame axis that points up. GT, detections, tracks, camera pose
and R are rotated into a z-up work frame before any horizontal/vertical split (GT association gate, depth/lateral decomposition, q_xy/q_z, replay Q), so the default
reproduces the old behaviour exactly. Needed for the real-bag logs: the v1.1 real launch forces the output frame to `d400_depth_optical_frame`.
`--backbone clip_vitb32|dinov2_vits14|resnet50`, `--domain real|sim`. `--out` must be a new dir (a dir that already has `report.md` is refused).
GT csv: `t,gt_id,x,y,z` in the tracker output frame (`odom`); GT is linearly interpolated per id and a query is valid only between two samples
at most `--gt-max-gap` (0.2 s) apart. A candidate or detection gets a GT id = nearest GT person within `--gt-radius` (1.0 m) horizontally.

Camera for the R(z) decomposition (part 2), best to worst:
1. `--cam-pose t,x,y,z,qx,qy,qz,qw` (odom <- camera optical). Depth direction = horizontal projection of the optical z axis.
2. `--cam-origin X Y Z --cam-axis AX AY`: fixed camera, fixed horizontal optical axis in odom.
3. `--cam-origin X Y Z` (default 0 0 0): depth direction = line of sight to the detection. This is an approximation; it mixes lateral error
   into the depth component by sin^2(theta) and biases sigma_l up and sigma_d down off-axis (measured on synthetic data: a_l 0.039 vs true 0.020).

Outputs in `--out`: `report.md` (the four parts, counts, inputs), `calib_summary.json`, `appearance_llr_<backbone>_<domain>.csv` (header `s,llr`,
201 points on [-1,1], `llr = ln p(s|same) - ln p(s|diff)`, not clipped), `appearance_densities_*.csv`, `appearance_llr_*.png`, `rz_bins.csv`,
`rz_fit.png`, `q_profile.png`.

## Real data (dev bag)

On omen: `source /opt/ros/noetic/setup.bash; python3 gt_from_bag.py --bag /data/rosbags/multi_3_occlusion.bag --out-dir <new dir>` (in tmux).
Output already produced: omen `~/SCOT/runs/gt-multi3-20261123/out/`, laptop `.planning/2026-11-23-kf-llr/gt_multi3/` (`gt.csv`, `cam_pose.csv`, `summary.txt`).
`--odom static_cam` (default) writes GT in the legacy camera frame L at one fixed reference camera pose, which is what `odom` is in the v1 replay launch
(static TF odom -> t265_link identity -> d400_depth_optical_frame, yaw=-90 deg roll=-90 deg), and `cam_pose.csv` = constant R_leg_opt, position 0.
`--odom optical` writes GT and cam_pose in `d400_depth_optical_frame` (p_opt = R_leg_opt^T p_L, cam_pose = identity at the origin): use it with `calib.py --up-axis -y` for the v1.1 real-bag logs
(omen `~/SCOT/runs/gt-multi3-20261123-opt/out/`, laptop `.planning/2026-11-23-kf-llr/gt_multi3_opt/`).
If the v1.1 launch instead publishes `odom` = mocap world with the mocap camera pose, use `--odom world`. Check the launch before using the files.
No transform is fitted.

## What the parts do (details and caveats are printed into `report.md`)

1. Appearance LLR. Pairs = rows of `fine_assoc` (inside the gate). Same/diff = GT id of the track's last real measurement (strictly earlier assigned=1
   row; the track's first updated `fine_tracks` row is used as its birth measurement, `--no-birth-bootstrap` to disable) vs the candidate's GT id.
   Histogram bin width 0.04 (50 bins), Gaussian smoothing of counts sigma = 1 bin, floor 0.5 smoothed counts, then normalised; output grid step 0.01 by linear
   interpolation of the bin-centre log densities.
   **Label noise warning (measured on synthetic data).** Nearest-GT labelling with a 1 m gate mislabels a few percent of detections when two people are
   within about 1 m and depth noise is 0.2-0.3 m. The "diff" class is small (about 5 % of pairs), so a 5-8 % label error in the "same" class makes a large share of
   the "diff" pairs actually same-person pairs: with the spec rule the recovered mean s of diff pairs was 0.38-0.53 (true 0.25) and the LLR was compressed. With exact labels (`--truth-cands`, a test hook) the
   analytic LLR was recovered over s = 0.3-0.9 (see below). Mitigations, all optional and off by default so the spec rule stays the default:
   `--track-label-window K` (majority of the last K labels, reduces track-side noise), `--gt-ambig-margin M` (drop candidates whose second-nearest GT person is within
   M m of the nearest; this also removes most genuine close-pair diff samples, so it trades bias for sample size). The report always prints how many
   candidates are ambiguous at 0.3 m. Check the diff count and the AUC before using a file.
2. R(z). Residual = detection centroid - GT. Horizontal depth/lateral decomposition, 0.5 m depth bins, robust spread (1.4826 MAD about the bin median), weighted
   non-negative LS of sigma_d = a_d + b_d z^2 and sigma_l = a_l + b_l z, bootstrap SE. Bins whose spread is >= gate/3 are excluded from the fit because the 1 m gate
   truncates them (measured: including them biased a_d to 0.11 vs true 0.04). The mean offset (vertical: mocap head marker vs centroid; plus the camera-body-to-optical-centre
   extrinsic) is reported separately. A GT clock-shift scan is printed as a diagnostic only. Tracker stamps are image header stamps, mocap stamps are about bag time,
   the real image header is about 46 ms earlier than bag time: use `--gt-time-offset` only after reading the scan.
3. q. Recommended value = from GT accelerations: per-axis variance of velocity increments over lag Delta of Savitzky-Golay velocities, `q = sigma_a^2 * Delta / g`, g the exact
   variance factor of the SG kernel under white-noise acceleration (not fitted). The Delta table shows the scale dependence of q. Cross-check = innovation likelihood: the
   recorded mean log-likelihood of `fine_nis`, and a profile over q of an offline replay of the K1/K2 filter on each track's assigned measurements (association fixed, GT-cleaned).
   Replay and GT value are flagged if they differ by more than a factor 3. On real mocap data GT z is the head marker; q_z there is head bob.
4. NIS. Mean NIS per stage vs the 95 % chi2 band (Bar-Shalom), overall and by time since update, with a track-clustered bootstrap CI. Fine-stage NIS exists only for gated pairs, which
   lowers the expected mean to about 2.89; the gate-truncated band is printed next to the Bar-Shalom band.

## Synthetic end-to-end test

```
python3 make_synthetic.py --out /tmp/syn --r-true-depth --seed 5 --partner-sep 1.1 1.5 --duration 300 --n-episodes 120
python3 calib.py --run-dir /tmp/syn --gt /tmp/syn/gt.csv --cam-pose /tmp/syn/cam_pose.csv --backbone clip_vitb32 --domain sim --out /tmp/cal
python3 calib.py ... --truth-cands /tmp/syn/truth_cands.csv     # exact candidate labels (test hook)
```
Optical-frame check: `python3 to_optical_frame.py --src /tmp/syn --out /tmp/syn_opt`, then calib.py on `syn_opt` with `--up-axis -y`; recovery is identical to the odom-frame run to 4+ digits.
`truth.json` holds the true parameters. `--r-true-depth` evaluates the filter's R at the true depth; without it R is evaluated at the measured depth (as the node does), which
puts the coarse mean NIS about 2 % above 3 (Jensen effect of R(z_meas)); that is a property of the node design, visible in the real report too.

## Round 2 additions (2026-11-24)

- GT labelling is now the CLEAR-MOT one-to-one Hungarian per frame (`--label-rule hungarian`, default; `nearest` = the round-1 rule). Applied to `coarse_dets`, observed `fine_cands`, the track-birth label (taken from the candidate that created the track), the R(z) residuals and the q replay sequences.
- Part 1 also reports the AUC of re-acquisition pairs (`--reacq-gap`, default 0.5 s of `t_since_update`) with counts, bootstrap CI and a Gaussian LLR comparison; the written file still uses all pairs.
- Part 2b: white measurement noise from second differences of GT-labelled detections in three consecutive frames (diagnostic, not used for the yaml).
- Part 3: the q replay uses the refitted R(z) rotated with the camera pose (`--replay-r refit|logged`), q_z grid down to 1e-4, one extra coordinate-descent round, replay NIS at the maximum, R-scale profile, sensitivity rows (logged R, white R). Recommendation rule: q_xy = 3a unless 3a and 3b differ by more than 3x, q_z = 3b.
- Part 6 beta = (observed fine candidates with no GT id + unassigned candidates of an untracked GT person) / frames / V, V = camera frustum cut at `--max-depth` (`--cam-fx --cam-fy --img-w --img-h`).
- Part 7 tau_v: reports the missing coarse-velocity column and the single operating point of the coarse decision; no threshold is chosen from the fine-track proxy.
- `frag_diag.py`: fine-track birth classification (false / fragmentation with reason / genuine), deaths. `python3 frag_diag.py --run-dir RUN --gt gt.csv --up-axis -y --out DIR`.
- `id_metrics.py`: n ids, IDF1, IDSW, FN, FP, MOTA of a tracker CSV (or `fine_tracks.csv.gz` via `--format fine_tracks`) against GT, per-frame Hungarian 1.0 m. `--frustum` counts a GT person only while inside the horizontal FOV and depth range, `--continuity` = CLEAR-MOT pair continuity.

## Round 3 additions (2026-11-24)

- **Part 2M, maximum-likelihood noise fit (the recommended R and q).** `ml_fit_report` maximises the mean innovation log-likelihood of the node's fine-stage filter, replayed
  (vectorised over all track segments, `ml_replay`) over the recorded associations: CV state, Q(dt) rotated like the node, per-measurement R from the K2 form at each candidate's depth
  rotated with the camera rotation, P0 = R / 1.0 I, Joseph update. Free parameters (q_xy, q_z, a_d, a_l) on log-scale, b_d = b_l = 0; L-BFGS-B from `--ml-starts` starts + Nelder-Mead polish.
  Reports the optimum, curvature SE, profile-likelihood 95 % range (`--ml-profile-points`), sequence-clustered bootstrap (`--ml-bootstrap`), the replayed NIS overall and by gap to the previous
  measurement (Bar-Shalom band), and a check fit with b_d, b_l free. GT only labels / cuts the sequences (CLEAR-MOT Hungarian labels). Needs `--cam-pose`.
  Writes `params_proposed.yaml` (ML values) next to `report.md`. The GT-residual R (part 2) and the GT-acceleration q (part 3) stay as diagnostics.
- **Part 7, tau_v ROC** from the new K6 log `coarse_tracks.csv.gz` (`stamp,track_id,box_idx,x,y,z,vx,vy,vz,speed,is_dynamic,matched,dyn_inst,born,P00,P11,P22,P33,P34,P35,P44,P45,P55`, one row per coarse tracker per frame; P = state covariance in the output frame, state order x,y,z,vx,vy,vz; `fine_tracks.csv.gz` gained `P34,P35,P45` at the end):
  rows updated by an association match are labelled via box_idx -> coarse_dets CLEAR-MOT label -> smoothed GT speed (moving > 0.20 m/s, static = no GT id or < 0.05 m/s);
  ROC of the coarse KF speed, tau_v = argmax Youden's J on a 0.01 grid, J also at 0.10.
- `calib.py` sets OMP/OPENBLAS threads to 1 before importing numpy (the ML replay is many tiny matrices).

## Round 4 additions (2026-11-24)

- **`--assoc truth|tracker` (part 2M), default `truth`.** `truth`: for each GT person the replay sequence is ALL observed fine candidates (`fine_cands`, observed = 1) carrying that person's CLEAR-MOT label, in time order, whatever the tracker did; cut only where consecutive labelled candidates of one person are more than `--max-tracker-age` (1.0 s) apart; no gate; at least 4 candidates per sequence. `tracker` = the rounds 2-3 behaviour (the tracker's assigned rows; selection-biased because detections it gated out never enter). Parts 3a/3b (q from GT, q replay) are unchanged and always use the tracker association.
- **Fast replay.** `ml_replay` calls `ml_replay.c` (compiled with gcc into the temp dir on first use, same maths; checked against the numpy replay to 1e-13) and falls back to numpy if gcc fails or `CALIB_NO_C=1`. About 20x faster; truth sequences are long (up to 520 steps) and the numpy loop was too slow for the bootstraps.
- **b_d, b_l decision (`--ml-b-bootstrap N`, default 100).** Rule fixed before the fit: keep b free only if the 95 % sequence-bootstrap CI of the delta LL per innovation excludes 0. An in-sample delta LL of a nested pair is >= 0, so the primary statistic is out-of-bag: resample sequences, refit both models on the resample, evaluate both on the sequences left out. The in-sample and the fixed-parameter views are printed for reference. `params_proposed.yaml` carries the decision.
- **Tail report.** Replayed innovations at the selected parameters: fraction beyond 11.34 / 16.27 / 21.11 / 50 with a sequence-bootstrap CI, d^2 quantiles against chi2(3), fraction beyond the gate per gap bin; for the truth association also the candidate-to-GT distance of the tail innovations and their isolation. The model is not changed by the tail.
- **Cross-evaluation.** The selected parameters are replayed on the other association without refit (a tracker-association fit evaluated on the truth sequences shows the selection bias).
- `make_synthetic.py --jump-prob P --jump-sigma S`: with probability P a detection centroid gets an extra isotropic displacement of std S per optical axis; the filter's R is not inflated (heavy-tailed test case).
- Synthetic check: see the round-4 report; control (no jumps) and jump (P = 0.1, S = 0.3 m) runs in `.planning/2026-11-23-kf-llr/calib_r4/synthetic/`.
