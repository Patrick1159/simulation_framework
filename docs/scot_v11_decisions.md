# SCOT v1.1: confirmed technical decisions (as of 2026-11-25)

This file lists the design decisions that are confirmed by data and accepted by the PI. Each entry gives the decision, the evidence and the flag or parameter that implements it. Development recording = `multi_3_occlusion` (static camera, 3 people). Arena = the closed loop in Arena-Rosnav with T-MPC. Arena batches have 1 seed per cell and are preliminary. The prose explanation is in the SCOT Feishu wiki ("SCOT 系统设计总览").

## Evaluation
- **Primary metric: EPA@1s** (ViP3D, Gu et al. CVPR 2023, Eq. 3–4).
  - Bipartite matching on the current position, gated at τ_cur; a hit is a 1 s prediction error ≤ τ_fut.
  - The value is averaged over (τ_cur, τ_fut) = (0.25, 0.5), (0.5, 1), (1, 2) m, following the threshold averaging of Peri et al. CVPR 2022, scaled to indoor pedestrians.
  - FP = all published rows.
  - Secondary metrics: coverage, 1 s error and FP/frame at each τ_cur. Coverage is reported over all GT persons, with the moving-only variant next to it.
  - Code: `tools/kf_llr_calib/task_metrics.py`.
- **Procedure.** One switch at a time from v1. Targets are stated before a run.
  - Filter switches are judged first in an offline replay with truth association.
  - Then end to end on the development recording (3 replays).
  - Then the Arena closed loop (10 runs: 5 scenes × 2 seeds).
- **Criterion for detection and dynamic-decision switches:** EPA@1s plus the Arena closed loop. Coverage is always reported but does not veto on its own.

## Detection (U-depth, class-agnostic)
- **Kept: the horizontal box merge** (`legacy/merge` true).
  - Turning it off fragments people: EPA 0.42 → 0.09, IDSW 10 → 80, duplicates ×3.
- **Adopted: v2's far-range scheme** (`legacy/udepth_thresh` false): a metric count threshold fy·0.3/z with ground removal, replacing v1's column-normalised fraction (0.03).
  - Arena recall at 4–7 m: v1 25 %, v2 96 %.
  - Development recording: EPA 0.455 → 0.510, coverage at 1 m 0.745 → 0.809, FP unchanged, coarse-id changes 68 → 35.

## ① Tracked-point velocity (`masktrack_node`, `legacy/velmeas` true)
- **Mechanism.** FastSAM-s box prompt plus a depth cut (z ± thickness/2 ± 0.3 m). Shi–Tomasi corners inside the mask. Pyramidal KLT with a forward-backward check (Kalal et al. 2010). Points are lifted to 3-D with the camera pose at each point's own stamp.
- **Velocity.** The median 3-D displacement over W = 0.3 s. Σ = diag((1.4826·MAD)²/n + 0.10²). No reading if n < 10.
- **Fusion.** A sequential KF velocity update after the position update in the fine stage (H_v = [0 I]).
- **Seeding.** Quality level 0.001 (the forward-backward check is the reliability test; the quality level is only a pre-filter). Erosion and minDistance are scaled by fx/605.33.
- **Evidence.**
  - Offline 1 s RMSE 0.773 → 0.656 m (CI of the difference [−0.169, −0.071]).
  - Development recording: EPA 0.25 → 0.42, IDSW 17 → 10.
  - Arena: velocity error median 0.12 m/s, NIS 0.99.
- **Dropped:**
  - switch ② (instance selection by track): instances flicker and chains break;
  - decorrelated velocity updates: worse;
  - ML-fitted Q/R (1.615 m against v1's 0.773 m);
  - dt-scaled Q (0.794 m).
  - v1's Q, R and dt are kept.

## Dynamic decision: B v2 (coarse stage) (`legacy/dyntest` true, `dyntest/stage` coarse)
- **Rule.** Only coarse-dynamic objects enter the fine stage (coarse-to-fine invariant).
- **Test.** At the coarse stage, the centroid-speed `isDynamic` is replaced by a significance test on the ① velocity: vᵀΣ⁻¹v > χ²₃(0.99) = 11.34.
- **Latch.** A track latches as dynamic at its first passing reading and never reverts. Undecided objects stay in the planner's static channel.
- **Birth.** A latched object is born in the fine stage with the triggering ① velocity (`init_vel`, P_vv = R_v).
- **Evidence.**
  - Development recording: EPA 0.421 → 0.455, FP 0.85 → 0.30.
  - Arena: static FP reaching the planner 2.92 → 0.045 per frame, goal 5/15 → 15/15, brake share 0.21 → 0.07, first-export velocity error 1.09 → 0.19 m/s.
- **Dropped variants:**
  - "most recent test decides": a pillar reading reverts tracks;
  - SPRT;
  - a test on the fused posterior: it contains the centroid velocity;
  - passing all objects to the fine stage: violates coarse-to-fine;
  - the centroid speed as a recall aid: re-admits ghosts.
- **Open (diagnosis running):** pedestrians that never latch. Main loss: no coarse track at 4–7 m (63 % of uncovered planner-side frames), addressed by the v2 threshold.

## Fine stage
- v1's cost (position + appearance) and v1's KF parameters.
- **Data-flow fix:** the fine stage uses only real detections (`legacy/dataflow` false). IDSW 45 → 17.
- **Appearance backbone:** DINOv2 ViT-S/14 (PI decision).
  - The pooled AUC table was a pooling artefact and has been retracted.
  - Whether appearance helps is decided by the pilot's appearance vs geometry-only comparison.

## Transport and real time
- **Bridge fix A (kept).** Never publish an empty heartbeat in place of late tracks. Forward the latest tracks predicted to now (x + v·Δt).
- **Approved, being built:**
  - (i) The coast bounds the track's lifecycle age, not transport latency.
  - (ii) masktrack load shedding: process the newest frame only, and publish an empty reading for each dropped stamp so that the fine-stage join never waits.
  - Cause: the masktrack FIFO backlog delivered tracks up to 2 s late (median 0.9 s in P1/P2), and the bridge then dropped them.
- **Checked, not a bug:** late ① readings are applied through the coarse stamp map (4.3 s).

## Planner interface
- T-MPC with the guidance planner (4 guided + 1 unguided solver). Dynamic discs are hard constraints; the static channel uses half-spaces with slack. The reference path is A* on the known static map, computed once.
- **Slot radius: decided to come from the FastSAM mask's 3-D footprint, estimated as a track state** (PI decision 2026-11-25): per-frame robust half-width (max over rows), track radius = median over frames, no heading gate (PI, keep it simple; DOTP and FAPP use a fixed radius), not the box half-extent (median 0.51 m against the oracle's 0.343 m). Not built yet.

## Simulation assets
- High-contrast clothing textures for all pedestrian skins (PI decision 2026-11-25). Sim masks have 7–9× fewer corners than the real recording at matched pixel height. Built in staging; switched between batches.

## Main line switched to the segmentation-first front end (PI decision 2026-11-25)
- **Problem.** The U-depth horizontal merge glues pedestrians to adjacent pillars and walls. The box is then not one object, which causes three failures:
  - FastSAM's box prompt picks the structure (60 % of the "coarse track, no ① reading" frames in the diag runs);
  - the box centre lies 1–3 m off the pedestrian (48 % of the link-1 frames);
  - ids fragment (3.5 coarse ids per encounter).
- **Mechanism.** FastSAM-s "everything" on the whole frame comes first. An exclusive, outermost-first partition turns the nested proposals into one segment per pixel (panoptic-style overlap resolution). The tracked points (KLT + forward-backward check) carry identity, and a segment is claimed by the votes of the points inside it. New tracks are tentative until 3 mask claims (SORT/DeepSORT-style initiation). Fragments inside a confirmed track's 3-D box are absorbed. The ① velocity, the χ² test and the latch are unchanged; M-of-N confirmation is available (`dyntest/confirm_m|n`, 1/1 in use).
- **Evidence.** Arena, 10 cells × 2 reps, hc2 skins, single seed per cell, preliminary:
  - planner moving coverage 0.852 vs 0.699 for the U-depth P1 config, 8/10 cells, run-to-run spread 0.02 vs 0.12;
  - static-FP tracks 16 vs 27;
  - detection → latch 0.70 vs 1.07 s.
  - Dev recording: EPA 0.518 vs 0.510.
- **Open costs:**
  - coarse-node SIGSEGV in 3/34 runs;
  - duplicate tracks 0.67 vs 0.49 per moving frame;
  - worker p95 76 ms > 66.7 ms;
  - P3 s1013 loses (no detection within 1 m).
- **Baseline.** scot-v1.1 with U-depth plus the masktrack depth-range fix (P1) is frozen as the comparison baseline.
- Code: branch `segfirst` (`segfirst_node.py`, `segtrack.py`, coarse `tracker_node/EXTERNAL_IDS`, launch arg `frontend:=segfirst`).

- CORRECTION: duplicates per moving frame are 0.053 (segfirst) vs 0.009 (P1) counted per message; the 0.67/0.49 figure was a readout artefact (dup_diag/report.md).

## 2026-11-25 (late): segfirst frozen for the experiment runs
- **Baseline algorithm:** committed on the segfirst branch (local commit, not pushed).
- **Freeze on top of it:** an identity-preserving worker speed-up.
  - Seeding caches.
  - The mask-independent work runs while FastSAM computes.
  - GPU seeding regions and percentile gathers.
  - The worker follows the FastSAM thread's frame.
- **Identity:** a zero-shed slow replay of the dev bag gives byte-identical tracks for the baseline and the frozen version.
- **Arena timing, one run per cell:** worker latency median/p95 went from about 48/77 ms to 41/55–58 ms; frames over the 66.7 ms budget fell from 12–14 % to 2 %.
- **Not in the freeze:**
  - FP16 FastSAM (user decision pending);
  - the TF lookup stalls;
  - the response to sudden pedestrian turns, the first algorithm item of the next stage.
