# harness/realbag: real-robot bag replay and scoring

One entry for every real-bag run: one bag through one arm (SCOT, DODT, DODT-L or FAPP), its tracks converted to one tracker format and
scored by one scorer (world-frame IDF1 / CLEAR-MOT against the mocap GT). Replaces, as of 2026-12-03, the omen-only flows
`scratch/tune_scot/{run,run2,inner,replay,sweep*}.sh` (SCOT tuning), `rbbl2/rbbl3/rbdl3_run.sh` with `scratch/rb30/**/driver*.sh` (baseline
runs and their tuning) and the laptop scorer `rb_score2.py` with its wrappers. The script headers are the reference for every option.

## Run

```
bash harness/realbag/realbag_launch.sh <run-id> --arm scot  --bag multi_3_occlusion [--params <yaml>]... [--v11-arg K:=V]...
bash harness/realbag/realbag_launch.sh <run-id> --arm dodt|dodtl|fapp --bag <bag> [--extra <yaml|none>] [--pcgen-extra <yaml|none>] ...
```

`realbag_launch.sh` (host) checks the bag, the GT dir and the overlay build stamp, then starts `arena_launch.sh job <run-id> bash
$SF/harness/realbag/realbag_run.sh <args>`: a tmux window in `$TMUX_SESSION`, the run dir `$RUNS_DIR/<run-id>/` with `cmd.txt` and
`run.log`, the framework tree read-only. Inside the container `realbag_run.sh` waits for the 1-up lock `$RUNS_DIR/.gazebo_1up.lock` (the
lock of the Arena mini batch; the replay is real-time at the play rate, so it must not share the machine), runs the arm's replay, releases
the lock, converts and scores.

A sweep is a list file run one at a time (`realbag_sweep.sh <tag> <list>`, format in its header), started in its own tmux window:
`bash harness/arena/arena_launch.sh host rbsweep-<tag> 'bash ../realbag/realbag_sweep.sh <tag> ../realbag/sweeps/<list>'`.
It writes `$RUNS_DIR/realbag-<tag>.summary` (one line per run with EXIT and the scores).

## Arms and their defaults

| arm | replay | defaults | tune with |
|---|---|---|---|
| `scot` | `scot_replay.sh`: roscore, `rosparam load` of each `--params` file, then the SCOT tree's `src/umap/launch/pilot_v11_realbag_frozen.launch` (+ `rosbag_v11_frozen.yaml`), rate 0.04 | the SCOT tree's launch and module defaults (one parameter source; nothing SCOT-specific lives here) | `--params` (node private params, e.g. `segfirst_node: {v_min: 2}`), `--v11-arg K:=V` (launch args) |
| `dodt` | `bf_replay.sh` pass dodt: `src/bf_baselines/launch/dodt_realbag.launch`, rate 0.25 | `config/dodt.yaml` (frozen c1) | `--extra` (replaces the default) |
| `dodtl` | pass dodtl: the same launch with `yolo:=true` | `config/dodtl.yaml` (frozen m4), YOLO conf 0.65, cpu | `--extra`, `--yolo-conf`, `--yolo-device` |
| `fapp` | pass fapp: `fapp_realbag.launch` (pointcloud_generator + `fapp_live`) | `config/fapp_map.yaml` (f2) + `config/fapp_pcgen.yaml` (p11) | `--extra` (mot_mapping), `--pcgen-extra` |

The baseline configs are the frozen dev-bag choices of the three 2026-11-30/12-01 tuning rounds, copied verbatim with their provenance
in the header; `test_realbag.py` checks they equal the Arena frozen values (`src/bf_baselines/config/dodt*_frozen.yaml`, the
`fapp_live.launch` defaults) up to the floor height. `--extra none` is the untuned base (`bf_extra_none.yaml`). An `--extra` file replaces
the default, as the old `BF_*_EXTRA` did, so the old sweep yamls (complete overrides) rerun unchanged.

`config/scot_tune_20261202/` holds the omen SCOT tuning configs of 2026-12-02/03 (verbatim). They ran with V_MIN 3 as the module default;
the SCOT tree now has V_MIN 2, so to rerun one as it ran, load `config/scot_vmin3_omen.yaml` first:
`--params config/scot_vmin3_omen.yaml --params config/scot_tune_20261202/lp16.yaml`. w02/w05 had no yaml, only `masktrack_W:=0.2/0.5`
(`--v11-arg`).

## Bags and GT

`REALBAG_DIR` (harness/scot.env) holds `<bag>.bag` (`multi_3_occlusion` = dev bag; `multi_2`, `occlusion`, `pure_transverse_1` = test bags)
and `gt/` with the GT files listed in `gt.sha256` (mocap poses `<bag>_h.csv`, depth-frame record times `<bag>_depth_rec_t.csv`, the manual
appear windows of the test bags). Files must be physically there (a symlink out of the dir dangles in the container). The scorer refuses a
GT file whose sha256 differs. The static camera pose per bag is `src/bf_baselines/config/realbag_floor_calib.yaml` (the file the baselines'
`pose_fix.py` also reads).

Bag mount: `arena_launch.sh` mounts `REALBAG_DIR` read-only at `/bags` (`realbag_launch.sh` refuses to start while it does not).

## Outputs (run dir)

- `realbag.txt`: the resolved settings (arm, bag, rate, params, launch args, extras, the replay/convert/score commands).
- `out/`: the replay's own files. SCOT: `kf_log/` (`fine_tracks.csv.gz` = the published tracks), `perc.log`, `rosparam_dump.yaml`,
  `override_applied.txt`, `params_<k>_<file>`, `versions.txt`, `bagplay.log`. Baselines: `<arm>_native.csv`, `<arm>_diag.txt`,
  `config_dump/` (package config, launch, the extras used, `rosparam_<arm>.yaml`), `versions.txt`, `bag_info.txt`.
- `out/scorer/<arm>.csv` (`scot_legacy.csv`, `dodt.csv`, `dodtl.csv`, `fapp.csv`): `time,tracker_id,pos_*,vel_*`; SCOT in the legacy
  camera frame (scored with `legacy`), baselines in the mocap world frame (`world`).
- `score.json` (all frames), `score_manual.json` (manual appear windows; same as `score.json` on bags without them); `run.log` ends with
  `SCORE {...}`, `SCORE_MANUAL {...}`, `EXIT=`. A run is judged by its score and `perc.log` sheds / `*_diag.txt` lag lines, not by EXIT.

Re-scoring an existing run on any host: `python3 harness/realbag/rb_score.py <bag> <run>/out/scorer/<arm>.csv world|legacy [--manual] --gt-dir <gt>`.

## Files

| file | role |
|---|---|
| `realbag_launch.sh` | host entry (one run) |
| `realbag_sweep.sh` | host, a list of runs one at a time |
| `realbag_run.sh` | container: options, defaults, lock, replay, convert, score (`--dry-run` prints the resolved settings) |
| `scot_replay.sh` | container: SCOT replay (from omen `inner.sh` + `replay.sh`) |
| `bf_replay.sh` | container: baseline replay (the archived `bf_realbag_replay.sh`, tree path only changed) |
| `scot_realbag_to_scorer.py`, `bf_realbag_to_scorer.py` | track converters (verbatim) |
| `rb_score.py`, `gt.sha256` | the scorer (from `rb_score2.py`, scoring code unchanged) and its GT manifest |
| `config/` | frozen baseline overrides, SCOT tuning configs |
| `sweeps/` | list files (`bv_proofs.list`: the reproduction runs against omen) |
| `test_realbag.py` | pytest: argument flow, config consistency, scorer, converters |
