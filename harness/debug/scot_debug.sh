#!/usr/bin/env bash
# scot_debug.sh: one-click qualitative debug launcher (Gazebo GUI + RViz) for the SCOT Arena closed loop. Operator tool, changes nothing in the harness.
#
#   ./scot_debug.sh                                  run with debug.conf as it is
#   ./scot_debug.sh --variant P2 --seed 1012 --peds 6 --backbone dinov3_vits16 ...    any key of debug.conf: --kebab-case value (or --key=value)
#   ./scot_debug.sh replay <batch run id|run dir> [--checkout]   re-run ONE batch run as it was (same scene.yaml / skins / seed, world, start mode, vref, ref path, pipeline, every arena_scot_run.sh argument parsed from its recorded
#                                                    cmd.sh) with Gazebo GUI + RViz + videos; refuses when the code trees or overlays differ from the recorded revisions, --checkout makes git worktrees of them (alias: --from-run RUN)
#   ./scot_debug.sh bag-replay <run-id|run dir> [--rate 0.5] [--start 10]   play a finished run's bag in RViz (no Gazebo; pilot runs under /data/scot_pilot/runs and debug runs)
#   ./scot_debug.sh list-runs [pattern] [--limit N]  batch run dirs under BATCH_RUNS with scene, seed, frontend and whether the replay inputs are complete
#   ./scot_debug.sh list                             scenes (variant, seed, persons, map) and the last debug runs with headline metrics
#   ./scot_debug.sh stop [run-id]                    stop a running debug run / replay (docker stop + kill its tmux window); default: the newest
#   --dry-run                                        print the resolved configuration and the exact commands, start nothing
#   --conf FILE                                      use another conf file instead of debug.conf
# SCENE_MODE=study: CELL + SEED from harness/arena/scot/scenes/study_v1 (harder scenes; see COMMANDS.md 更困难的场景). Mechanism: resolves the config, (SCENE_MODE=gen) generates the scene in the image, then calls the existing arena_launch.sh `scot` mode (tmux session `scot`, window = run id,
# cmd.txt + run.log in the run dir) with RENDER=gpu on the host display, and starts gzclient + RViz + the marker node inside the same container with docker exec.
set -uo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
die() { echo "ERROR: $*" >&2; exit 1; }

# ---------------------------------------------------------------- arguments
SUB=run
case "${1:-}" in run|replay|bag-replay|list-runs|list|stop|help) SUB=$1; shift;; -h|--help) SUB=help; shift;; esac
[[ $SUB == help ]] && { sed -n 2,16p "${BASH_SOURCE[0]}"; exit 0; }
CONF=$HERE/debug.conf; DRY=0; POS=(); OVR=()
RATE=1.0; START=0; FROM_RUN=""; CHECKOUT=0; LIMIT=60
while [[ $# -gt 0 ]]; do case "$1" in
  --dry-run) DRY=1; shift;;
  --conf) CONF=$2; shift 2;;
  --rate) RATE=$2; shift 2;;
  --start) START=$2; shift 2;;
  --from-run) FROM_RUN=$2; SUB=replay; shift 2;;
  --checkout) CHECKOUT=1; shift;;
  --limit) LIMIT=$2; shift 2;;
  --*=*) OVR+=("${1%%=*}" "${1#*=}"); shift;;
  --*) [[ $# -ge 2 ]] || die "$1 needs a value"; OVR+=("$1" "$2"); shift 2;;
  *) POS+=("$1"); shift;;
esac; done
[[ -f $CONF ]] || die "no conf file $CONF"
KEYS=$(grep -oE '^[A-Z][A-Z0-9_]*=' "$CONF" | tr -d '=')
# shellcheck disable=SC1090
source "$CONF"
i=0
while [[ $i -lt ${#OVR[@]} ]]; do
  k=${OVR[$i]#--}; k=${k//-/_}; K=${k^^}; v=${OVR[$((i+1))]}
  grep -qx "$K" <<< "$KEYS" || die "unknown option --${OVR[$i]#--}: not a key of $CONF (keys: $(echo $KEYS | tr ' ' ','))"
  printf -v "$K" '%s' "$v"
  i=$((i+2))
done
for b in VIDEOS GZ_GUI RVIZ VELMEAS KEEP_WINDOW SEG_VIZ; do [[ ${!b} == true || ${!b} == false ]] || die "$b must be true or false (got '${!b}')"; done
[[ $FRONTEND == v11vel || $FRONTEND == v11velgeo || $FRONTEND == gt ]] || die "FRONTEND must be v11vel | v11velgeo | gt"
# pipeline presets (2026-11-25): trees + v1.1 args exactly as the closed-loop rounds sfa (segfirst) and p1 (cmd.txt of sfar2-* / p1r2-*); custom = the trees at the bottom of the conf
PIPE_ARGS=()
COMMON_V11=(--v11-arg legacy_dyntest:=true --v11-arg legacy_udepth_thresh:=false --v11-arg umap_visualize:=false --v11-arg masktrack_diag_dump:=false)
case ${PIPELINE:-custom} in
  segfirst)
    [[ $CONFIRM_M =~ ^[0-9]+$ && $CONFIRM_N =~ ^[0-9]+$ && $CONFIRM_M -ge 1 && $CONFIRM_M -le $CONFIRM_N ]] || die "CONFIRM_M / CONFIRM_N must satisfy 1 <= M <= N"
    SF=$HOME/SCOT/f_ws; OVERLAY=$HOME/SCOT/arena/scot_overlay_ws_fh; OVERLAY_V11=$HOME/SCOT/arena/scot_overlay_ws_sf; SCRIPTS=$HOME/SCOT/f_ws/harness/arena
    PIPE_ARGS=(--v11-arg frontend:=segfirst --v11-arg "dyntest_confirm_m:=$CONFIRM_M" --v11-arg "dyntest_confirm_n:=$CONFIRM_N" "${COMMON_V11[@]}")
    [[ $SEG_VIZ == true ]] && PIPE_ARGS+=(--v11-arg segfirst_viz:=true);;     # debug image on /v11/segfirst_node/viz
  p1)
    SF=$HOME/SCOT/p1_ws; OVERLAY=$HOME/SCOT/arena/scot_overlay_ws_p1h; OVERLAY_V11=$HOME/SCOT/arena/scot_overlay_ws_p1; SCRIPTS=$HOME/SCOT/p1_ws/harness/arena
    PIPE_ARGS=("${COMMON_V11[@]}");;
  custom) ;;
  *) die "PIPELINE must be segfirst | p1 | custom";;
esac
[[ $SCENE_MODE == pilot || $SCENE_MODE == gen || $SCENE_MODE == study ]] || die "SCENE_MODE must be pilot | gen | study"
[[ $STUDY_SKINS == hc || $STUDY_SKINS == stock ]] || die "STUDY_SKINS must be hc | stock"
[[ $RENDER == gpu || $RENDER == cpu ]] || die "RENDER must be gpu | cpu"
[[ $REPEATS =~ ^[0-9]+$ && $REPEATS -ge 1 ]] || die "REPEATS must be a positive integer"
[[ $RUNS_DIR == /data/* ]] || die "RUNS_DIR must be under /data ('/' on omen is full): $RUNS_DIR"
ARENA_LAUNCH=$SCRIPTS/arena_launch.sh
STAGE_ROOT=$RUNS_DIR/_stage
TS=$(date +%Y%m%d-%H%M%S)
SESSION=scot

# ---------------------------------------------------------------- helpers
run_env() {   # env assignments for arena_launch.sh
  echo "SF=$SF OVERLAY=$OVERLAY SCRIPTS=$SCRIPTS OVERLAY_V11=$OVERLAY_V11 RENDER=$RENDER GPU_DISPLAY=$DISPLAY_HOST RUNS_DIR=$RUNS_DIR VIDEOS_ROOT=$VIDEOS_ROOT IMG=$IMG"
}
win_id() { tmux list-windows -t $SESSION -F '#{window_id} #{window_name}' 2>/dev/null | awk -v n="$1" '$2==n{print $1; exit}'; }
kill_win() { local w; w=$(win_id "$1"); [[ -n $w ]] && tmux kill-window -t "$w" 2>/dev/null; true; }
container_up() { [[ -n $(docker ps -q -f "name=^$1\$") ]]; }
metrics_dir() { find "$RUNS_DIR/$1/data" -maxdepth 4 -name planning_metrics.json 2>/dev/null | head -1 | xargs -r dirname; }
headline() {   # headline metrics of a run dir (id); prints one block
  local d; d=$(metrics_dir "$1"); [[ -n $d ]] || { echo "  (no planning_metrics.json in $RUNS_DIR/$1)"; return; }
  python3 - "$d" <<'PY'
import json, sys
d = sys.argv[1]
m = json.load(open(d + "/planning_metrics.json"))
keys = ["valid", "path_length_m", "goal_success", "time_to_goal_s", "mean_speed_mps", "min_clearance_ped_m", "collision_events_ped", "rematch_msgs", "planner_obstacle_msgs", "frontend_variant"]
print("  " + "  ".join("%s=%s" % (k, ("%.2f" % m[k]) if isinstance(m.get(k), float) else m.get(k)) for k in keys if k in m))
try:
    t = json.load(open(d + "/tracking_metrics.json"))
    mot = t.get("mot_visible_gt", {})
    print("  MOT " + " ".join("%s=%s" % (k, mot.get(k)) for k in ("mota", "idf1", "idsw", "fp", "fn") if k in mot))
except Exception:
    pass
print("  metrics dir: " + d)
PY
}
scene_lookup() {   # variant seed -> tab: file map n_persons duration skin_mode valid
  python3 - "$SCRIPTS/scenes/pilot_v1/manifest.csv" "$1" "$2" <<'PY'
import csv, sys
p, v, s = sys.argv[1:4]
rows = list(csv.DictReader(open(p)))
for r in rows:
    if r["variant"] == v and r["seed"] == s:
        print("\t".join([r["file"], r["map"], r["n_persons"], r["duration_s"], r["skin_mode"], r["valid"]])); sys.exit(0)
print("NOT_FOUND\t" + ",".join(sorted(r["seed"] for r in rows if r["variant"] == v)), file=sys.stderr); sys.exit(1)
PY
}
study_lookup() {   # cell seed -> tab: file map n_persons duration density interaction   (manifest.jsonl of the study scene set)
  python3 - "$SCRIPTS/scenes/study_v1/manifest.jsonl" "$1" "$2" <<'PY'
import json, sys
p, c, s = sys.argv[1:4]
rows = [json.loads(l) for l in open(p) if l.strip()]
for r in rows:
    if r["cell"] == c and str(r["seed"]) == s:
        print("\t".join([r["file"], r["map"], str(r["n_persons"]), str(r["duration_s"]), r.get("density_band_name", ""), r["interaction"]])); sys.exit(0)
hit = sorted((r["seed"] for r in rows if r["cell"] == c), key=int)
print("NOT_FOUND\t" + (",".join(map(str, hit)) if hit else "no such cell; cells: " + ",".join(sorted({r["cell"] for r in rows}))), file=sys.stderr); sys.exit(1)
PY
}
study_stage_scene() {   # $1 src scene (host), $2 dest (stage dir): copy; STUDY_SKINS=hc maps the stock Arena skin ids of the study set to the live hc skins (scene set untouched)
  if [[ $STUDY_SKINS == hc ]]; then sed -E -e 's/arena_actor1\b/arena_scot_actor1hc/g' -e 's/arena_actor2\b/arena_scot_hunav_worker_man/g' "$1" > "$2"; else cp "$1" "$2"; fi
}
stage_files() {   # $1 = stage dir (host)
  mkdir -p "$1"
  cp "$HERE/scot_debug.rviz" "$HERE/scot_debug_viz.py" "$HERE/dbg_inside.sh" "$HERE/scot_debug_gen.py" "$1/"
}
xauth_copy() {   # wildcard-host copy of the gdm cookie, like arena_launch.sh; $1 = target file
  local gx=${GPU_XAUTH:-/run/user/$(id -u)/gdm/Xauthority}
  XAUTHORITY=$gx xauth nlist "$DISPLAY_HOST" 2>/dev/null | sed -e 's/^..../ffff/' | XAUTHORITY= xauth -f "$1" nmerge - 2>/dev/null; chmod 600 "$1"
}
tmux_run() {   # $1 window name, $2 shell command: run in tmux session scot, window stays after exit
  tmux has-session -t $SESSION 2>/dev/null || tmux new-session -d -s $SESSION -n idle
  local w; w=$(tmux new-window -d -P -F '#{window_id}' -t $SESSION: -n "$1"); tmux set-option -t "$w" remain-on-exit on
  tmux send-keys -t "$w" "$2" C-m
}

# ---------------------------------------------------------------- list
if [[ $SUB == list ]]; then
  echo "== pilot scenes ($SCRIPTS/scenes/pilot_v1/manifest.csv): --variant V --seed S"
  python3 - "$SCRIPTS/scenes/pilot_v1/manifest.csv" <<'PY'
import csv, sys, collections
rows = list(csv.DictReader(open(sys.argv[1])))
print("%-4s %-5s %-6s %-18s %-9s %-8s %s" % ("var", "seed", "peds", "map", "skins", "valid", "role"))
for r in rows:
    print("%-4s %-5s %-6s %-18s %-9s %-8s %s" % (r["variant"], r["seed"], r["n_persons"], r["map"], r["skin_mode"], r["valid"], r["seed_role"]))
PY
  echo; echo "== study cells ($SCRIPTS/scenes/study_v1/manifest.jsonl): --scene-mode study --cell CELL --seed S"
  python3 - "$SCRIPTS/scenes/study_v1/manifest.jsonl" <<'PY'
import json, sys, collections
rows = [json.loads(l) for l in open(sys.argv[1]) if l.strip()]
cells = collections.OrderedDict()
for r in rows:
    cells.setdefault(r["cell"], []).append(r)
print("%-20s %-4s %-17s %-7s %s" % ("cell", "int", "map", "persons", "seeds (persons if it differs)"))
for c, v in cells.items():
    v = sorted(v, key=lambda r: int(r["seed"]))
    ps = sorted({r["n_persons"] for r in v})
    seeds = " ".join(str(r["seed"]) if len(ps) == 1 else "%s(%d)" % (r["seed"], r["n_persons"]) for r in v)
    print("%-20s %-4s %-17s %-7s %s" % (c, v[0]["interaction"], v[0]["map"].replace("scot_", ""), "-".join(map(str, (ps[0], ps[-1]))) if len(ps) > 1 else ps[0], seeds))
PY
  echo; echo "== last debug runs in $RUNS_DIR"
  for d in $(ls -1dt "$RUNS_DIR"/dbg-* 2>/dev/null | grep -v -- '-gen$' | head -8); do
    id=$(basename "$d"); st=running; container_up "$id" || st=ended
    ex=$(grep -o 'EXIT=[0-9]*' "$d/run.log" 2>/dev/null | tail -1); echo "$id [$st ${ex:-}]"; headline "$id"
  done
  exit 0
fi

# ---------------------------------------------------------------- stop
if [[ $SUB == stop ]]; then
  id=${POS[0]:-}
  [[ -n $id ]] || id=$(docker ps --format '{{.Names}}' | grep -E '^(dbg|replay)-' | head -1)
  [[ -n $id ]] || die "no running dbg-*/replay-* container"
  [[ $id == dbg-* || $id == replay-* ]] || die "refusing to stop '$id': only dbg-* / replay-* runs are ours"
  echo "stopping $id"; docker stop -t 10 "$id" 2>&1 | tail -1; sleep 2; kill_win "$id"
  echo "done. run dir: $RUNS_DIR/$id"; exit 0
fi

# ---------------------------------------------------------------- bag-replay (RViz + rosbag, no Gazebo)
if [[ $SUB == bag-replay ]]; then
  arg=${POS[0]:-}; [[ -n $arg ]] || die "usage: scot_debug.sh bag-replay <run-id|run dir>"
  if [[ -d $arg ]]; then rd=$(readlink -f "$arg"); else
    rd=""; for r in "$RUNS_DIR" /data/scot_pilot/runs "$HOME/SCOT/runs"; do [[ -d $r/$arg ]] && { rd=$r/$arg; break; }; done
  fi
  [[ -n $rd ]] || die "run '$arg' not found in $RUNS_DIR, /data/scot_pilot/runs, ~/SCOT/runs"
  bag=$(find "$rd" -name raw.bag 2>/dev/null | head -1); [[ -n $bag ]] || die "no raw.bag under $rd (run without a bag?)"
  root=$(dirname "$rd"); rel=${bag#$root/}
  rid=replay-$(basename "$rd")-$TS; rid=${rid:0:120}
  stage=$STAGE_ROOT/$rid
  docker_cmd="docker run --rm -it --init --name $rid --gpus all --ipc=host -e NVIDIA_DRIVER_CAPABILITIES=all -v $HOME/SCOT/arena/ws:/ws -v $OVERLAY:/scot_ws -v $SF:$SF:ro -v $RUNS_DIR:/runs -v $root:/bagroot:ro -v /tmp/.X11-unix:/tmp/.X11-unix -v $stage/.xauth:/tmp/.xauth:ro -e DISPLAY=$DISPLAY_HOST -e XAUTHORITY=/tmp/.xauth -e QT_X11_NO_MITSHM=1 -e RVIZ=$RVIZ -e BAG=/bagroot/$rel -e RATE=$RATE -e START=$START -w /ws $IMG bash /runs/_stage/$rid/dbg_inside.sh replay /runs/_stage/$rid"
  echo "== replay $rid"; echo "bag:   $bag"; echo "stage: $stage"; echo "rate $RATE, start $START s, rviz=$RVIZ, display $DISPLAY_HOST"
  echo "cmd:   $docker_cmd"
  [[ $DRY == 1 ]] && { echo "(dry run: nothing started)"; exit 0; }
  [[ -S /tmp/.X11-unix/X${DISPLAY_HOST#:} ]] || die "no X socket for $DISPLAY_HOST (is somebody logged in on omen's screen?)"
  stage_files "$stage"; xauth_copy "$stage/.xauth"
  tmux_run "$rid" "cd $stage; $docker_cmd; echo EXIT=\$? | tee -a $stage/run.log; rm -f $stage/.xauth"
  echo "started in tmux window $rid (session $SESSION). Pause: space in that window (on the compute host: tmux attach -t scot, then select the window)."
  echo "stop: $0 stop $rid"
  exit 0
fi

# ---------------------------------------------------------------- list-runs
BATCH_RUNS=${BATCH_RUNS:-/data/scot_pilot/runs}; GPU_LOCK=${GPU_LOCK-$HOME/SCOT/runs/.gazebo_1up.lock}
PYR=$HERE/scot_debug_replay.py
if [[ $SUB == list-runs ]]; then
  exec python3 "$PYR" list "${POS[0]:-}" --limit "$LIMIT" --runs "$BATCH_RUNS"
fi

# ---------------------------------------------------------------- replay: re-run one batch run (GUI + RViz + videos)
if [[ $SUB == replay ]]; then
  arg=${FROM_RUN:-${POS[0]:-}}; [[ -n $arg ]] || die "usage: scot_debug.sh replay <batch run id|run dir> [--checkout]   (RViz playback of a bag instead: bag-replay)"
  if [[ -d $arg ]]; then rd=$(readlink -f "$arg"); else
    rd=""; for r in "$BATCH_RUNS" "$HOME/SCOT/runs" "$RUNS_DIR"; do [[ -d $r/$arg ]] && { rd=$r/$arg; break; }; done
  fi
  [[ -n $rd ]] || die "run '$arg' not found in $BATCH_RUNS, ~/SCOT/runs, $RUNS_DIR"
  rid_src=$(basename "$rd")
  eval "$(python3 "$PYR" inspect "$rd")" || die "cannot read the recorded command of $rd: ${INPUT_MISSING:-?}"
  [[ -z $INPUT_MISSING ]] || die "run dir $rd lacks replay inputs: $INPUT_MISSING (change for the batch harness: record them; ./scot_debug.sh list-runs shows which runs are complete)"
  [[ $SRC_NDATA == 1 ]] || echo "WARNING: $SRC_NDATA run_* dirs under $rd/data; using $SRC_DATA" >&2
  RC_TREES=0; python3 "$PYR" check "$rd" || RC_TREES=$?
  [[ $RC_TREES == 0 || $RC_TREES == 3 ]] || die "tree check failed"
  REPLAY_MAP=""
  if [[ $RC_TREES == 3 ]]; then
    if [[ $CHECKOUT == 1 ]]; then
      echo "--checkout: the recorded revisions are made available as detached git worktrees under ~/SCOT/replay_trees/ and mounted at the recorded host paths"
      wtargs=(); [[ $DRY == 1 ]] && wtargs=(--dry-run)
      eval "$(python3 "$PYR" worktrees "$rd" "${wtargs[@]}")" || die "could not prepare the worktrees"
    else
      die "refusing to replay: the trees / overlays the replay would mount differ from the recorded ones (table above). Re-run with --checkout to use git worktrees of the recorded revisions."
    fi
  fi
  RTS=$(date +%m%d-%H%M%S)
  rid=dbg-replay-${rid_src}-$RTS; rid=${rid:0:120}
  stage=$STAGE_ROOT/$rid
  # arguments: exactly the recorded ones; only --scene (and --scenario-json) point at the run's own staged copies, and --videos is added
  SCENE_IN=/runs/_stage/$rid/scene.yaml
  ARGS=(); i=0
  while [[ $i -lt ${#REC_ARGS[@]} ]]; do
    a=${REC_ARGS[$i]}
    case $a in
      --scene) ARGS+=("$a" "$SCENE_IN"); i=$((i+2));;
      --scenario-json) ARGS+=("$a" "/runs/_stage/$rid/arena_scenario.json"); i=$((i+2));;
      *) ARGS+=("$a"); i=$((i+1));;
    esac
  done
  VIDEOS_NOTE="on (already in the recorded args)"; if [[ $VIDEOS == true && " ${ARGS[*]} " != *" --videos "* ]]; then ARGS+=(--videos); VIDEOS_NOTE="on (--videos added)"; fi
  [[ $VIDEOS == true ]] || VIDEOS_NOTE="off (--videos false)"
  AL=$R_SCRIPTS/arena_launch.sh
  while IFS='=' read -r from to; do [[ -n $from && $R_SCRIPTS == "$from"* ]] && AL=$to${R_SCRIPTS#$from}/arena_launch.sh; done < <(tr ';' '\n' <<< "$REPLAY_MAP")
  ENVV="SF=$R_SF OVERLAY=$R_OVERLAY SCRIPTS=$R_SCRIPTS OVERLAY_V11=$R_V11 RENDER=$RENDER GPU_DISPLAY=$DISPLAY_HOST RUNS_DIR=$RUNS_DIR VIDEOS_ROOT=$VIDEOS_ROOT IMG=$R_IMG FG=1"
  [[ $R_CPUSET == all ]] || ENVV+=" CPUSET=$R_CPUSET"
  cat <<EOT
================ scot_debug replay ================
source run  : $rd   (scene $(basename "$(dirname "$(dirname "$SRC_DATA")")"), seed $SRC_SEED, frontend $SRC_FRONT)
replay id   : $rid   (tmux window = container = run dir name)
run dir     : $RUNS_DIR/$rid     (replay_of.txt names the source; cmd.txt is the new run's)
scene       : $SRC_SCENE_FILE  -> staged as $SCENE_IN
trees       : SF=$R_SF  OVERLAY=$R_OVERLAY  OVERLAY_V11=${R_V11:-none}  SCRIPTS=$R_SCRIPTS${REPLAY_MAP:+
checkout map: $REPLAY_MAP (host path of the recorded tree -> worktree, applied to the docker -v sources)}
display     : $DISPLAY_HOST  gzclient $GZ_GUI  rviz $RVIZ  render $RENDER   videos $VIDEOS_NOTE ($VIDEOS_ROOT/$rid/)   GPU lock: ${GPU_LOCK:-none}
===================================================
EOT
  echo "arena_scot_run.sh arguments: replay vs recorded (diff, one token per line; '--out-root' is appended by arena_launch.sh in both):"
  diff <(printf '%s\n' "${REC_ARGS[@]}") <(printf '%s\n' "${ARGS[@]}") | sed 's/^/    /'; true
  echo "  (identical apart from the lines above)"
  echo "launch: $ENVV bash $AL scot $rid ${ARGS[*]}"
  if [[ $DRY == 1 ]]; then echo "(dry run: nothing started, nothing staged, no worktree created)"; echo; exit 0; fi
  if [[ $RENDER == gpu && ($GZ_GUI == true || $RVIZ == true) ]]; then
    [[ -S /tmp/.X11-unix/X${DISPLAY_HOST#:} ]] || die "no X socket for $DISPLAY_HOST (is somebody logged in on omen's screen?; or --render cpu)"
  fi
  others=$(docker ps --format '{{.Names}}' | grep -v -E '^(dbg|replay)-' || true)
  [[ -z $others ]] || echo "WARNING: other containers are running (GPU / ports may be shared): $(echo $others | tr '\n' ' ')" >&2
  [[ -f $AL ]] || die "no $AL"
  mkdir -p "$RUNS_DIR" "$VIDEOS_ROOT" 2>/dev/null || die "cannot create $RUNS_DIR"
  stage_files "$stage"
  cp "$SRC_SCENE_FILE" "$stage/scene.yaml"
  [[ -n $SRC_SCENARIO_JSON ]] && cp "$SRC_SCENARIO_JSON" "$stage/arena_scenario.json"
  {
    echo "replay of $rd"; echo "source data dir: $SRC_DATA"; echo "replay id: $rid ($(date -Is))"
    echo "recorded arena_scot_run.sh args: ${REC_ARGS[*]}"; echo "replay args:                     ${ARGS[*]}"
    echo "launch: $ENVV bash $AL scot $rid ${ARGS[*]}"; echo "checkout map: ${REPLAY_MAP:-none}"; echo "scot_debug.sh args: $*"
  } > "$stage/replay_of.txt"
  # docker shim for --checkout: rewrites the host side of the -v mounts of the recorded trees to the worktrees (container paths unchanged, so the overlays' absolute symlinks resolve into the worktree)
  SHIM=""
  if [[ -n $REPLAY_MAP ]]; then
    mkdir -p "$stage/bin"; REALDOCKER=$(command -v docker)
    { echo '#!/usr/bin/env bash'; echo "MAP=$(printf '%q' "$REPLAY_MAP"); REAL=$REALDOCKER"
      cat <<'EOS'
if [[ ${1:-} != run ]]; then exec "$REAL" "$@"; fi
out=(); prev=""
for a in "$@"; do
  if [[ $prev == -v ]]; then
    while IFS='=' read -r from to; do
      [[ -n $from ]] || continue
      if [[ $a == "$from":* || $a == "$from"/* ]]; then a=$to${a#$from}; break; fi
    done < <(tr ';' '\n' <<< "$MAP")
  fi
  out+=("$a"); prev=$a
done
exec "$REAL" "${out[@]}"
EOS
    } > "$stage/bin/docker"; chmod +x "$stage/bin/docker"; SHIM=1
  fi
  {
    echo '#!/usr/bin/env bash'; echo "cd $stage"
    [[ -n $SHIM ]] && echo "export PATH=$stage/bin:\$PATH"
    if [[ -n $GPU_LOCK ]]; then
      echo "mkdir -p $(dirname "$GPU_LOCK"); exec 9>>$GPU_LOCK"
      echo "flock -n 9 || { echo \"waiting for the GPU lock $GPU_LOCK (another run holds it; never break it) ...\"; flock 9; }; echo \"GPU lock held\""
    fi
    printf 'env %s bash %q scot %q' "$ENVV" "$AL" "$rid"; printf ' %q' "${ARGS[@]}"; echo
    echo 'exit $?'
  } > "$stage/launch.sh"
  tmux_run "$rid" "bash $stage/launch.sh; echo launcher_exit=\$?"
  echo "started: tmux window $rid (session $SESSION); on the compute host: tmux attach -t scot. stop: $0 stop $rid"
  for i in $(seq 1 3600); do   # the GPU lock may be held by another run: wait for the container (or the end)
    container_up "$rid" && break; grep -q '^EXIT=' "$RUNS_DIR/$rid/run.log" 2>/dev/null && break
    [[ -z $(win_id "$rid") ]] && break
    [[ -d $RUNS_DIR/$rid && ! -f $RUNS_DIR/$rid/replay_of.txt ]] && cp "$stage/replay_of.txt" "$RUNS_DIR/$rid/replay_of.txt"
    (( i % 30 == 0 )) && echo "  ... waiting for the container (GPU lock / bring-up), $((i*2)) s"
    sleep 2
  done
  [[ -d $RUNS_DIR/$rid ]] && cp "$stage/replay_of.txt" "$RUNS_DIR/$rid/replay_of.txt"
  container_up "$rid" || { echo "container $rid did not start; see $RUNS_DIR/$rid/run.log"; tail -5 "$RUNS_DIR/$rid/run.log" 2>/dev/null; exit 1; }
  if [[ $RENDER == gpu ]]; then
    docker exec -d -e GZ_GUI=$GZ_GUI -e RVIZ=$RVIZ "$rid" bash "/runs/_stage/$rid/dbg_inside.sh" windows "/runs/_stage/$rid"
    echo "windows are started inside the container once Gazebo is up (about 30-60 s)."
  else
    echo "RENDER=cpu: no windows."
  fi
  trap 'echo; echo "interrupted: the run keeps going in tmux window $rid; stop with: $0 stop $rid"; exit 130' INT
  while container_up "$rid"; do sleep 3; done
  trap - INT
  sleep 2
  ex=$(grep -o '^EXIT=[0-9]*' "$RUNS_DIR/$rid/run.log" 2>/dev/null | tail -1)
  echo "== $rid ended (${ex:-EXIT unknown}); source run: $rd"; headline "$rid"
  [[ " ${ARGS[*]} " == *" --no-process "* ]] && echo "  (the batch run used --no-process: no planning_metrics.json here; the source run's metrics are in $rd/data/*/*/run_*/ if processed)"
  [[ $VIDEOS == true ]] && echo "  videos: $VIDEOS_ROOT/$rid/{overview,robot}.mp4"
  mkdir -p "$RUNS_DIR/$rid/debug"; cp -a "$stage"/. "$RUNS_DIR/$rid/debug/" 2>/dev/null; rm -rf "$stage"
  if [[ $KEEP_WINDOW == false && $ex == EXIT=0 ]]; then kill_win "$rid"; fi
  exit 0
fi

# ---------------------------------------------------------------- run
fe_args() {
  FE=(--frontend "$FRONTEND" --export-level det)
  if [[ $FRONTEND != gt ]]; then FE+=(--v11-arg "appearance_backbone:=$BACKBONE" --v11-arg "legacy_velmeas:=$VELMEAS" "${PIPE_ARGS[@]}"); fi
}
print_block() {  # id seed scenesrc map dur
  cat <<EOF
================ scot_debug ================
run id      : $1
scene       : $3   (map $4, duration $5 s)
seed        : $2   mode $SCENE_MODE  $([[ $SCENE_MODE == study ]] && echo "cell $CELL  skins $STUDY_SKINS" || echo "variant $VARIANT")$([[ $SCENE_MODE == gen ]] && echo "  peds $PEDS  gen-map $GEN_MAP  interaction $GEN_INTERACTION  density $GEN_DENSITY  skins $SKIN_MODE")
front end   : pipeline ${PIPELINE:-custom}$([[ ${PIPELINE:-} == segfirst ]] && echo " confirm $CONFIRM_M-of-$CONFIRM_N viz $SEG_VIZ")  $FRONTEND  backbone $BACKBONE  velmeas $VELMEAS
run         : vref $VREF  lighting $LIGHTING  start-mode $START_MODE  ref-path $REF_PATH  videos $VIDEOS
display     : $DISPLAY_HOST  gzclient $GZ_GUI  rviz $RVIZ  render $RENDER
run dir     : $RUNS_DIR/$1
trees       : SF=$SF  OVERLAY=$OVERLAY  OVERLAY_V11=$OVERLAY_V11
watch       : the Gazebo + RViz windows on $DISPLAY_HOST; log: tmux window '$1' (on the compute host: tmux attach -t scot)
stop        : $0 stop $1
============================================
EOF
}

SEEDS=(); for ((r=0; r<REPEATS; r++)); do SEEDS+=($((SEED + r))); done
[[ $DRY == 1 ]] || { [[ -x $ARENA_LAUNCH || -f $ARENA_LAUNCH ]] || die "no $ARENA_LAUNCH"; }
if [[ $DRY == 0 && $RENDER == gpu && ($GZ_GUI == true || $RVIZ == true) ]]; then
  [[ -S /tmp/.X11-unix/X${DISPLAY_HOST#:} ]] || die "no X socket for $DISPLAY_HOST: nobody is logged in on omen's screen (or set --display-host to your remote desktop's display)"
fi
if [[ $DRY == 0 ]]; then   # GPU busy check: other agents' containers
  others=$(docker ps --format '{{.Names}}' | grep -v -E '^(dbg|replay)-' || true)
  [[ -z $others ]] || echo "WARNING: other containers are running (GPU / ports may be shared): $(echo $others | tr '\n' ' ')" >&2
fi

for S in "${SEEDS[@]}"; do
  if [[ $SCENE_MODE == pilot ]]; then
    RID=dbg-${VARIANT}s${S}-${PIPELINE:-custom}-$(date +%Y%m%d-%H%M%S)
    row=$(scene_lookup "$VARIANT" "$S") || die "pilot scene $VARIANT seed $S not in the manifest (seeds of $VARIANT: ${row:-see ./scot_debug.sh list})"
    IFS=$'\t' read -r sfile smap sn sdur sskin sval <<< "$row"
    SCENE_IN=/scripts/scenes/pilot_v1/$sfile; MAP=$smap; FLOORZ=0.0; DUR=$sdur
    [[ $sval == yes ]] || echo "WARNING: manifest says scene $VARIANT s$S is not valid ($sval)" >&2
  elif [[ $SCENE_MODE == study ]]; then
    RID=dbg-${CELL}s${S}-${PIPELINE:-custom}-$(date +%Y%m%d-%H%M%S)
    row=$(study_lookup "$CELL" "$S") || die "study scene $CELL seed $S not in the manifest (seeds of $CELL / cells: ${row:-see ./scot_debug.sh list})"
    IFS=$'\t' read -r sfile smap sn sdur sdens sint <<< "$row"
    STUDY_SRC=$SCRIPTS/scenes/study_v1/$sfile
    [[ -f $STUDY_SRC ]] || die "no scene file $STUDY_SRC"
    SCENE_IN=/runs/_stage/$RID/scene.yaml; MAP=$smap; FLOORZ=0.0; DUR=$sdur
    echo "study scene: $CELL seed $S  $sint  $sn persons  density $sdens  map $smap" >&2
  else
    RID=dbg-g${GEN_MAP}s${S}$([[ $PEDS -gt 0 ]] && echo "-p$PEDS")-${PIPELINE:-custom}-$(date +%Y%m%d-%H%M%S)
    SCENE_IN=/runs/$RID-gen/scene.yaml; MAP="(from generator)"; FLOORZ=0.0; DUR=${DURATION}
  fi
  fe_args
  stage=$STAGE_ROOT/$RID
  GEN_CMD="/opt/arena_venv/bin/python3 /runs/_stage/$RID/scot_debug_gen.py --sf $SF --out /runs/$RID-gen --map $GEN_MAP --interaction $GEN_INTERACTION --density $GEN_DENSITY --peds $PEDS --seed $S --skin-mode $SKIN_MODE --retries $GEN_RETRIES --timeout $GEN_TIMEOUT"
  build_args() {
    [[ $DURATION == auto ]] || DUR=$DURATION
    ARGS=(--scene "$SCENE_IN" --map "$MAP" --floor-z "$FLOORZ" --duration "$DUR" --seed "$S" --start-mode "$START_MODE" "${FE[@]}" --ref-path "$REF_PATH" --vref "$VREF" --lighting "$LIGHTING")
    [[ $VIDEOS == true ]] && ARGS+=(--videos)
    # shellcheck disable=SC2206
    [[ -n $EXTRA_ARGS ]] && ARGS+=($EXTRA_ARGS)
    true
  }
  if [[ $DRY == 1 ]]; then
    [[ $SCENE_MODE == gen ]] && { MAP="<map-from-generator>"; DUR=${DURATION/auto/<scene-duration>}; }
    build_args
    print_block "$RID" "$S" "$SCENE_IN" "$MAP" "$DUR"
    if [[ $SCENE_MODE == gen ]]; then
      echo "step 1 (scene generation, foreground, no X):"
      echo "  $(run_env) SF_MODE=ro FG=1 bash $ARENA_LAUNCH job $RID-gen '$GEN_CMD'"
      echo "  (then the map/duration are read from $RUNS_DIR/$RID-gen/gen_report.json)"
    fi
    [[ $SCENE_MODE == study ]] && echo "step 1 (study scene staged, skins $STUDY_SKINS): $STUDY_SRC -> $stage/scene.yaml$([[ $STUDY_SKINS == hc ]] && echo "   (sed: arena_actor1 -> arena_scot_actor1hc, arena_actor2 -> arena_scot_hunav_worker_man; the scene set is not edited)")"
    echo "step 2 (closed loop, tmux window $RID):"
    echo "  mkdir -p $stage; cp <debug dir>/{scot_debug.rviz,scot_debug_viz.py,dbg_inside.sh,scot_debug_gen.py} $stage/"
    echo "  $(run_env) bash $ARENA_LAUNCH scot $RID ${ARGS[*]}"
    echo "step 3 (windows, once the container is up):"
    echo "  docker exec -d -e GZ_GUI=$GZ_GUI -e RVIZ=$RVIZ $RID bash /runs/_stage/$RID/dbg_inside.sh windows /runs/_stage/$RID"
    echo "(dry run: nothing started)"; echo
    continue
  fi
  mkdir -p "$RUNS_DIR" /data/scot_debug 2>/dev/null || die "cannot create $RUNS_DIR"
  stage_files "$stage"
  [[ $SCENE_MODE == study ]] && study_stage_scene "$STUDY_SRC" "$stage/scene.yaml"
  if [[ $SCENE_MODE == gen ]]; then
    echo "== generating scene ($GEN_MAP, interaction $GEN_INTERACTION, peds $PEDS, seed $S) ..."
    env $(run_env) SF_MODE=ro FG=1 bash "$ARENA_LAUNCH" job "$RID-gen" "$GEN_CMD" 2>&1 | grep -E 'GEN_|build |failed|Error|error|Traceback' || true
    rep=$RUNS_DIR/$RID-gen/gen_report.json
    [[ -f $rep && -f $RUNS_DIR/$RID-gen/scene.yaml ]] || die "scene generation failed, see $RUNS_DIR/$RID-gen/run.log"
    read -r MAP FLOORZ DUR <<< "$(python3 -c "import json;r=json.load(open('$rep'));print(r['map'],r['floor_z'],r['duration_s'])")"
    python3 -c "import json;r=json.load(open('$rep'));print('generated: %d persons (requested %s), skins %s' % (r['n_persons'], r['requested_peds'] or 'n/a', [p['skin'] for p in r['persons']]));print('validity:', 'valid' if r['valid'] else 'INVALID / %s -- the run starts anyway, interpret with care' % r['validity_reason'])"
  fi
  build_args
  print_block "$RID" "$S" "$SCENE_IN" "$MAP" "$DUR"
  env $(run_env) bash "$ARENA_LAUNCH" scot "$RID" "${ARGS[@]}" || die "arena_launch.sh failed (run dir exists? see message above)"
  # wait for the container, then open the windows inside it
  for i in $(seq 1 120); do container_up "$RID" && break; grep -q '^EXIT=' "$RUNS_DIR/$RID/run.log" 2>/dev/null && break; sleep 2; done
  container_up "$RID" || { echo "container $RID did not start; see $RUNS_DIR/$RID/run.log"; tail -5 "$RUNS_DIR/$RID/run.log" 2>/dev/null; continue; }
  if [[ $RENDER == gpu ]]; then
    docker exec -d -e GZ_GUI=$GZ_GUI -e RVIZ=$RVIZ "$RID" bash "/runs/_stage/$RID/dbg_inside.sh" windows "/runs/_stage/$RID"
    echo "windows are started inside the container once Gazebo is up (about 30-60 s)."
  else
    echo "RENDER=cpu: no windows (use replay afterwards)."
  fi
  trap 'echo; echo "interrupted: the run keeps going in tmux window $RID; stop with: $0 stop $RID"; exit 130' INT
  while container_up "$RID"; do sleep 3; done
  trap - INT
  sleep 2
  ex=$(grep -o '^EXIT=[0-9]*' "$RUNS_DIR/$RID/run.log" 2>/dev/null | tail -1)
  echo "== $RID ended (${ex:-EXIT unknown})"; headline "$RID"
  mkdir -p "$RUNS_DIR/$RID/debug"; cp -a "$stage"/. "$RUNS_DIR/$RID/debug/" 2>/dev/null; rm -rf "$stage"
  echo "replay the bag: $0 bag-replay $RID"
  if [[ $KEEP_WINDOW == false && $ex == EXIT=0 ]]; then kill_win "$RID"; fi
done
