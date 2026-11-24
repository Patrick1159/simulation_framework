#!/usr/bin/env bash
# bf_replay_list.sh <list|run_dir> [run_dir ...]   -- HOST driver (omen). Replays run dirs SEQUENTIALLY, one scot:noetic container each.
# A list file has one run dir per line (host paths, e.g. ~/SCOT/runs/<q-run>/data/<scene>/scot_v2/run_11/); '#' comments ok.
# Run it inside tmux (window bf-replay-<date>); per run dir it writes baselines/cmd.txt (command, git rev, git status) and
# baselines/run.log ending in EXIT=<rc> (never reuses an existing baselines/ dir: such runs are skipped with a message).
# env: WS_HOST (workspace worktree, default ~/SCOT/bf_ws)  IMAGE (scot:noetic)  BF_* (see bf_replay.sh)  DRIVER_LOG
set -uo pipefail
WS_HOST=${WS_HOST:-$HOME/SCOT/bf_ws}
IMAGE=${IMAGE:-scot:noetic}
RUNS_ROOT=$HOME/SCOT/runs
SCRIPT=/ws/harness/arena/scot/analysis/baseline_failrate/bf_replay.sh
dirs=()
for a in "$@"; do
  if [ -d "$a" ]; then dirs+=("${a%/}"); else
    while IFS= read -r l; do l=${l%%#*}; l=$(echo $l); [ -n "$l" ] && dirs+=("${l%/}"); done < "$a"
  fi
done
log() { echo "[bf-list $(date +%H:%M:%S)] $*" | tee -a "${DRIVER_LOG:-/dev/null}"; }
log "start: ${#dirs[@]} run dirs, ws $WS_HOST ($(git -C "$WS_HOST" rev-parse --short HEAD))"
ok=0; bad=0
for d in "${dirs[@]}"; do
  d=$(readlink -f "$d"); B=$d/baselines
  [ -f "$d/raw.bag" ] || { log "SKIP no raw.bag $d"; bad=$((bad+1)); continue; }
  if [ -e "$B" ]; then log "SKIP $B exists (never reuse)"; bad=$((bad+1)); continue; fi
  mkdir -p "$B"
  rel=/runs/${d#$RUNS_ROOT/}
  ENVS=""; for v in BF_PASSES BF_RATE BF_RATE_DODT BF_RATE_FAPP BF_DEPTH_SRC; do [ -n "${!v:-}" ] && ENVS="$ENVS -e $v=${!v}"; done
  CMD="docker run --rm --init --name bf-replay-$$ $ENVS -v $WS_HOST:/ws -v $RUNS_ROOT:/runs $IMAGE bash $SCRIPT $rel"
  { echo "$CMD"; git -C "$WS_HOST" rev-parse HEAD; git -C "$WS_HOST" status --porcelain; echo "host $(hostname) $(date -Is)"; } > "$B/cmd.txt"
  log "run $d"
  bash -o pipefail -c "$CMD 2>&1 | tee $B/run.log"; rc=${PIPESTATUS[0]}
  echo "EXIT=$rc" | tee -a "$B/run.log"
  # a result is only "ok" if the csvs exist; check the metrics with bf_validate.py, not EXIT
  if [ "$rc" = 0 ] && ls "$B"/*_native.csv >/dev/null 2>&1; then ok=$((ok+1)); else bad=$((bad+1)); fi
  log "done $d EXIT=$rc"
done
log "finished ok=$ok bad=$bad"
