#!/usr/bin/env bash
# The container sees this directory as /scripts with a FLAT layout (arena_scot_run.sh uses /scripts/<file>). The files live in
# scot/ and scot/taskA/; this script (re)creates the relative symlinks at the top level (committed to git). Run it after adding a
# file to scot/ or scot/taskA/ and commit the new link. select_planner.sh -> ../docker/ resolves to /docker in the container
# (arena_launch.sh mounts harness/docker there).
set -euo pipefail
cd "$(dirname "$0")"
for f in scot/*; do n=$(basename "$f"); [[ $n == README.md ]] && continue; [[ -e $n && ! -L $n ]] && { echo "real file in the way: $n" >&2; exit 1; }; ln -sfn "$f" "$n"; done
for f in scot/taskA/*; do n=$(basename "$f"); [[ -d $f ]] && continue
  case $n in probe_static_models.*) n=taskA_$n;; esac
  [[ -e $n && ! -L $n ]] && { echo "real file in the way: $n" >&2; exit 1; }; ln -sfn "$f" "$n"; done
ln -sfn ../docker/select_planner.sh select_planner.sh
find . -maxdepth 1 -xtype l | sed 's/^/DANGLING /'
