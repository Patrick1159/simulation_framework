#!/usr/bin/env bash
# install_tg_patch.sh: idempotent install of patches/arena_tg_event_start.patch into the Arena task generator (event-driven start-up instead of the fixed
# rospy.sleep(10) / rospy.sleep(5) of task_generator_node.py, only with the environment variable SCOT_TG_EVENT_START=1; unset = unchanged behaviour, so the
# patched file is harmless for every other user of the shared Arena ws bind mount).
#   inside the scot-arena container: ARENA_ROSNAV=/ws/src/arena/arena-rosnav (default), patch in $SCRIPTS (default /scripts)/patches
#   on the host (apply once, while `docker ps` is empty):  ARENA_ROSNAV=~/SCOT/arena/ws/src/arena/arena-rosnav SCRIPTS=<tree>/harness/arena bash install_tg_patch.sh
# The patched file is written next to the original and moved over it (atomic: a node that starts at the same moment reads the old or the new file, never half).
# Exit 0 = patched (now or before); exit 1 = could not patch (the file differs from the pinned Arena commit 5de9d380): the harness then runs with the fixed sleeps.
set -u
ROOT=${ARENA_ROSNAV:-/ws/src/arena/arena-rosnav}; SD=${SCRIPTS:-/scripts}
F=$ROOT/task_generator/task_generator/task_generator_node.py; P=$SD/patches/arena_tg_event_start.patch
[ -f "$F" ] || { echo "install_tg_patch: $F missing" >&2; exit 1; }
grep -q SCOT_TG_EVENT_START "$F" && { echo "install_tg_patch: already patched"; exit 0; }
[ -f "$P" ] || { echo "install_tg_patch: $P missing" >&2; exit 1; }
T=$F.scot_tmp.$$
patch -s -o "$T" "$F" < "$P" || { rm -f "$T"; echo "install_tg_patch: patch does not apply to $F" >&2; exit 1; }
python3 -c "import ast,sys; ast.parse(open(sys.argv[1]).read())" "$T" || { rm -f "$T"; echo "install_tg_patch: patched file does not parse" >&2; exit 1; }
chmod --reference="$F" "$T"; mv -f "$T" "$F" && echo "install_tg_patch: patched $F"
