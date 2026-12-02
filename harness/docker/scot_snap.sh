#!/usr/bin/env bash
# Snapshot sync (laptop -> compute machine), replaces tar+scp of `git status` files.
#
#   scot_snap.sh [-m "message"] [--host omen] [--no-checkout] [--adopt]
#
# 1. Snapshots the CURRENT working trees (tracked + untracked, .gitignore respected) of
#      DOA   = SCOT_re/code/DOA
#      SF    = SCOT_re/code/simulation_framework   (gitlink src/DOA -> the DOA snapshot)
#    as commits with parent HEAD, WITHOUT touching branches, the index or the files
#    (temporary index + commit-tree). Refs: refs/snap/<UTC-timestamp> in both repos.
# 2. Pushes the refs to the host only (never to GitHub; user decision 2026-11-06).
# 3. Unless --no-checkout: on the host, checks out the SF snapshot detached and the DOA
#    submodule at its gitlink (remote helper ~/SCOT/docker/snap_checkout.sh).
#    The host worktree must be clean; --adopt is the one-time switch from a tar-synced dirty tree
#    (verifies that its content equals the snapshot, then only moves HEAD/index).
# Prints:  SNAP <sf-sha> <doa-sha> <ref>   — the SF sha is what arena_launch.sh records in cmd.txt.
set -euo pipefail
export GIT_AUTHOR_NAME="${GIT_AUTHOR_NAME:-scot-snap}" GIT_AUTHOR_EMAIL="${GIT_AUTHOR_EMAIL:-scot-snap@localhost}" GIT_COMMITTER_NAME="${GIT_COMMITTER_NAME:-scot-snap}" GIT_COMMITTER_EMAIL="${GIT_COMMITTER_EMAIL:-scot-snap@localhost}"  # no global git config needed
ROOT=/home/tina-pat/SCOT_re/code; DOA=$ROOT/DOA; SF=$ROOT/simulation_framework
HOST=omen; MSG="snapshot"; CHECKOUT=1; ADOPT=""
while [ $# -gt 0 ]; do case $1 in
  -m) MSG=$2; shift 2;; --host) HOST=$2; shift 2;; --no-checkout) CHECKOUT=0; shift;; --adopt) ADOPT=--adopt; shift;;
  *) echo "unknown arg $1" >&2; exit 2;; esac; done
case $HOST in
  omen) SSHT=patrick@100.72.37.110; KEY=$HOME/.ssh/omen; RSF=/home/patrick/SCOT/simulation_framework;;
  *) echo "unknown host $HOST (add it here)" >&2; exit 2;;
esac
RDOA=$RSF/.git/modules/src/DOA
export GIT_SSH_COMMAND="ssh -i $KEY -o IdentitiesOnly=yes -o ConnectTimeout=20"
TS=$(date -u +%Y%m%dT%H%M%SZ); REF=refs/snap/$TS

snap() {  # snap <repo> [gitlink-path gitlink-sha] -> prints commit sha
  local repo=$1 idx; idx=$(mktemp); rm -f "$idx"
  GIT_INDEX_FILE=$idx git -C "$repo" read-tree HEAD
  GIT_INDEX_FILE=$idx git -C "$repo" add -A .
  if [ $# -eq 3 ]; then GIT_INDEX_FILE=$idx git -C "$repo" update-index --add --cacheinfo 160000,"$3","$2"; fi
  local tree; tree=$(GIT_INDEX_FILE=$idx git -C "$repo" write-tree); rm -f "$idx"
  git -C "$repo" commit-tree "$tree" -p HEAD -m "$MSG [scot_snap $TS]"
}
DSHA=$(snap "$DOA"); git -C "$DOA" update-ref "$REF" "$DSHA"
SSHA=$(snap "$SF" src/DOA "$DSHA"); git -C "$SF" update-ref "$REF" "$SSHA"
git -c http.proxy= -c https.proxy= -C "$DOA" push -q "ssh://$SSHT$RDOA" "$REF:$REF"
git -c http.proxy= -c https.proxy= -C "$SF" push -q "ssh://$SSHT$RSF" "$REF:$REF"
echo "SNAP $SSHA $DSHA $REF"
if [ "$CHECKOUT" = 1 ]; then
  ssh -i "$KEY" -o IdentitiesOnly=yes "$SSHT" "bash ~/SCOT/docker/snap_checkout.sh $SSHA $ADOPT"
fi
