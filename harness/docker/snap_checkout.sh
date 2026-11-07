#!/usr/bin/env bash
# Remote side of scot_snap.sh: put ~/SCOT/simulation_framework (+ submodule src/DOA) at a snapshot commit.
#   snap_checkout.sh <sf-sha> [--adopt]
#   snap_checkout.sh --snap-here ["message"]   # one-time: snapshot the HOST's own dirty tree (DOA + SF) as
#       refs/snap/host-<ts>, move HEAD/index there (no file rewritten); the laptop then fetches the refs.
# Normal mode: refuses if the worktree (or DOA) has local changes; then detached checkout of <sf-sha>
#   and of the DOA gitlink recorded in it. Build outputs (build/, devel/, logs/) are git-ignored and untouched.
# --adopt (one-time, from a tar-synced dirty tree): verifies that the current files equal the snapshot
#   (no diff, no extra untracked files), then only moves HEAD and the index — no file is rewritten.
set -euo pipefail
export GIT_AUTHOR_NAME="${GIT_AUTHOR_NAME:-scot-snap}" GIT_AUTHOR_EMAIL="${GIT_AUTHOR_EMAIL:-scot-snap@localhost}" GIT_COMMITTER_NAME="${GIT_COMMITTER_NAME:-scot-snap}" GIT_COMMITTER_EMAIL="${GIT_COMMITTER_EMAIL:-scot-snap@localhost}"  # no global git config needed
SF=$HOME/SCOT/simulation_framework; D=$SF/src/DOA
if [ "${1:-}" = "--snap-here" ]; then
  MSG=${2:-host snapshot}; TS=$(date -u +%Y%m%dT%H%M%SZ); REF=refs/snap/host-$TS
  snap() { local repo=$1 idx; idx=$(mktemp); rm -f "$idx"
    GIT_INDEX_FILE=$idx git -C "$repo" read-tree HEAD; GIT_INDEX_FILE=$idx git -C "$repo" add -A .
    [ $# -eq 3 ] && GIT_INDEX_FILE=$idx git -C "$repo" update-index --add --cacheinfo 160000,"$3","$2"
    local tree; tree=$(GIT_INDEX_FILE=$idx git -C "$repo" write-tree); rm -f "$idx"
    git -C "$repo" commit-tree "$tree" -p HEAD -m "$MSG [snap_checkout --snap-here $TS]"; }
  DSHA=$(snap "$D"); git -C "$D" update-ref "$REF" "$DSHA"
  SSHA=$(snap "$SF" src/DOA "$DSHA"); git -C "$SF" update-ref "$REF" "$SSHA"
  git -C "$D" update-ref --no-deref HEAD "$DSHA"; git -C "$D" reset -q --mixed "$DSHA"
  git -C "$SF" update-ref --no-deref HEAD "$SSHA"; git -C "$SF" reset -q --mixed "$SSHA"
  echo "SNAP-HERE $SSHA $DSHA $REF"
  echo "HOST AT sf=$(git -C "$SF" rev-parse --short HEAD) doa=$(git -C "$D" rev-parse --short HEAD) clean=$([ -z "$(git -C "$SF" status --porcelain)$(git -C "$D" status --porcelain)" ] && echo yes || echo NO)"
  exit 0
fi
SHA=$1; MODE=${2:-}
cd "$SF"
git cat-file -e "$SHA^{commit}" || { echo "snapshot $SHA not in $SF (push failed?)" >&2; exit 1; }
DSHA=$(git ls-tree "$SHA" src/DOA | awk '{print $3}')
git -C "$D" cat-file -e "$DSHA^{commit}" || { echo "DOA snapshot $DSHA missing in submodule repo" >&2; exit 1; }
if [ "$MODE" = "--adopt" ]; then
  # compare working files with the snapshot trees (tracked + untracked, ignored excluded)
  dd=$(git -C "$D" -c core.quotepath=off diff --stat "$DSHA" -- . ; git -C "$D" ls-files --others --exclude-standard | while read -r f; do git -C "$D" cat-file -e "$DSHA:$f" 2>/dev/null || echo "extra-untracked DOA:$f"; done)
  sd=$(git -c core.quotepath=off diff --stat --ignore-submodules=all "$SHA" -- . ; git ls-files --others --exclude-standard | while read -r f; do git cat-file -e "$SHA:$f" 2>/dev/null || echo "extra-untracked SF:$f"; done)
  if [ -n "$dd$sd" ]; then echo "ADOPT REFUSED: host files differ from the snapshot:"; echo "$dd"; echo "$sd"; exit 1; fi
  git -C "$D" update-ref --no-deref HEAD "$DSHA" && git -C "$D" reset -q --mixed "$DSHA"
  git update-ref --no-deref HEAD "$SHA" && git reset -q --mixed "$SHA"
else
  if [ -n "$(git status --porcelain --ignore-submodules=all)" ] || [ -n "$(git -C "$D" status --porcelain)" ]; then
    echo "REFUSED: host worktree has local changes (commit them via a laptop snapshot, or inspect):"; git status --short | head; git -C "$D" status --short | head; exit 1
  fi
  git checkout -q --detach "$SHA"
  git -C "$D" checkout -q --detach "$DSHA"
fi
echo "HOST AT sf=$(git rev-parse --short HEAD) doa=$(git -C "$D" rev-parse --short HEAD) clean=$([ -z "$(git status --porcelain)$(git -C "$D" status --porcelain)" ] && echo yes || echo NO)"
