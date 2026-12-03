#!/usr/bin/env bash
# Host side of scot_snap.sh: put one git tree at a snapshot commit. scot_snap.sh pipes this file over ssh (`bash -s -- ...`).
#   snap_checkout.sh --tree <path> <sha> [--adopt]
#   snap_checkout.sh --snap-here <path> ["message"]   # one-time: snapshot the HOST's own dirty tree as refs/snap/host-<ts>,
#                                                     # move HEAD/index there (no file rewritten); the laptop then fetches the ref.
# Normal mode: refuses if the worktree has local changes (ignored files such as build/ devel/ are untouched), else detached checkout.
# --adopt: verifies that the current files equal the snapshot (no diff, no extra untracked files), then only moves HEAD and the index.
set -euo pipefail
export GIT_AUTHOR_NAME="${GIT_AUTHOR_NAME:-scot-snap}" GIT_AUTHOR_EMAIL="${GIT_AUTHOR_EMAIL:-scot-snap@localhost}" GIT_COMMITTER_NAME="${GIT_COMMITTER_NAME:-scot-snap}" GIT_COMMITTER_EMAIL="${GIT_COMMITTER_EMAIL:-scot-snap@localhost}"
if [ "${1:-}" = "--snap-here" ]; then
  T=$2; MSG=${3:-host snapshot}; TS=$(date -u +%Y%m%dT%H%M%SZ); REF=refs/snap/host-$TS
  idx=$(mktemp); rm -f "$idx"
  GIT_INDEX_FILE=$idx git -C "$T" read-tree HEAD; GIT_INDEX_FILE=$idx git -C "$T" add -A .
  tree=$(GIT_INDEX_FILE=$idx git -C "$T" write-tree); rm -f "$idx"
  S=$(git -C "$T" commit-tree "$tree" -p HEAD -m "$MSG [snap_checkout --snap-here $TS]")
  git -C "$T" update-ref "$REF" "$S"; git -C "$T" update-ref --no-deref HEAD "$S"; git -C "$T" reset -q --mixed "$S"
  echo "SNAP-HERE $S $REF"; exit 0
fi
[ "${1:-}" = "--tree" ] || { echo "usage: --tree <path> <sha> [--adopt] | --snap-here <path> [msg]" >&2; exit 2; }
T=$2; SHA=$3; MODE=${4:-}
cd "$T"
git cat-file -e "$SHA^{commit}" || { echo "snapshot $SHA not in $T (push failed?)" >&2; exit 1; }
if [ "$MODE" = "--adopt" ]; then
  d=$(git -c core.quotepath=off diff --stat "$SHA" -- . ; git ls-files --others --exclude-standard | while read -r f; do git cat-file -e "$SHA:$f" 2>/dev/null || echo "extra-untracked $f"; done)
  if [ -n "$d" ]; then echo "ADOPT REFUSED in $T: files differ from the snapshot:"; echo "$d"; exit 1; fi
  git update-ref --no-deref HEAD "$SHA" && git reset -q --mixed "$SHA"
else
  if [ -n "$(git status --porcelain)" ]; then echo "REFUSED: $T has local changes (commit them via a laptop snapshot, or inspect):"; git status --short | head; exit 1; fi
  git checkout -q --detach "$SHA"
fi
echo "HOST $T AT $(git rev-parse --short HEAD) clean=$([ -z "$(git status --porcelain)" ] && echo yes || echo NO)"
