#!/usr/bin/env bash
# fetch_trees.sh: check out the SCOT tree of harness/trees.lock (line `scot`) at its recorded commit in $SCOT_TREE (harness/scot.env), then the
# third-party repos (harness/docker/fetch_third_party.sh). Idempotent. Refuses a tree with local changes (it would move them away).
#   fetch_trees.sh            uses harness/scot.env (or SCOT_ENV) for SF and SCOT_TREE; without it SF = this repository, SCOT_TREE = $SF/../SCOT
set -euo pipefail
H=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
CFG=${SCOT_ENV:-$H/scot.env}; if [ -f "$CFG" ]; then . "$CFG"; fi
[ -n "${OVERLAY_V11:-}${SCOT_FE:-}" ] && { echo "OVERLAY_V11 / SCOT_FE were removed on 2026-12-03 (one overlay, one SCOT tree): delete them from $CFG and set SCOT_TREE (see harness/scot.env.example)" >&2; exit 2; }
SF=${SF:-$(dirname "$H")}; SCOT_TREE=${SCOT_TREE:-$(dirname "$SF")/SCOT}
grep -v '^#' "$H/trees.lock" | while read -r name url commit _; do
  [ -z "$name" ] && continue
  case $name in scot) dst=$SCOT_TREE;; *) echo "trees.lock: unknown tree '$name'" >&2; exit 2;; esac
  [ "$commit" = PENDING ] && { echo "trees.lock: the commit of '$name' is not pinned yet (PENDING)" >&2; exit 2; }
  [ -e "$dst/.git" ] || { [ -e "$dst" ] && { echo "$dst exists and is not a git tree" >&2; exit 2; }; git clone -q "$url" "$dst"; }
  [ -z "$(git -C "$dst" status --porcelain)" ] || { echo "$dst has local changes: commit or remove them first" >&2; exit 2; }
  git -C "$dst" cat-file -e "$commit^{commit}" 2>/dev/null || git -C "$dst" fetch -q origin "$commit"
  git -C "$dst" checkout -q --detach "$commit"
  echo "$name: $dst @ $(git -C "$dst" rev-parse --short HEAD)"
done
bash "$H/docker/fetch_third_party.sh" "$SF"
