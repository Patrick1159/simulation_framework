#!/usr/bin/env bash
# fetch_trees.sh: check out the two DOA trees of harness/trees.lock (v2 umap at src/DOA, the paper's SCOT front end at $SCOT_FE, default
# $SF/scot_frontend) at their recorded commits, then the third-party repos (harness/docker/fetch_third_party.sh). Idempotent.
#   fetch_trees.sh            uses harness/scot.env (or SCOT_ENV) for SF and SCOT_FE; without it SF = this repository
set -euo pipefail
H=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
CFG=${SCOT_ENV:-$H/scot.env}; if [ -f "$CFG" ]; then . "$CFG"; fi
SF=${SF:-$(dirname "$H")}; SCOT_FE=${SCOT_FE:-$SF/scot_frontend}
grep -v '^#' "$H/trees.lock" | while read -r name url commit path _; do
  [ -z "$name" ] && continue
  dst=$SF/$path; [ "$name" = scot_fe ] && dst=$SCOT_FE
  if [ ! -e "$dst/.git" ]; then
    if [ "$path" = src/DOA ] && git -C "$SF" config -f .gitmodules submodule.src/DOA.url >/dev/null 2>&1; then git -C "$SF" submodule update --init src/DOA || true; fi
    [ -e "$dst/.git" ] || { rm -rf "$dst"; git clone -q "$url" "$dst"; }
  fi
  git -C "$dst" cat-file -e "$commit^{commit}" 2>/dev/null || git -C "$dst" fetch -q origin "$commit"
  git -C "$dst" checkout -q --detach "$commit"
  echo "$name: $dst @ $(git -C "$dst" rev-parse --short HEAD)"
done
bash "$H/docker/fetch_third_party.sh" "$SF"
