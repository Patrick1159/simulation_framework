#!/usr/bin/env bash
# Clone the third-party repos nested in src/ at the commits recorded in third_party_state/README.md,
# then apply the recorded local patches. Usage: fetch_third_party.sh <simulation_framework dir>
# A second run ends in the same state: patches that are applied are taken out before the checkout and applied again after it.
set -euo pipefail
WS=${1:?usage: $0 <simulation_framework dir>}
G="git -c http.proxy= -c https.proxy="
grep '^| src/' "$WS/third_party_state/README.md" | while IFS='|' read -r _ path url commit _; do
  path=$(echo $path); url=$(echo $url); commit=$(echo $commit); name=$(basename "$path")
  dst="$WS/$path"
  if [ ! -d "$dst/.git" ]; then $G clone -q "$url" "$dst"; fi
  p="$WS/third_party_state/$name.patch"; p2="$WS/third_party_state/${name}_params.patch"
  for q in "$p2" "$p"; do   # a directory fetched before: undo the recorded patches, last applied first
    if [ -s "$q" ] && git -C "$dst" apply --reverse --check "$q" 2>/dev/null; then git -C "$dst" apply --reverse --whitespace=nowarn "$q"; fi
  done
  (cd "$dst" && $G fetch -q origin "$commit" 2>/dev/null || true; git checkout -q "$commit")
  if [ -s "$p" ]; then (cd "$dst" && git apply --whitespace=nowarn "$p"); fi
  # second patch on top (2026-12-01): onboard_detector_params.patch exposes DODT's hard-coded numbers and the YOLO device as parameters
  # (defaults = the hard-coded values); the paper's DODT / DODT-L runs used it. The FAPP_*.patch files are applied by src/bf_baselines at configure time.
  if [ -s "$p2" ]; then (cd "$dst" && git apply --whitespace=nowarn "$p2"); fi
  echo "$path @ ${commit:0:9} $( [ -s "$p" ] && echo '+patch' ) $( [ -s "$p2" ] && echo '+params patch' )"
done
