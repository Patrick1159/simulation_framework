#!/usr/bin/env bash
# Clone the third-party repos nested in src/ at the commits recorded in third_party_state/README.md,
# then apply the recorded local patches. Usage: fetch_third_party.sh <simulation_framework dir>
set -euo pipefail
WS=${1:?usage: $0 <simulation_framework dir>}
G="git -c http.proxy= -c https.proxy="
grep '^| src/' "$WS/third_party_state/README.md" | while IFS='|' read -r _ path url commit _; do
  path=$(echo $path); url=$(echo $url); commit=$(echo $commit); name=$(basename "$path")
  dst="$WS/$path"
  if [ ! -d "$dst/.git" ]; then $G clone -q "$url" "$dst"; fi
  (cd "$dst" && $G fetch -q origin "$commit" 2>/dev/null || true; git checkout -q "$commit")
  p="$WS/third_party_state/$name.patch"
  if [ -s "$p" ]; then (cd "$dst" && git apply --whitespace=nowarn "$p"); fi
  echo "$path @ ${commit:0:9} $( [ -s "$p" ] && echo '+patch' )"
done
