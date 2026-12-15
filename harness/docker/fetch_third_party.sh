#!/usr/bin/env bash
# Clone the third-party repos nested in src/ at the commits recorded in third_party_state/README.md,
# then apply the recorded local patches. Usage: fetch_third_party.sh <simulation_framework dir>
# A second run ends in the same state: patches that are applied are taken out before the checkout and applied again after it.
# Refuses a directory whose tracked files have other changes (edited by hand, or patched with other patch files): delete it and run again.
set -euo pipefail
WS=${1:?usage: $0 <simulation_framework dir>}
G="git -c http.proxy= -c https.proxy="
rows=$(grep '^| src/' "$WS/third_party_state/README.md") || { echo "no '| src/...' row in $WS/third_party_state/README.md" >&2; exit 2; }
while IFS='|' read -r _ path url commit _; do
  path=$(echo $path); url=$(echo $url); commit=$(echo $commit); name=$(basename "$path")
  dst="$WS/$path"
  if [ ! -d "$dst/.git" ]; then $G clone -q "$url" "$dst" || { echo "$path: cannot clone $url" >&2; exit 2; }; fi
  git -C "$dst" cat-file -e "$commit^{commit}" 2>/dev/null || $G -C "$dst" fetch -q origin "$commit" || { echo "$path: cannot fetch commit $commit from $url" >&2; exit 2; }
  p="$WS/third_party_state/$name.patch"; p2="$WS/third_party_state/${name}_params.patch"
  undone=()
  for q in "$p2" "$p"; do   # a directory fetched before: undo the recorded patches, last applied first
    if [ -s "$q" ] && git -C "$dst" apply --reverse --check "$q" 2>/dev/null; then git -C "$dst" apply --reverse --whitespace=nowarn "$q"; undone=("$q" ${undone[@]+"${undone[@]}"}); fi
  done
  restore() { for q in ${undone[@]+"${undone[@]}"}; do git -C "$dst" apply --whitespace=nowarn "$q"; done; }   # leave the directory as it was
  changed=$(git -C "$dst" status --porcelain --untracked-files=no)
  if [ -n "$changed" ]; then
    restore; echo "$path has changes that are not the recorded patches: delete the directory and run again" >&2; exit 2
  fi
  git -C "$dst" checkout -q "$commit" || { restore; echo "$path: cannot check out $commit" >&2; exit 2; }
  # $name.patch, then for onboard_detector the second patch onboard_detector_params.patch (DODT's hard-coded numbers as parameters, list in
  # third_party_state/README.md; defaults = the hard-coded values). The FAPP_*.patch files are applied by src/bf_baselines at configure time.
  for q in "$p" "$p2"; do
    if [ -s "$q" ]; then git -C "$dst" apply --whitespace=nowarn "$q" || { echo "$path: $(basename "$q") does not apply to $commit; delete the directory and run again" >&2; exit 2; }; fi
  done
  echo "$path @ ${commit:0:9} $( [ -s "$p" ] && echo '+patch' ) $( [ -s "$p2" ] && echo '+params patch' )"
done <<< "$rows"
