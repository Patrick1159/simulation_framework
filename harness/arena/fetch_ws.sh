#!/usr/bin/env bash
# In container (cwd /ws): vcs import the pinned Arena repos (retry up to 5x), export what was checked out, list rosdep apt commands.
set -u
cd /ws
mkdir -p src
ok=0
for i in 1 2 3 4 5; do
  vcs import --recursive src < /scripts/arena_pinned.repos && { ok=1; break; }
  echo "vcs import failed (attempt $i), retrying..."; sleep 10
done
[ $ok = 1 ] || { echo "vcs import failed 5 times" >&2; exit 1; }
vcs export --exact src > /ws/arena_exported.repos
echo "--- pinned commits"; grep -E "^  [a-z]|version" /ws/arena_exported.repos
echo "--- rosdep (simulate)"
rosdep install --from-paths src --ignore-src -r -y --simulate 2>&1 | tee /ws/rosdep_simulate.txt | tail -60
