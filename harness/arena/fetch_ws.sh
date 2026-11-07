#!/usr/bin/env bash
# In container (cwd /ws): vcs import the filtered Arena repos (retry up to 5x) and list rosdep apt commands.
set -u
cd /ws
mkdir -p src
for i in 1 2 3 4 5; do
  vcs import --recursive src < /scripts/arena.repos && break
  echo "vcs import failed (attempt $i), retrying..."; sleep 10
done
vcs export --exact src > /ws/arena_pinned.repos 2>/dev/null
echo "--- pinned commits"; cat /ws/arena_pinned.repos | grep -E "^  [a-z]|version"
echo "--- rosdep (simulate)"
rosdep install --from-paths src --ignore-src -r -y --simulate 2>&1 | tee /ws/rosdep_simulate.txt | tail -60
