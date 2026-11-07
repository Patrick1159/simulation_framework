#!/usr/bin/env bash
# Laptop side: push scot-v2 of simulation_framework + DOA to omen over ssh and check it out there; copy docker/ scripts.
set -euo pipefail
export GIT_SSH_COMMAND="ssh -i $HOME/.ssh/omen -o IdentitiesOnly=yes"
SF=$HOME/SCOT_re/code/simulation_framework
git -C $SF/src/DOA push -q omen-scot scot-v2
git -C $SF push -q omen-scot scot-v2
ssh -i ~/.ssh/omen -o IdentitiesOnly=yes -o BatchMode=yes patrick@100.72.37.110 \
  'cd ~/SCOT/simulation_framework && git checkout -q scot-v2 && git submodule update -q && git -C src/DOA checkout -q scot-v2 && echo "omen: sf $(git log -1 --format=%h) doa $(git -C src/DOA log -1 --format=%h) dirty=$(git status --porcelain | wc -l)"'
scp -q -r -i ~/.ssh/omen -o IdentitiesOnly=yes $HOME/SCOT_re/docker/tests $HOME/SCOT_re/docker/*.sh $HOME/SCOT_re/docker/*.py $HOME/SCOT_re/docker/README.md patrick@100.72.37.110:SCOT/docker/
