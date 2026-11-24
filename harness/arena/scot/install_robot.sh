#!/usr/bin/env bash
# install_robot.sh (inside the scot-arena container): make the harness robot entity `scot_disc` (scot/robots/scot_disc, = /scripts/robots/scot_disc)
# visible to Arena by a symlink in arena-simulation-setup/entities/robots (the pinned Arena checkout itself is never edited otherwise).
# Idempotent and safe for parallel containers: the link is only (re)created when it does not already point at the right place.
set -u
ENT=/ws/src/arena/simulation-setup/entities/robots/scot_disc
SRC=/scripts/robots/scot_disc
[ -f "$SRC/urdf/scot_disc.urdf.xacro" ] || { echo "install_robot: $SRC missing (/scripts not mounted?)" >&2; exit 1; }
[ "$(readlink "$ENT" 2>/dev/null)" = "$SRC" ] || ln -sfn "$SRC" "$ENT" || { echo "install_robot: cannot link $ENT" >&2; exit 1; }
[ -f "$ENT/urdf/scot_disc.urdf.xacro" ] || { echo "install_robot: $ENT does not resolve" >&2; exit 1; }
echo "install_robot: $ENT -> $(readlink "$ENT")"
