#!/usr/bin/env bash
# install_skins.sh (inside the scot-arena container; arena_scot_run.sh calls it): make the SCOT pedestrian skins visible to Gazebo and to arena_scene_node.py.
#   entities  <ENTITIES>/<entity> -> <SCRIPTS>/skins/<entity>   (sdf/<entity>.sdf + yaml/<entity>.yaml, in git; arena_scene_node.py ~skin_dir reads <entity>/sdf/<entity>.sdf)
#   meshes    ~/.gazebo/models/<model> -> <ASSETS>/models/<model>   (model.config + meshes/*.dae/*.png, NOT in git; ASSETS = /assets/skins = host ~/SCOT/assets/skins,
#             mounted read-only by arena_launch.sh). Gazebo searches ~/.gazebo/models in addition to the GAZEBO_MODEL_PATH that Arena overrides (same mechanism as
#             the static library in arena_scot_run.sh). Links are replaced atomically only when they differ (parallel containers are safe); nothing in the Arena checkout
#             except the new entity symlinks is touched, existing entities never.
#   install_skins.sh                    install everything
#   install_skins.sh --verify           also check the asset tree against ASSETS/MANIFEST.md5 (md5sum -c)
# A scene that uses a skin which is not installed is refused by arena_prepare.py.
# Environment overrides: SCRIPTS (/scripts), ASSETS (/assets/skins), ENTITIES (/ws/src/arena/simulation-setup/entities/obstacles/dynamic), MODELS (~/.gazebo/models).
set -u
SCRIPTS=${SCRIPTS:-/scripts}; ASSETS=${ASSETS:-/assets/skins}; ENTITIES=${ENTITIES:-/ws/src/arena/simulation-setup/entities/obstacles/dynamic}; MODELS=${MODELS:-$HOME/.gazebo/models}
VERIFY=0
while [ $# -gt 0 ]; do case "$1" in --verify) VERIFY=1; shift;; *) echo "install_skins: unknown arg $1" >&2; exit 2;; esac; done
link() {   # link <target> <path>: atomic, only when different
  [ "$(readlink "$2" 2>/dev/null)" = "$1" ] && return 0
  local tmp="$2.tmp$$"; ln -sfn "$1" "$tmp" && mv -T "$tmp" "$2" || { rm -f "$tmp"; echo "install_skins: cannot link $2" >&2; return 1; }
}
[ -d "$SCRIPTS/skins" ] || { echo "install_skins: $SCRIPTS/skins missing (nothing to install)"; exit 0; }
[ -d "$ENTITIES" ] || { echo "install_skins: $ENTITIES missing (Arena workspace not mounted?)" >&2; exit 1; }
RC=0; NE=0; NM=0
for d in "$SCRIPTS"/skins/scot_*/; do
  [ -d "$d" ] || continue; e=$(basename "$d")
  [ -f "$d/sdf/$e.sdf" ] || { echo "install_skins: $d has no sdf/$e.sdf" >&2; RC=1; continue; }
  [ -e "$ENTITIES/$e" ] && [ ! -L "$ENTITIES/$e" ] && { echo "install_skins: $ENTITIES/$e exists and is not a symlink; left alone" >&2; RC=1; continue; }
  link "${d%/}" "$ENTITIES/$e" || RC=1; NE=$((NE + 1))
done
if [ -d "$ASSETS/models" ]; then
  mkdir -p "$MODELS" || RC=1
  for m in "$ASSETS"/models/*/; do [ -d "$m" ] || continue; link "${m%/}" "$MODELS/$(basename "$m")" || RC=1; NM=$((NM + 1)); done
else
  echo "install_skins: WARNING no $ASSETS/models: skin entities are installed but their meshes are missing (rsync ~/SCOT/assets/skins first)" >&2; RC=1
fi
if [ $VERIFY = 1 ] && [ -f "$ASSETS/MANIFEST.md5" ]; then ( cd "$ASSETS" && md5sum -c --quiet MANIFEST.md5 ) >&2 || { echo "install_skins: MANIFEST md5 mismatch" >&2; RC=5; }; fi
echo "install_skins: $NE entity dir(s), $NM mesh model(s) (rc=$RC)"
exit $RC
