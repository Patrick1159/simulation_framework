#!/usr/bin/env bash
# sync_assets.sh (laptop): copy the skin MESH DATA (not code; user decision 2026-11-21) to omen ~/SCOT/assets/skins/ and verify the md5 manifest there.
#   sync_assets.sh [BUILD_DIR] [DEST]   BUILD_DIR = the --assets-out of tools/build_skins.py (default /home/tina-pat/SCOT_re/assets_skins_build); DEST = directory name under ~/SCOT/assets/ on omen
#                                       (default `skins` = the LIVE tree every Arena run mounts; the high-contrast set is staged with DEST=skins_hc and never touches `skins`)
# rsync -c (checksum) --delete inside ~/SCOT/assets/skins only. Never touches anything else on omen.
set -euo pipefail
B=${1:-/home/tina-pat/SCOT_re/assets_skins_build}; DEST=${2:-skins}
case "$DEST" in */*|''|.|..) echo "bad DEST $DEST" >&2; exit 2;; esac
SSHO="ssh -i $HOME/.ssh/omen -o IdentitiesOnly=yes -o ConnectTimeout=20"; H=patrick@100.72.37.110
$SSHO $H 'mkdir -p ~/SCOT/assets/'$DEST
rsync -rtc --delete -e "$SSHO" "$B"/ $H:SCOT/assets/$DEST/
$SSHO $H "cd ~/SCOT/assets/$DEST && md5sum -c --quiet MANIFEST.md5 && echo MANIFEST OK \$(wc -l < MANIFEST.md5) files \$(du -sh . | cut -f1)"
