#!/usr/bin/env bash
# fetch_assets.sh: download the model weights and assets listed in harness/assets.sha256 into the dirs of harness/scot.env and check them
# (sha256 for files, the commit for git checkouts, MANIFEST.md5 for the skin tree). Files that exist with the right hash are skipped.
#   fetch_assets.sh            needs harness/scot.env (and the Arena workspace for the skins); SKINS_URL overrides the skin archive URL
#   fetch_assets.sh --check    only verify what is there
set -uo pipefail
H=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
CFG=${SCOT_ENV:-$H/scot.env}; [ -f "$CFG" ] || { echo "missing $CFG (cp $H/scot.env.example $H/scot.env and edit)" >&2; exit 2; }
. "$CFG"; CHECK=0; [ "${1:-}" = --check ] && CHECK=1; BAD=0
get() {   # get <url> <dest>
  case "$1" in
    gdrive:*) curl -fsSL -o "$2" "https://drive.usercontent.google.com/download?id=${1#gdrive:}&export=download&confirm=t" ;;
    *) curl -fsSL -o "$2" "$1" ;;
  esac; }
while read -r sum dest src; do
  [ -z "$sum" ] && continue
  var=${dest%%/*}; path="${!var:?$var not set in $CFG}/${dest#*/}"
  case "$src" in
    git:*) if [ $CHECK = 0 ]; then [ -d "$path/.git" ] || git clone -q "${src#git:}" "$path"; git -C "$path" checkout -q --detach "$sum" 2>/dev/null || { git -C "$path" fetch -q origin "$sum"; git -C "$path" checkout -q --detach "$sum"; }; fi
           [ "$(git -C "$path" rev-parse HEAD 2>/dev/null)" = "$sum" ] && echo "ok   $path @ ${sum:0:9}" || { echo "BAD  $path (want $sum)"; BAD=1; } ;;
    skins:*) url=${SKINS_URL:-${src#skins:}}; path=${path%/MANIFEST.md5=*}; man_md5=${dest##*=}
           if [ $CHECK = 0 ] && ! (cd "$path" 2>/dev/null && md5sum -c --quiet MANIFEST.md5 >/dev/null 2>&1); then
             mkdir -p "$path"; tmp=$path.tar.gz.part
             curl -fsSL -o "$tmp" "$url" && [ "$(sha256sum "$tmp" | cut -d' ' -f1)" = "$sum" ] || { echo "BAD  skin archive $url (download or sha256)"; BAD=1; rm -f "$tmp"; continue; }
             tar -xzmf "$tmp" -C "$path" && rm -f "$tmp"
             # meshes derived from gazebo_models: rebuilt from the user's Arena checkout (not redistributed)
             MAN=$ARENA_WS/src/arena/simulation-setup/gazebo_models/actor/meshes; T=$SF/harness/arena/scot/skins/tools/build_man_skins.py
             if python3 -c "import numpy, yaml, PIL" 2>/dev/null; then python3 "$T" --man "$MAN" --skins "$path"
             else docker run --rm --user "$(id -u):$(id -g)" -v "$SF:$SF:ro" -v "$MAN:$MAN:ro" -v "$path:$path" "${IMG:-scot-arena:noetic}" bash -c "\$SCOT_PY $T --man $MAN --skins $path"; fi
           fi
           if (cd "$path" 2>/dev/null && [ "$(md5sum MANIFEST.md5 | cut -d' ' -f1)" = "$man_md5" ] && md5sum -c --quiet MANIFEST.md5 >/dev/null 2>&1); then echo "ok   $path (MANIFEST.md5, all files)"; else echo "BAD  $path (skin tree incomplete or MANIFEST.md5 mismatch)"; BAD=1; fi ;;
    *)     if [ $CHECK = 0 ] && [ "$(sha256sum "$path" 2>/dev/null | cut -d' ' -f1)" != "$sum" ]; then mkdir -p "$(dirname "$path")"; get "$src" "$path.part" && mv "$path.part" "$path"; fi
           [ "$(sha256sum "$path" 2>/dev/null | cut -d' ' -f1)" = "$sum" ] && echo "ok   $path" || { echo "BAD  $path (sha256 mismatch or missing)"; BAD=1; } ;;
  esac
done < <(grep -v '^#' "$H/assets.sha256")
exit $BAD
