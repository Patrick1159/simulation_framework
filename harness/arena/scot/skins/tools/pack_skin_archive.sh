#!/usr/bin/env bash
# pack_skin_archive.sh <skin tree> <out.tar.gz>: the published skin archive = the live skin tree (MANIFEST.md5 complete) minus the files
# derived from gazebo_models (no licence asserted; rebuilt on the user's side by build_man_skins.py), plus LICENSES.md and the HuNavSim
# MIT text from ../archive/. Deterministic (sorted names, fixed mtime and owner).
set -euo pipefail
T=$1; OUT=$2; H=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)
(cd "$T" && md5sum -c --quiet MANIFEST.md5)
W=$(mktemp -d); trap 'rm -rf $W' EXIT
cp -a "$T"/. "$W"/; cp "$H/archive/LICENSES.md" "$H/archive/LICENSE_HuNavSim_MIT.txt" "$W"/
rm -f "$W"/models/scot_man_*/meshes/*.dae "$W"/models/scot_anim_walk_man/meshes/walk.dae
tar --sort=name --mtime=2026-12-01 --owner=0 --group=0 --numeric-owner -C "$W" -cf - . | gzip -n > "$OUT"
echo "$(sha256sum "$OUT" | cut -d' ' -f1)  $(du -h "$OUT" | cut -f1)  $OUT"; tar -tzf "$OUT" | grep -c '\.dae$'
