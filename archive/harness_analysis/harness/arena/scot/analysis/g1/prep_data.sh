#!/usr/bin/env bash
# omen host: copy the 4 replay inputs of every finished G1 phase-2 run into ~/SCOT/scratch/g1_data/csv/p2-<suffix>/ and extend runs_all.txt
# (old 34 streams stay). usage: prep_data.sh <queue-tag>      e.g. g1p2-20261108
set -euo pipefail
T=${1:?tag}; D=$HOME/SCOT/scratch/g1_data; R=$HOME/SCOT/runs
cd $D
[ -f runs_old.txt ] || cp runs_all.txt runs_old.txt 2>/dev/null || { ls csv | grep -v '^p2-' | sed 's/$/ -/' > runs_old.txt; }
cp runs_old.txt runs_all.txt
for d in $R/q-$T-*/; do
  id=$(basename $d); suf=${id#q-$T-}; case $suf in *retry*) continue;; esac
  c=$(ls -d $d/data/*/scot_v2/run_*/csv 2>/dev/null | head -1); [ -n "$c" ] || { echo "no csv: $id" >&2; continue; }
  mkdir -p csv/p2-$suf; for f in detections camera_optical gt camera; do cp $c/$f.csv csv/p2-$suf/; done
  echo "p2-$suf $c" >> runs_all.txt
done
wc -l runs_all.txt
