#!/usr/bin/env bash
# G1 phase 2.3 offline pipeline on omen (host python3 + g++, no container). One tmux window, run from ~/SCOT/scratch/g1_data.
#   replay_all.sh <sigma_a>   -> replay_<sigma>/<run>.csv{,.modes.csv,.frames.csv}, out_<sigma>/ (export, kappa, chain1 pickles), report_g1_<sigma>.txt
# Inputs: csv/<run>/{detections,camera_optical,gt,camera}.csv for every run in runs_all.txt (34 old streams + the new G1 runs).
set -euo pipefail
S=${1:?sigma_a}; D=${D:-$HOME/SCOT/scratch/g1_data}; SF=$HOME/SCOT/simulation_framework
cd "$D"
[ -x track_replay_modes ] || g++ -std=c++14 -O2 -isystem /usr/include/eigen3 -I$SF/src/DOA/src/umap/include $SF/src/DOA/src/umap/test/track_replay_modes.cpp -o track_replay_modes
{ echo "sigma_a=$S"; git -C $SF rev-parse HEAD; git -C $SF/src/DOA rev-parse HEAD; git -C $SF status --porcelain; } > "cmd_$S.txt"
mkdir -p replay_$S
# the pilot scripts expect PILOT_DATA/replay
rm -f replay; ln -sfn replay_$S replay
cut -d' ' -f1 runs_all.txt | xargs -P 8 -I{} sh -c "[ -f replay_$S/{}.csv ] || ./track_replay_modes csv/{} replay_$S/{}.csv --set sigma_a=$S 2> replay_$S/{}.err"
export PILOT_DATA=$D PILOT_OUT=$D/out_$S PILOT_SIGMA_A=$S NPROC=${NPROC:-12} NBOOT=${NBOOT:-2000}
mkdir -p $PILOT_OUT
P=$SF/harness/arena/scot/analysis/pilot
cd $P
python3 export_levels.py --stride 2 > $PILOT_OUT/export_levels.log 2>&1
python3 kappa_align.py run > $PILOT_OUT/kappa_run.log 2>&1
python3 kappa_align.py solve > $PILOT_OUT/kappa_solve.log 2>&1
python3 chain1.py run > $PILOT_OUT/chain1_run.log 2>&1
python3 chain1.py report > $PILOT_OUT/chain1_report.log 2>&1
python3 report_export.py > $PILOT_OUT/report_export.txt 2>&1 || true
python3 g1_report.py > $PILOT_OUT/report_g1.txt 2>&1
echo REPLAY_DONE sigma=$S
