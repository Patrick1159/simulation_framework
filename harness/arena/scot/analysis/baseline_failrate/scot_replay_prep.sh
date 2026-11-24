#!/usr/bin/env bash
# omen host (no container): SCOT re-score inputs for the baseline fail-rate re-record, same replay path as G1 (g1/replay_all.sh).
#   scot_replay_prep.sh <out_dir> <queue-tag> [<queue-tag> ...]      e.g. ~/SCOT/runs/bf-scotreplay-20261118 bfrec1-20261117
# For every VALID run q-<tag>-<name>[-retry1]/ (planning_metrics.json valid; the original preferred over a retry) copies
# csv/{detections,camera_optical,gt,camera}.csv to <out>/csv/<name>/ (name = the G1 stream name, e.g. imm-me-s1A, p2-arena_corridor-s11-C),
# writes <out>/runs_all.txt (name + source run dir), builds track_replay_modes from the checked-out DOA source exactly as replay_all.sh does,
# and replays every run at sigma_a 0.37 (COMMON) and 0.15 (live / NATIVE) into <out>/replay_0.37/, <out>/replay_0.15/.
set -euo pipefail
OUT=${1:?out_dir}; shift; SF=$HOME/SCOT/simulation_framework; R=$HOME/SCOT/runs
mkdir -p "$OUT/csv"; cd "$OUT"
python3 - "$R" "$OUT" "$@" <<'PY'
import glob, json, os, re, shutil, sys
R, OUT, tags = sys.argv[1], sys.argv[2], sys.argv[3:]
cand = {}
for tag in tags:
    for rd in sorted(glob.glob(os.path.join(R, "q-%s-*" % tag, "data", "*", "scot_v2", "run_*"))):
        rid = rd.split(os.sep + "data" + os.sep)[0].split(os.sep)[-1]
        suf = rid[len("q-%s-" % tag):]
        m = re.match(r"^(.*?)(-retry\d)?$", suf)
        try:
            pm = json.load(open(os.path.join(rd, "planning_metrics.json")))
        except Exception:
            continue
        if not pm.get("valid"):
            continue
        cand.setdefault(m.group(1), []).append((1 if m.group(2) else 0, rd))
rows = []
for name, lst in sorted(cand.items()):
    rd = sorted(lst)[0][1]
    os.makedirs(os.path.join(OUT, "csv", name), exist_ok=True)
    for f in ("detections", "camera_optical", "gt", "camera"):
        shutil.copy(os.path.join(rd, "csv", f + ".csv"), os.path.join(OUT, "csv", name, f + ".csv"))
    rows.append("%s %s" % (name, rd))
open(os.path.join(OUT, "runs_all.txt"), "w").write("\n".join(rows) + "\n")
print("runs", len(rows))
PY
[ -x track_replay_modes ] || g++ -std=c++14 -O2 -isystem /usr/include/eigen3 -I$SF/src/DOA/src/umap/include $SF/src/DOA/src/umap/test/track_replay_modes.cpp -o track_replay_modes
for S in 0.37 0.15; do
  mkdir -p replay_$S
  cut -d' ' -f1 runs_all.txt | xargs -P 6 -I{} sh -c "[ -f replay_$S/{}.csv ] || ./track_replay_modes csv/{} replay_$S/{}.csv --set sigma_a=$S 2> replay_$S/{}.err"
  echo "replayed sigma_a=$S: $(ls replay_$S/*.csv.frames.csv | wc -l) runs"
done
echo PREP_DONE
