#!/usr/bin/env bash
# One-line status of a run for Monitor loops. Usage: arena_status.sh <run-id>
f=$HOME/SCOT/runs/$1/run.log
[ -f "$f" ] || { echo "no log"; exit 0; }
s=$(grep -aE "^Step [0-9]+/|^#[0-9]+ DONE|\[ *[0-9]+%\]|Finished|Starting >>>|Failed|ERROR|error:|^EXIT=|FATAL|Traceback" "$f" | tail -1 | cut -c1-160)
echo "$s | lines $(wc -l < $f)"
