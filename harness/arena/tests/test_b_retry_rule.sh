#!/usr/bin/env bash
# Unit test of retry_rule.sh over real run.log files.
#   test_b_retry_rule.sh <runs dir> <progress file> [more progress files...]
# <runs dir> holds the run dirs (with run.log); every `STARTUP_FAIL <id> EXIT=<n>` line of the progress files must be retryable, every run with
# EXIT=0 in run.log must not be, and a run whose log has GO or a deterministic FATAL (A*, map_check) must not be, even with EXIT=3.
set -uo pipefail
. "$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)/retry_rule.sh"
RUNS=$1; shift; fail=0; n=0
ck() { n=$((n + 1)); if retry_rule "$1" "$2"; then got=retry; else got=no-retry; fi
  [ "$got" = "$3" ] && echo "ok   $got  $4" || { echo "FAIL $got (want $3) $4"; fail=$((fail + 1)); }; }
for pf in "$@"; do
  for id in $(grep -ao 'STARTUP_FAIL [^ ]*' "$pf" | cut -d' ' -f2); do ck "$RUNS/$id/run.log" "$(grep -a '^EXIT=' "$RUNS/$id/run.log" | tail -1 | cut -d= -f2)" retry "STARTUP_FAIL $id"; done
done
for id in $(ls "$RUNS" | grep -v retry | head -400); do rl=$RUNS/$id/run.log; [ -f "$rl" ] && grep -aq '^EXIT=0' "$rl" && { ck "$rl" 0 no-retry "valid run $id"; k=$((${k:-0} + 1)); [ ${k} -ge 3 ] && break; }; done
# synthetic logs: exit 3 with a deterministic reason must not retry; exit 3 after GO must not; transport error before GO retries
T=$(mktemp -d); trap 'rm -rf $T' EXIT
printf '[arena_scot 1] FATAL: A* reference path failed: no path\nEXIT=3\n' > $T/astar.log; ck $T/astar.log 3 no-retry "synthetic astar_failed exit 3"
printf '[arena_scot 1] GO (goal + scripted crossers started)\n[arena_scot 2] FATAL: scene spawn failed\nEXIT=3\n' > $T/go.log; ck $T/go.log 3 no-retry "synthetic after GO"
printf '[arena_scot 1] service call failed: transport error\nEXIT=1\n' > $T/tr.log; ck $T/tr.log 1 retry "synthetic transport error before GO"
printf '[arena_scot 1] something unknown\nEXIT=3\n' > $T/unk.log; ck $T/unk.log 3 no-retry "synthetic bare exit 3 (old rule would retry)"
echo "checks=$n failures=$fail"; [ $fail = 0 ]
