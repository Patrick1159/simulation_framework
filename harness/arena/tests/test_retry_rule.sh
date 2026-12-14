#!/usr/bin/env bash
# Test of retry_rule.sh on synthetic run logs: test_retry_rule.sh (no arguments; exit 0 = every check passed).
# A start-up failure before GO with a transient signature is repeated; a valid run, a deterministic setup error and anything after GO are not.
set -uo pipefail
. "$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)/retry_rule.sh"
fail=0; n=0
ck() { n=$((n + 1)); if retry_rule "$1" "$2"; then got=retry; else got=no-retry; fi
  [ "$got" = "$3" ] && echo "ok   $got  $4" || { echo "FAIL $got (want $3) $4"; fail=$((fail + 1)); }; }
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
printf '[arena_scot 1] GO (goal + scripted crossers started)\nEXIT=0\n' > "$T/ok.log"; ck "$T/ok.log" 0 no-retry "valid run"
printf '[arena_scot 1] FATAL: A* reference path failed: no path\nEXIT=3\n' > "$T/astar.log"; ck "$T/astar.log" 3 no-retry "A* failure, exit 3"
printf '[arena_scot 1] map_check failed\nEXIT=3\n' > "$T/map.log"; ck "$T/map.log" 3 no-retry "map_check failure"
printf '[arena_scot 1] GO (goal + scripted crossers started)\n[arena_scot 2] FATAL: scene spawn failed\nEXIT=3\n' > "$T/go.log"; ck "$T/go.log" 3 no-retry "failure after GO"
printf '[arena_scot 1] FATAL: scene spawn failed\nEXIT=3\n' > "$T/spawn.log"; ck "$T/spawn.log" 3 retry "scene spawn failure before GO"
printf '[arena_scot 1] service call failed: transport error\nEXIT=1\n' > "$T/tr.log"; ck "$T/tr.log" 1 retry "transport error before GO"
printf '[arena_scot 1] something unknown\nEXIT=3\n' > "$T/unk.log"; ck "$T/unk.log" 3 no-retry "bare exit 3"
echo "checks=$n failures=$fail"; [ $fail = 0 ]
