#!/usr/bin/env bash
# Snapshot sync (laptop -> compute host) of the two code trees: simulation_framework (SF) and SCOT. Replaces tar+scp.
#
#   scot_snap.sh [-m "message"] [--host omen|puyuan] [--no-checkout] [--adopt] [--dry-run] [--checkout-only sf|scot]
#
# 1. Snapshots the CURRENT working trees (tracked + untracked, .gitignore respected) of
#      SF   = the repository this script lives in (default; env SF_TREE overrides)
#      SCOT = SCOT_re/code/SCOT                      (default; env SCOT_TREE overrides)
#    as commits with parent HEAD, WITHOUT touching branches, the index or the files (temporary index + commit-tree).
#    A tree that has no change against HEAD is not given a new commit: its snapshot IS HEAD, so the sha on the host equals
#    the sha in harness/trees.lock / git log. Ref: refs/snap/<UTC-timestamp> in both repos.
# 2. Pushes the refs to the host repos only (never to GitHub; user decision 2026-11-06). Host paths come from hosts.conf
#    (next to this script). A missing host repo is created with `git init` on the first push.
# 3. Unless --no-checkout: on the host, checks out each snapshot detached (the checkout script is read from the SF snapshot
#    itself, nothing has to be installed on the host). A host tree with local changes is refused.
#    --adopt: one-time switch from a dirty tar-synced tree (verifies content equals the snapshot, then only moves HEAD/index).
#    --checkout-only scot|sf: both trees are pushed, but only that one is checked out on the host.
# 4. trees.lock: the SCOT sha in harness/trees.lock is compared with the SCOT tree's HEAD (and its dirty state); a warning is
#    printed on a mismatch (the run's cmd.txt records both shas).
# --dry-run: prints every git/ssh command that would change a repo or touch the host, executes none of them (the snapshot
#    commit objects are still computed locally so the shas can be shown; no ref, no push, no ssh).
# Prints:  SNAP sf=<sha> scot=<sha> <ref>   (the sf sha is what arena_launch.sh records in cmd.txt)
set -euo pipefail
export GIT_AUTHOR_NAME="${GIT_AUTHOR_NAME:-scot-snap}" GIT_AUTHOR_EMAIL="${GIT_AUTHOR_EMAIL:-scot-snap@localhost}" GIT_COMMITTER_NAME="${GIT_COMMITTER_NAME:-scot-snap}" GIT_COMMITTER_EMAIL="${GIT_COMMITTER_EMAIL:-scot-snap@localhost}"
HERE=$(cd "$(dirname "$0")" && pwd)
SF=${SF_TREE:-$(git -C "$HERE" rev-parse --show-toplevel)}
SCOT=${SCOT_TREE:-/home/tina-pat/SCOT_re/code/SCOT}
HOST=omen; MSG="snapshot"; CHECKOUT=1; ADOPT=""; DRY=0; ONLY="sf scot"
while [ $# -gt 0 ]; do case $1 in
  -m) MSG=$2; shift 2;; --host) HOST=$2; shift 2;; --no-checkout) CHECKOUT=0; shift;; --adopt) ADOPT=--adopt; shift;;
  --dry-run) DRY=1; shift;; --checkout-only) ONLY=$2; shift 2;; *) echo "unknown arg $1" >&2; exit 2;; esac; done
read -r _ SSHT KEY RSF RSCOT < <(grep -v '^[[:space:]]*#' "$HERE/hosts.conf" | awk -v h="$HOST" '$1==h' | head -1) || true
[ -n "${SSHT:-}" ] || { echo "unknown host $HOST (add it to $HERE/hosts.conf)" >&2; exit 2; }
KEY=${KEY/#\~/$HOME}
SSHOPT=(-o IdentitiesOnly=yes -o ConnectTimeout=20 -o BatchMode=yes); [ "$KEY" != "-" ] && SSHOPT+=(-i "$KEY")
export GIT_SSH_COMMAND="ssh ${SSHOPT[*]}"
TS=$(date -u +%Y%m%dT%H%M%SZ); REF=refs/snap/$TS
run() { if [ "$DRY" = 1 ]; then printf 'DRY-RUN:'; printf ' %q' "$@"; echo; else "$@"; fi; }

snap() {  # snap <repo> -> prints the snapshot commit sha (HEAD itself when the tree is unchanged)
  local repo=$1 idx; idx=$(mktemp); rm -f "$idx"
  GIT_INDEX_FILE=$idx git -C "$repo" read-tree HEAD
  GIT_INDEX_FILE=$idx git -C "$repo" add -A .
  local tree; tree=$(GIT_INDEX_FILE=$idx git -C "$repo" write-tree); rm -f "$idx"
  if [ "$tree" = "$(git -C "$repo" rev-parse 'HEAD^{tree}')" ]; then git -C "$repo" rev-parse HEAD
  else git -C "$repo" commit-tree "$tree" -p HEAD -m "$MSG [scot_snap $TS]"; fi
}
SSHA=$(snap "$SF"); SCSHA=$(snap "$SCOT")

# trees.lock check
LOCK=$(awk '$1=="scot"{print $3}' "$SF/harness/trees.lock" 2>/dev/null || true); SCHEAD=$(git -C "$SCOT" rev-parse HEAD)
if [ -z "$LOCK" ] || [ "$LOCK" = PENDING ]; then echo "WARNING: harness/trees.lock has no pinned scot commit" >&2
elif [ "$SCHEAD" != "$LOCK" ]; then echo "WARNING: SCOT tree HEAD ${SCHEAD:0:8} differs from harness/trees.lock scot ${LOCK:0:8}" >&2
elif [ "$SCSHA" != "$SCHEAD" ]; then echo "WARNING: SCOT tree has local changes on top of the trees.lock commit ${LOCK:0:8} (snapshot ${SCSHA:0:8})" >&2; fi

run git -C "$SF" update-ref "$REF" "$SSHA"
run git -C "$SCOT" update-ref "$REF" "$SCSHA"
for t in "$RSF" "$RSCOT"; do   # create the host repo on first use
  run ssh "${SSHOPT[@]}" "$SSHT" "[ -d '$t/.git' ] || { mkdir -p '$t' && git -C '$t' init -q && echo 'created $t'; }"
done
run git -c http.proxy= -c https.proxy= -C "$SF" push -q "ssh://$SSHT$RSF" "$REF:$REF"
run git -c http.proxy= -c https.proxy= -C "$SCOT" push -q "ssh://$SSHT$RSCOT" "$REF:$REF"
echo "SNAP sf=$SSHA scot=$SCSHA $REF (host $HOST)"
if [ "$CHECKOUT" = 1 ]; then
  for pair in "scot $RSCOT $SCSHA" "sf $RSF $SSHA"; do set -- $pair
    case " $ONLY " in *" $1 "*) ;; *) continue;; esac; shift
    # checkout script comes from the SF snapshot (stdin), so nothing is installed on the host
    if [ "$DRY" = 1 ]; then echo "DRY-RUN: git -C $SF show $SSHA:harness/docker/snap_checkout.sh | ssh ${SSHOPT[*]} $SSHT bash -s -- --tree $1 $2 $ADOPT"
    else git -C "$SF" show "$SSHA:harness/docker/snap_checkout.sh" | ssh "${SSHOPT[@]}" "$SSHT" bash -s -- --tree "$1" "$2" $ADOPT; fi
  done
fi
