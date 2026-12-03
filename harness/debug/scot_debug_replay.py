#!/usr/bin/env python3
"""scot_debug_replay.py: helper of `scot_debug.sh replay <batch run dir>` and `scot_debug.sh list-runs`.

Reads ONLY what a batch run (arena_launch.sh scot mode) recorded in its run dir and answers:
  inspect <run_dir>            shell assignments (eval-able): the recorded arena_scot_run.sh argument list REC_ARGS=(...), the tree / overlay
                               paths and image the run used (R_SF R_OVERLAY R_SCRIPTS R_V11 R_IMG R_CPUSET), the staged scene, missing inputs
  check <run_dir>              human-readable table: recorded revision vs the revision of the tree the replay would mount (SF, DOA, v1.1 DOA,
                               overlays, image, arena-rosnav); exit 0 = everything the replay mounts is what the run used, exit 3 = differs
  worktrees <run_dir> [--dry-run]   (--checkout) detached git worktrees of the recorded revisions under ~/SCOT/replay_trees/; prints
                               REPLAY_MAP="recorded_host_path=worktree_path;..." (eval-able), warnings on stderr
  list [pattern] [--limit N] [--runs DIR]   batch run dirs with scene, seed, frontend and whether the replay inputs are complete
"""
import glob
import json
import os
import re
import shlex
import subprocess
import sys

HOME = os.path.expanduser("~")
TREES = os.path.join(HOME, "SCOT", "replay_trees")
FILT = re.compile(r"__pycache__")


def read(p):
    try:
        with open(p, errors="replace") as f:
            return f.read()
    except OSError:
        return None


def git(path, *a):
    try:
        out = subprocess.run(["git", "-C", path] + list(a), capture_output=True, text=True, timeout=60).stdout
        return out.rstrip("\n") if a and a[0] == "status" else out.strip()
    except Exception:
        return ""


def data_dirs(rd):
    return sorted(d for d in glob.glob(os.path.join(rd, "data", "*", "*", "run_*")) if os.path.isfile(os.path.join(d, "scene.yaml")))


def recorded_cmd(rd):
    """(docker tokens, arena args) from cmd.sh (fallback cmd.txt); None when the run was not launched with arena_scot_run.sh."""
    for name in ("cmd.sh", "cmd.txt"):
        t = read(os.path.join(rd, name))
        if not t:
            continue
        for line in t.splitlines():
            if "arena_scot_run.sh" in line and "docker run" in line:
                try:
                    tok = shlex.split(line)
                except ValueError:
                    continue
                idx = next((i for i, x in enumerate(tok) if x.endswith("arena_scot_run.sh")), None)
                if idx is None:
                    continue
                args = tok[idx + 1:]
                if "--out-root" in args:
                    k = args.index("--out-root")
                    args = args[:k] + args[k + 2:]
                return tok[:idx], args
    return None


def arg_value(args, flag):
    for i, a in enumerate(args[:-1]):
        if a == flag:
            return args[i + 1]
    return None


def overrides(rd, dtok):
    """tree / overlay / image paths of the run: the docker command line (always present), the `overrides:` line of cmd.txt for the image."""
    o = {"SF": None, "OVERLAY": None, "SCRIPTS": None, "OVERLAY_V11": None, "IMG": None, "CPUSET": "all", "V11_TREE": None}
    for i, t in enumerate(dtok):
        if t == "-v" and i + 1 < len(dtok):
            parts = dtok[i + 1].split(":")
            if len(parts) >= 2:
                dst = parts[1]
                if dst == "/scot_ws":
                    o["OVERLAY"] = parts[0]
                elif dst == "/v11_ws":
                    o["OVERLAY_V11"] = parts[0]
                elif dst == "/scripts":
                    o["SCRIPTS"] = parts[0]
        elif t == "-e" and i + 1 < len(dtok):
            m = re.match(r"(SF|V11_TREE)=(.*)", dtok[i + 1])
            if m:
                o[m.group(1)] = m.group(2)
    txt = read(os.path.join(rd, "cmd.txt")) or ""
    m = re.search(r"^overrides: (.*)$", txt, re.M)
    if m:
        for kv in m.group(1).split():
            if "=" in kv:
                k, v = kv.split("=", 1)
                if k == "IMG" and v:
                    o["IMG"] = v
    if not o["IMG"]:
        m = re.search(r"\s(\S+:\S+)\s+(?:xvfb-run\s+-a\s+-s\s+\"[^\"]*\"\s+|xvfb-run\s+-a\s+-s\s+\S+\s+)?bash /scripts/arena_scot_run.sh", txt)
        o["IMG"] = m.group(1) if m else None
    cs = read(os.path.join(rd, "cpuset.txt"))
    if cs and "=" in cs:
        o["CPUSET"] = cs.strip().split("=", 1)[1] or "all"
    return o


def porcelain_lines(text):
    out = []
    for l in text.splitlines():
        if l.strip() and not FILT.search(l):
            out.append(l.rstrip())
    return out


def recorded_state(dd, rd):
    """revisions + dirty state the run recorded (tree_state.txt, v11_tree_state.txt, *overlay_built_from.txt, cmd.txt)."""
    r = {"sf": None, "doa": None, "porc": None, "v11": None, "v11_path": None, "v11_porc": None, "ov": None, "v11_ov": None, "image": None, "arena": None}
    t = read(os.path.join(dd, "tree_state.txt"))
    if t:
        m = re.match(r"sf (\w+) doa (\w+)", t)
        if m:
            r["sf"], r["doa"] = m.group(1), m.group(2)
        r["porc"] = porcelain_lines(t.split("porcelain:", 1)[1]) if "porcelain:" in t else []
    t = read(os.path.join(dd, "v11_tree_state.txt"))
    if t:
        ls = t.splitlines()
        if len(ls) >= 2:
            m = re.match(r"v11 umap (.*)", ls[0])
            r["v11_path"] = m.group(1) if m else None
            r["v11"] = ls[1].strip()
            r["v11_porc"] = porcelain_lines("\n".join(ls[2:]))
    for key, fn in (("ov", "overlay_built_from.txt"), ("v11_ov", "v11_overlay_built_from.txt")):
        t = read(os.path.join(dd, fn))
        if t:
            m = re.search(r"^stamp: (.*)$", t, re.M)
            r[key] = m.group(1).strip() if m else ("MISSING" if "MISSING" in t else None)
    txt = read(os.path.join(rd, "cmd.txt")) or ""
    m = re.search(r"^image (\w+)", txt, re.M)
    r["image"] = m.group(1) if m else None
    m = re.search(r"^arena-rosnav (\w+)", txt, re.M)
    r["arena"] = m.group(1) if m else None
    return r


def v11_tree(o, rec):
    """host path of the v1.1 DOA tree (git toplevel): -e V11_TREE of the run, else the recorded umap path minus /src/umap."""
    if o["V11_TREE"]:
        return o["V11_TREE"]
    if rec["v11_path"]:
        return re.sub(r"/src/umap/?$", "", rec["v11_path"])
    return None


def current_state(o, v11t):
    c = {"sf": "", "doa": "", "porc": None, "v11": "", "v11_porc": None, "ov": "", "v11_ov": "", "image": "", "arena": ""}
    sf = o["SF"]
    if sf and os.path.isdir(sf):
        c["sf"] = git(sf, "rev-parse", "HEAD")
        c["doa"] = git(os.path.join(sf, "src", "DOA"), "rev-parse", "HEAD")
        c["porc"] = porcelain_lines(git(sf, "status", "--porcelain") + "\n" + git(os.path.join(sf, "src", "DOA"), "status", "--porcelain"))
    if v11t and os.path.isdir(v11t):
        c["v11"] = git(v11t, "rev-parse", "HEAD")
    for key, ov in (("ov", o["OVERLAY"]), ("v11_ov", o["OVERLAY_V11"])):
        t = read(os.path.join(ov, "BUILT_FROM.txt")) if ov else None
        if t:
            m = re.search(r"^stamp: (.*)$", t, re.M)
            c[key] = m.group(1).strip() if m else ""
    if o["IMG"]:
        try:
            c["image"] = subprocess.run(["docker", "images", "-q", o["IMG"]], capture_output=True, text=True, timeout=30).stdout.strip()
        except Exception:
            pass
    c["arena"] = git(os.path.join(HOME, "SCOT", "arena", "ws", "src", "arena", "arena-rosnav"), "rev-parse", "HEAD")
    return c


def is_v11(args):
    f = arg_value(args, "--frontend") or ""
    return f.startswith("v11")


def inspect(rd):
    rc = recorded_cmd(rd)
    dds = data_dirs(rd)
    missing = []
    if rc is None:
        print("INPUT_MISSING=%s" % shlex.quote("no arena_scot_run.sh command in cmd.sh / cmd.txt"))
        return 2
    dtok, args = rc
    if not dds:
        missing.append("data/*/*/run_*/scene.yaml")
    dd = dds[0] if dds else None
    o = overrides(rd, dtok)
    for k in ("SF", "OVERLAY", "SCRIPTS"):
        if not o[k]:
            missing.append("recorded %s (docker command)" % k)
    rec = recorded_state(dd, rd) if dd else {}
    ts = read(os.path.join(dd, "tree_state.txt")) if dd else None
    if ts and re.match(r"sf \w+ scot \w+", ts):
        # 2026-12-03 layout (one overlay, SCOT tree mounted at SCOT_TREE, tree_state `sf <sha> scot <sha>`): not handled by this tool yet
        missing.append("support for the one-overlay layout of 2026-12-03 (SCOT_TREE; scot_debug_replay.py reads only the older two-overlay records)")
    if dd:
        for k, fn in (("sf", "tree_state.txt"), ("ov", "overlay_built_from.txt")):
            if not rec.get(k):
                missing.append(fn)
        if is_v11(args):
            for k, fn in (("v11", "v11_tree_state.txt"), ("v11_ov", "v11_overlay_built_from.txt")):
                if not rec.get(k):
                    missing.append(fn)
            if not o["OVERLAY_V11"]:
                missing.append("recorded OVERLAY_V11 (docker command)")
    if "--scenario-json" in args and dd and not os.path.isfile(os.path.join(dd, "arena_scenario.json")):
        missing.append("arena_scenario.json (command used --scenario-json)")
    if not o["IMG"]:
        missing.append("image name (cmd.txt overrides line)")
    out = {
        "SRC_DATA": dd or "", "SRC_SCENE_FILE": os.path.join(dd, "scene.yaml") if dd else "",
        "SRC_SCENARIO_JSON": os.path.join(dd, "arena_scenario.json") if dd and os.path.isfile(os.path.join(dd, "arena_scenario.json")) else "",
        "SRC_NDATA": str(len(dds)), "SRC_SEED": arg_value(args, "--seed") or "", "SRC_FRONT": arg_value(args, "--frontend") or "",
        "R_SF": o["SF"] or "", "R_OVERLAY": o["OVERLAY"] or "", "R_SCRIPTS": o["SCRIPTS"] or "", "R_V11": o["OVERLAY_V11"] or "",
        "R_IMG": o["IMG"] or "", "R_CPUSET": o["CPUSET"], "R_NEEDS_V11": "1" if is_v11(args) else "0",
        "INPUT_MISSING": ", ".join(missing),
    }
    for k, v in out.items():
        print("%s=%s" % (k, shlex.quote(v)))
    print("REC_ARGS=(%s)" % " ".join(shlex.quote(a) for a in args))
    return 0


def check(rd):
    rc = recorded_cmd(rd)
    dds = data_dirs(rd)
    if rc is None or not dds:
        print("cannot check: run dir lacks the recorded command or data/*/*/run_*/scene.yaml")
        return 2
    dtok, args = rc
    o = overrides(rd, dtok)
    rec = recorded_state(dds[0], rd)
    v11t = v11_tree(o, rec) if is_v11(args) else None
    cur = current_state(o, v11t)
    rows = [
        ("SF tree %s" % o["SF"], rec["sf"], cur["sf"], "tree"),
        ("DOA submodule of SF", rec["doa"], cur["doa"], "tree"),
    ]
    if is_v11(args):
        rows.append(("v1.1 DOA tree %s" % v11t, rec["v11"], cur["v11"], "v11"))
    rows.append(("overlay %s (BUILT_FROM stamp)" % o["OVERLAY"], rec["ov"], cur["ov"], "overlay"))
    if is_v11(args):
        rows.append(("v1.1 overlay %s (BUILT_FROM stamp)" % o["OVERLAY_V11"], rec["v11_ov"], cur["v11_ov"], "overlay"))
    bad = []
    print("tree check (recorded in the run dir vs what the replay would mount):")
    for name, r, c, kind in rows:
        ok = bool(r) and r == c
        print("  %-3s %s\n        recorded: %s\n        current : %s" % ("ok" if ok else "DIFF", name, r, c or "(missing)"))
        if not ok:
            bad.append(kind)
    # informational (never refuses)
    notes = []
    if rec["porc"] is not None and cur["porc"] is not None and set(rec["porc"]) != set(cur["porc"]):
        notes.append("working-tree state (git status --porcelain, __pycache__ ignored) differs: recorded %s, current %s" % (sorted(set(rec["porc"])), sorted(set(cur["porc"]))))
    if rec["image"] and cur["image"] and rec["image"] != cur["image"]:
        notes.append("docker image %s: recorded %s, current %s" % (o["IMG"], rec["image"], cur["image"]))
    if rec["arena"] and cur["arena"] and rec["arena"] != cur["arena"]:
        notes.append("arena-rosnav: recorded %s, current %s" % (rec["arena"], cur["arena"]))
    for m in ("STALE_OVERLAY", "STALE_OVERLAY_V11"):
        t = read(os.path.join(rd, m))
        if t:
            notes.append("the source run itself carries %s (%s): reproduced as recorded" % (m, t.strip()))
    unt = [l for l in (rec["porc"] or []) if l.startswith("??")]
    if unt:
        notes.append("untracked paths in the recorded tree (not part of any git revision, a --checkout worktree cannot contain them): %s" % ", ".join(l[3:] for l in unt))
    for n in notes:
        print("  note: " + n)
    if bad:
        print("RESULT: DIFFERENT (%s)" % ", ".join(sorted(set(bad))))
        return 3
    print("RESULT: identical revisions")
    return 0


def worktrees(rd, dry):
    rc = recorded_cmd(rd)
    dds = data_dirs(rd)
    if rc is None or not dds:
        print("echo 'no recorded command'; false")
        return 2
    dtok, args = rc
    o = overrides(rd, dtok)
    rec = recorded_state(dds[0], rd)
    v11t = v11_tree(o, rec) if is_v11(args) else None
    cur = current_state(o, v11t)
    mapping = []
    sf_mapped = False
    cands = [os.path.join(o["SF"] or "", "src", "DOA"), os.path.join(HOME, "SCOT", "simulation_framework", "src", "DOA")]
    if v11t:
        cands.append(v11t)
    doa_repo = next((c for c in cands if c and os.path.exists(os.path.join(c, ".git"))), None)
    sf_repo = o["SF"] if o["SF"] and os.path.isdir(o["SF"]) else os.path.join(HOME, "SCOT", "simulation_framework")

    def sh(*a, cwd=None):
        p = subprocess.run(list(a), capture_output=True, text=True, cwd=cwd)
        if p.returncode != 0:
            sys.stderr.write("ERROR: %s: %s\n" % (" ".join(a), p.stderr.strip()))
            raise SystemExit("worktree creation failed")
        return p.stdout

    os.makedirs(TREES, exist_ok=True) if not dry else None
    if rec["sf"] != cur["sf"] or rec["doa"] != cur["doa"]:
        wt = os.path.join(TREES, rec["sf"][:12])
        if os.path.isdir(os.path.join(wt, ".git")) or os.path.isfile(os.path.join(wt, ".git")):
            sys.stderr.write("reusing %s\n" % wt)
        elif dry:
            sys.stderr.write("would create: git worktree add --detach %s %s (+ DOA %s at src/DOA)\n" % (wt, rec["sf"], rec["doa"]))
        else:
            sh("git", "-C", sf_repo, "worktree", "add", "--detach", wt, rec["sf"])
            d = os.path.join(wt, "src", "DOA")
            if os.path.isdir(d) and not os.listdir(d):
                os.rmdir(d)
            if not doa_repo:
                raise SystemExit("no DOA repo found to make the DOA worktree from")
            sh("git", "-C", doa_repo, "worktree", "add", "--detach", d, rec["doa"])
        mapping.append((o["SF"], wt))
        sf_mapped = True
    if v11t and rec["v11"] != cur["v11"]:
        wt = os.path.join(TREES, "doa-" + rec["v11"][:12])
        if os.path.isdir(wt) and os.listdir(wt):
            sys.stderr.write("reusing %s\n" % wt)
        elif dry:
            sys.stderr.write("would create: git worktree add --detach %s %s (v1.1 DOA tree)\n" % (wt, rec["v11"]))
        else:
            sh("git", "-C", doa_repo, "worktree", "add", "--detach", wt, rec["v11"])
        mapping.append((v11t, wt))
    for key, name in (("ov", "overlay"), ("v11_ov", "v1.1 overlay")):
        if rec[key] != cur[key] and (key == "ov" or is_v11(args)):
            sys.stderr.write("WARNING: the recorded %s build (%s) differs from the current %s (%s): its C++ binaries were built from another revision. A rebuild would be needed for an exact replay (arena_launch.sh job <id> 'bash /scripts/build_overlay.sh'; OV=/v11_ws for the v1.1 overlay). NOT done automatically; python nodes use the checked-out revision, compiled nodes the current build.\n" % (name, rec[key], name, cur[key]))
    unt = [l[3:] for l in (rec["porc"] or []) if l.startswith("??")]
    if unt and sf_mapped:
        sys.stderr.write("WARNING: the recorded SF tree had untracked paths (%s); the worktree does not contain them.\n" % ", ".join(unt))
    print("REPLAY_MAP=%s" % shlex.quote(";".join("%s=%s" % m for m in mapping)))
    return 0


def list_runs(pattern, limit, runs):
    rows = []
    skipped = 0
    for rd in sorted(glob.glob(os.path.join(runs, "*"))):
        base = os.path.basename(rd)
        if base.startswith("_") or not os.path.isdir(rd) or (pattern and pattern not in base):
            continue
        rc = recorded_cmd(rd)
        if rc is None:
            skipped += 1
            continue
        dtok, args = rc
        dds = data_dirs(rd)
        dd = dds[0] if dds else None
        o = overrides(rd, dtok)
        rec = recorded_state(dd, rd) if dd else {}
        missing = []
        if not dd:
            missing.append("scene.yaml")
        else:
            if not rec.get("sf"):
                missing.append("tree_state")
            if not rec.get("ov"):
                missing.append("overlay_built_from")
            if is_v11(args):
                if not rec.get("v11"):
                    missing.append("v11_tree_state")
                if not rec.get("v11_ov"):
                    missing.append("v11_overlay_built_from")
            if "--scenario-json" in args and not os.path.isfile(os.path.join(dd, "arena_scenario.json")):
                missing.append("arena_scenario.json")
        if not (o["SF"] and o["OVERLAY"] and o["SCRIPTS"]):
            missing.append("docker_paths")
        scene = ""
        if dd:
            m = re.search(r"^scenario_id: (\S+)", read(os.path.join(dd, "scene.yaml")) or "", re.M)
            scene = m.group(1) if m else ""
        if not scene:
            scene = os.path.splitext(os.path.basename(arg_value(args, "--scene") or "?"))[0]
        fe = arg_value(args, "--frontend") or "?"
        for i, a in enumerate(args[:-1]):
            if a == "--v11-arg" and args[i + 1].startswith("frontend:="):
                fe += "/" + args[i + 1].split(":=", 1)[1]
        rows.append((os.path.getmtime(rd), base, scene, arg_value(args, "--seed") or "?", fe, "yes" if not missing else "NO: " + ",".join(missing)))
    rows.sort()
    if limit and len(rows) > limit:
        print("(showing the newest %d of %d matching runs; --limit N or a pattern to change)" % (limit, len(rows)))
        rows = rows[-limit:]
    print("%-46s %-36s %-5s %-18s %s" % ("run id", "scene", "seed", "frontend", "replay inputs complete"))
    for _, base, scene, seed, fe, ok in rows:
        print("%-46s %-36s %-5s %-18s %s" % (base, scene[:36], seed, fe, ok))
    print("(%d runs listed; %d dirs without an arena_scot_run.sh command skipped; replay: scot_debug.sh replay <run id>)" % (len(rows), skipped))
    return 0


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    sub = argv[1]
    if sub == "inspect":
        return inspect(argv[2])
    if sub == "check":
        return check(argv[2])
    if sub == "worktrees":
        return worktrees(argv[2], "--dry-run" in argv[3:])
    if sub == "list":
        pat, limit, runs = "", 60, "/data/scot_pilot/runs"
        rest = argv[2:]
        i = 0
        while i < len(rest):
            if rest[i] == "--limit":
                limit = int(rest[i + 1]); i += 2
            elif rest[i] == "--runs":
                runs = rest[i + 1]; i += 2
            else:
                pat = rest[i]; i += 1
        return list_runs(pat, limit, runs)
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
