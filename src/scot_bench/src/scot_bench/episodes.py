"""Evaluation of ambiguity episodes (level-2 hypotheses) against ground truth.

  python -m scot_bench.episodes --episodes episodes.csv --out-dir OUT [--beta 0.5 --eps 0.05]
        [--gt gt.csv --detections detections.csv --tracker tracker.csv]   # branch truth, reliability
        [--decisions decisions.csv | --labels labels.json [--decision-offset 0]]

Episode log format (written by the tracker, see README.md "Episode CSV"); header
  t,episode_id,branch_idx,weight,track_id,det_id,event,note
``event`` is ``row`` (one row per frame, branch and track of the episode; det_id -1 = missed), ``episode_open`` or
``episode_close`` (branch_idx = track_id = det_id = -1, ``note`` = reason: resolved / timeout / separated / ...).
``branch_idx`` is the RANK of the branch by weight in that frame (0 = top branch), not a persistent id: branches
are compared only within a frame.  Also accepted: the 6-column variant ``t,episode_id,branch_idx,weight,track_id,det_id``
(open/close = first/last frame) and the older 8-column variant with ``reason`` instead of ``note`` and events
``open`` / ``close``.  The log has no appearance rows, so there is no resolved-by-appearance statistic.

Truth of a branch at a frame: every track of the branch took the detection that GT says belongs to
its identity (a miss counts as correct only if the identity has no matched detection in that frame).
The identity of a track is the GT pedestrian it was matched to in the ``pre`` seconds before the
episode opened (tracker.csv + GT).  Reliability uses (branch weight, branch correct) over all
frames and branches, and (max weight, top branch correct) over frames.  Scores are per-frame, so
the weight of a branch is scored on what it assigned in that frame, not on its earlier history (which
is why the rank-based branch_idx is enough).  "Committed correct" = the top branch at the last logged frame of
episodes that closed as ``resolved`` (the close row carries no branch).

Statistics (counts, durations, close reasons, rate per minute, resolved fraction, ambiguity mass,
residual ambiguity at decision times) need no truth.
"""
import argparse
import csv
import json
import math
import os
import sys
from collections import Counter, OrderedDict
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from . import plots
from .stats import reliability

EPISODE_HEADER = ["t", "episode_id", "branch_idx", "weight", "track_id", "det_id", "event", "note"]


@dataclass
class Episode:
    id: int
    frames: "OrderedDict" = field(default_factory=OrderedDict)  # t -> {branch_idx: {"weight", "assign": {track: det}}}
    t_open: Optional[float] = None
    t_close: Optional[float] = None
    open_reason: str = ""
    close_reason: str = ""
    committed: Optional[int] = None     # only from legacy logs; the current format has no branch on the close row

    @property
    def t_start(self) -> float:
        return self.t_open if self.t_open is not None else next(iter(self.frames))

    @property
    def t_end(self) -> float:
        return self.t_close if self.t_close is not None else next(reversed(self.frames))

    @property
    def duration(self) -> float:
        return self.t_end - self.t_start

    def top(self, t: float) -> Tuple[Optional[int], float]:
        br = self.frames[t]
        k = max(br, key=lambda b: br[b]["weight"])
        return k, br[k]["weight"]


def load_episodes_csv(path: str) -> Dict[int, Episode]:
    eps = {}  # type: Dict[int, Episode]
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            eid = int(r["episode_id"])
            ep = eps.setdefault(eid, Episode(eid))
            t = float(r["t"])
            ev = (r.get("event") or "").strip().lower()
            if ev.startswith("episode_"):
                ev = ev[len("episode_"):]
            note = (r.get("note") or r.get("reason") or "").strip()
            if ev == "open":
                ep.t_open, ep.open_reason = t, note
            elif ev == "close":
                ep.t_close, ep.close_reason = t, note
                if (r.get("branch_idx") or "").strip() not in ("", "-1"):
                    ep.committed = int(r["branch_idx"])
            elif ev in ("", "row"):
                b = int(r["branch_idx"])
                if b < 0:
                    continue
                br = ep.frames.setdefault(t, {}).setdefault(b, {"weight": float(r["weight"]), "assign": {}})
                br["assign"][int(r["track_id"])] = int(r["det_id"])
            # any other event (e.g. a legacy "appearance" row) carries nothing used here
    for ep in eps.values():
        ep.frames = OrderedDict(sorted(ep.frames.items()))
    return {k: e for k, e in eps.items() if e.frames or e.t_open is not None}


def write_episodes_csv(path: str, episodes: Sequence[Episode]) -> None:
    """Writer of the tracker's format (used by tests and tools that synthesise logs).  The branch keys of
    ``ep.frames`` are written as given: use ranks by weight (0 = top) to mimic the tracker."""
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(EPISODE_HEADER)
        for ep in episodes:
            if ep.t_open is not None:
                w.writerow([ep.t_open, ep.id, -1, "", -1, -1, "episode_open", ep.open_reason])
            for t, br in ep.frames.items():
                for b, rec in br.items():
                    for trk, det in rec["assign"].items():
                        w.writerow([t, ep.id, b, rec["weight"], trk, det, "row", ""])
            if ep.t_close is not None:
                w.writerow([ep.t_close, ep.id, -1, "", -1, -1, "episode_close", ep.close_reason])


def _norm_weights(br: Dict) -> Dict[int, float]:
    s = sum(max(v["weight"], 0.0) for v in br.values())
    return {b: (max(v["weight"], 0.0) / s if s > 0 else 1.0 / len(br)) for b, v in br.items()}


# ------------------------------------------------------------------ truth
def track_identities(episodes: Dict[int, Episode], trk_times: Sequence[float], matches: Sequence[Dict[int, int]],
                     pre: float = 2.0) -> Dict[Tuple[int, int], int]:
    """{(episode_id, track_id) -> GT id}: majority match of the track in [t_open - pre, t_open]
    (fallback: whole run).  ``matches[k]`` is {track_id -> gt_id} at ``trk_times[k]``."""
    tt = np.asarray(trk_times, float)
    out = {}
    for eid, ep in episodes.items():
        tracks = {tr for br in ep.frames.values() for rec in br.values() for tr in rec["assign"]}
        for tr in tracks:
            for lo, hi in ((ep.t_start - pre, ep.t_start), (-math.inf, math.inf)):
                votes = Counter(m[tr] for t, m in zip(tt, matches) if lo <= t <= hi and tr in m)
                if votes:
                    out[(eid, tr)] = votes.most_common(1)[0][0]
                    break
    return out


def branch_truth_fn(det_gt: Dict[float, Dict[int, int]], identities: Dict[Tuple[int, int], int],
                    tol: float = 1e-3) -> Callable:
    """truth(episode, t, branch_idx) -> True/False/None (None: no scoreable track)."""
    ts = np.array(sorted(det_gt))

    def fn(ep: Episode, t: float, b: int):
        if len(ts) == 0:
            return None
        k = int(np.argmin(np.abs(ts - t)))
        if abs(ts[k] - t) > tol:
            return None
        frame_map = det_gt[float(ts[k])]
        present = set(frame_map.values())
        res = []
        for trk, det in ep.frames[t][b]["assign"].items():
            ident = identities.get((ep.id, trk))
            if ident is None:
                continue
            res.append(frame_map.get(det, -1) == ident if det >= 0 else ident not in present)
        return all(res) if res else None
    return fn


def reliability_data(episodes: Dict[int, Episode], truth: Callable, normalise: bool = True):
    """Arrays (w_all, y_all) over frame x branch and (w_top, y_top) over frames."""
    wa, ya, wt, yt = [], [], [], []
    for ep in episodes.values():
        for t, br in ep.frames.items():
            w = _norm_weights(br) if normalise else {b: v["weight"] for b, v in br.items()}
            ys = {b: truth(ep, t, b) for b in br}
            for b in br:
                if ys[b] is not None:
                    wa.append(w[b])
                    ya.append(float(ys[b]))
            tb = max(w, key=lambda k: w[k])
            if ys[tb] is not None:
                wt.append(w[tb])
                yt.append(float(ys[tb]))
    return np.array(wa), np.array(ya), np.array(wt), np.array(yt)


# ------------------------------------------------------------------ statistics
def _max_w(ep: Episode, t: float) -> float:
    return max(_norm_weights(ep.frames[t]).values())


def resolution_time(ep: Episode, thr_mass: float) -> Optional[float]:
    for t in ep.frames:
        if 1.0 - _max_w(ep, t) <= thr_mass:
            return t
    return None


def episode_statistics(episodes: Dict[int, Episode], beta: float = 0.5, eps: float = 0.05,
                       t_span: Optional[float] = None, decisions: Optional[Sequence[float]] = None,
                       decision_ctx: float = 2.0) -> Dict:
    thr = beta * eps
    eps_l = [e for e in episodes.values() if e.frames]
    out = {"n_episodes": len(eps_l), "threshold_mass": thr}
    if not eps_l:
        return out
    dur = np.array([e.duration for e in eps_l])
    out["duration_s"] = {"mean": float(dur.mean()), "median": float(np.median(dur)), "max": float(dur.max()),
                         "p90": float(np.percentile(dur, 90))}
    out["close_reasons"] = dict(Counter(e.close_reason or "unknown" for e in eps_l))
    out["open_reasons"] = dict(Counter(e.open_reason or "unknown" for e in eps_l))
    out["frames_total"] = int(sum(len(e.frames) for e in eps_l))
    out["n_branches_mean"] = float(np.mean([np.mean([len(b) for b in e.frames.values()]) for e in eps_l]))
    out["max_ambiguity_mass"] = {"mean": float(np.mean([max(1 - _max_w(e, t) for t in e.frames) for e in eps_l])),
                                 "max": float(max(max(1 - _max_w(e, t) for t in e.frames) for e in eps_l))}
    if t_span and t_span > 0:
        out["episodes_per_min"] = len(eps_l) / (t_span / 60.0)
    res = [e for e in eps_l if e.close_reason.startswith("resolved")]
    out["resolved_fraction"] = len(res) / len(eps_l)
    if decisions is not None:
        out["decisions"] = decision_residuals(eps_l, decisions, thr, decision_ctx)
    return out


def decision_residuals(eps_l: Sequence[Episode], decisions: Sequence[float], thr: float, ctx: float = 2.0) -> Dict:
    """Per decision time: status in no_episode / resolved_before / open_resolved / open_ambiguous."""
    cnt = Counter()
    masses = []
    for td in decisions:
        status, mass = "no_episode", 0.0
        for e in eps_l:
            ts = [t for t in e.frames if t <= td + 1e-9]
            if e.t_start - 1e-9 <= td <= e.t_end + 1e-9 and ts:
                mass = 1.0 - _max_w(e, ts[-1])
                status = "open_ambiguous" if mass > thr else "open_resolved"
                break
            if e.t_end < td <= e.t_end + ctx and e.close_reason.startswith("resolved"):
                status = "resolved_before"
        cnt[status] += 1
        masses.append(mass)
    n = max(len(decisions), 1)
    return {"n": len(decisions), "counts": dict(cnt),
            "fraction_residual_ambiguous": cnt["open_ambiguous"] / n,
            "mean_mass_at_decision": float(np.mean(masses)) if masses else float("nan")}


def decisions_from_labels(labels: dict, offset: float = 0.0, only_relevant: bool = True) -> List[float]:
    """Decision times from labeler output (labels_to_dict): event time + offset."""
    return [e["t"] + offset for e in labels.get("events", []) if e.get("decision_relevant") or not only_relevant]


# ------------------------------------------------------------------ report
def plot_reliability(rel_all: Dict, rel_top: Dict, path: str) -> bool:
    plt = plots.get_plt()
    if plt is None:
        return False
    fig, axs = plt.subplots(1, 2, figsize=(8, 3.8))
    for ax, rel, title in ((axs[0], rel_all, "all branches"), (axs[1], rel_top, "top branch")):
        ax.plot([0, 1], [0, 1], "k--", lw=0.7)
        b = rel.get("bins", [])
        if b:
            p = np.array([x["mean_p"] for x in b])
            fr = np.array([x["freq"] for x in b])
            ax.errorbar(p, fr, yerr=[fr - [x["ci_lo"] for x in b], [x["ci_hi"] for x in b] - fr], fmt="o-", capsize=3)
            for x in b:
                ax.annotate(str(x["n"]), (x["mean_p"], x["freq"]), fontsize=6, xytext=(2, -8), textcoords="offset points")
        ax.set_xlabel("branch weight")
        ax.set_ylabel("fraction correct")
        ax.set_title("%s (ECE %.3f, n=%d)" % (title, rel.get("ece", float("nan")), rel.get("n", 0)), fontsize=8)
        ax.set_xlim(0, 1)
        ax.set_ylim(0, 1.02)
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return True


def plot_stats(episodes: Dict[int, Episode], path: str) -> bool:
    plt = plots.get_plt()
    eps_l = [e for e in episodes.values() if e.frames]
    if plt is None or not eps_l:
        return False
    fig, axs = plt.subplots(1, 2, figsize=(8, 3.4))
    axs[0].hist([e.duration for e in eps_l], bins=min(20, max(5, len(eps_l) // 2)))
    axs[0].set_xlabel("episode duration [s]")
    for e in eps_l[:30]:
        ts = np.array(list(e.frames))
        axs[1].plot(ts - ts[0], [1 - _max_w(e, t) for t in e.frames], alpha=0.5)
    axs[1].set_xlabel("time since first logged frame [s]")
    axs[1].set_ylabel("ambiguity mass 1 - max w")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return True


def evaluate_episodes(episodes: Dict[int, Episode], beta: float = 0.5, eps: float = 0.05,
                      truth: Optional[Callable] = None, t_span: Optional[float] = None,
                      decisions: Optional[Sequence[float]] = None, n_bins: int = 10) -> Dict:
    res = {"stats": episode_statistics(episodes, beta, eps, t_span, decisions)}
    if truth is not None:
        wa, ya, wt, yt = reliability_data(episodes, truth)
        res["reliability_all"] = reliability(wa, ya, n_bins)
        res["reliability_top"] = reliability(wt, yt, n_bins)
        # committed branch vs truth at the last logged frame: the close row carries no branch, so for episodes closed
        # as "resolved" the top branch (rank 0, max weight) of the last frame is the committed one (legacy logs: the
        # branch named on the close row)
        ok = []
        for ep in episodes.values():
            if not ep.frames or (ep.committed is None and not ep.close_reason.startswith("resolved")):
                continue
            tl = next(reversed(ep.frames))
            b = ep.committed if ep.committed is not None else ep.top(tl)[0]
            if b in ep.frames[tl]:
                v = truth(ep, tl, b)
                if v is not None:
                    ok.append(bool(v))
        res["committed_correct"] = {"n": len(ok), "fraction": (sum(ok) / len(ok)) if ok else float("nan")}
    return res


def report_md(res: Dict, name: str, pngs: Sequence[str]) -> str:
    s = res["stats"]
    L = ["# Ambiguity episode evaluation: %s" % name, "",
         "Episodes: %d (mass threshold beta*eps = %.4f)." % (s["n_episodes"], s["threshold_mass"])]
    if s["n_episodes"]:
        d = s["duration_s"]
        L += ["", "- duration [s]: mean %.2f, median %.2f, p90 %.2f, max %.2f" % (d["mean"], d["median"], d["p90"], d["max"]),
              "- mean branches per frame: %.2f; logged frames: %d" % (s["n_branches_mean"], s["frames_total"]),
              "- peak ambiguity mass per episode: mean %.3f, max %.3f" % (s["max_ambiguity_mass"]["mean"], s["max_ambiguity_mass"]["max"]),
              "- close reasons: %s; open reasons: %s" % (s["close_reasons"], s["open_reasons"]),
              "- resolved fraction: %.3f" % s["resolved_fraction"]]
        if "episodes_per_min" in s:
            L.append("- episodes per minute: %.2f" % s["episodes_per_min"])
        L.append("- resolved by appearance: not computed (the episode log has no appearance rows; a weight jump alone "
                 "cannot be told from kinematic resolution)")
        if "decisions" in s:
            q = s["decisions"]
            L.append("- decisions: %d, status counts %s; residual ambiguous at decision time: %.3f; mean mass %.4f" % (
                q["n"], q["counts"], q["fraction_residual_ambiguous"], q["mean_mass_at_decision"]))
    for key, label in (("reliability_all", "all branches"), ("reliability_top", "top branch")):
        if key in res:
            r = res[key]
            L += ["", "## Reliability, %s" % label, "", "n=%d, ECE %.4f, Brier %.4f" % (r["n"], r["ece"], r["brier"]), "",
                  "| bin | n | mean weight | fraction correct | 95% CI |", "|---|---|---|---|---|"]
            L += ["| %.1f-%.1f | %d | %.3f | %.3f | %.3f-%.3f |" % (b["lo"], b["hi"], b["n"], b["mean_p"], b["freq"],
                                                                  b["ci_lo"], b["ci_hi"]) for b in r["bins"]]
    if "committed_correct" in res:
        c = res["committed_correct"]
        L += ["", "Committed (top) branch of resolved episodes correct at the last logged frame: %.3f (n=%d)." % (c["fraction"], c["n"])]
    L += ["", "Per-frame truth: a branch is scored on the assignment it made in that frame; episode frames are "
          "correlated, so the reliability CIs are optimistic."]
    L += ["", ] + ["![%s](%s)" % (p, p) for p in pngs]
    return "\n".join(L) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description="Evaluate ambiguity episodes")
    ap.add_argument("--episodes", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--beta", type=float, default=0.5)
    ap.add_argument("--eps", type=float, default=0.05)
    ap.add_argument("--gt")
    ap.add_argument("--detections")
    ap.add_argument("--tracker")
    ap.add_argument("--decisions", help="CSV with a column t (decision times)")
    ap.add_argument("--labels", help="labels.json from `cli label`; decision-relevant event times are used")
    ap.add_argument("--decision-offset", type=float, default=0.0)
    ap.add_argument("--match-gate", type=float, default=0.75)
    ap.add_argument("--pre", type=float, default=2.0, help="[s] window before an episode opens for track identity")
    ap.add_argument("--n-bins", type=int, default=10)
    a = ap.parse_args(argv)
    if os.path.isdir(a.out_dir) and os.listdir(a.out_dir):
        sys.exit("output dir %s exists and is not empty" % a.out_dir)
    eps_ = load_episodes_csv(a.episodes)
    decisions = None
    if a.decisions:
        with open(a.decisions, newline="") as f:
            decisions = [float(r["t"]) for r in csv.DictReader(f)]
    elif a.labels:
        decisions = decisions_from_labels(json.load(open(a.labels)), a.decision_offset)
    truth, t_span = None, None
    if a.gt and a.detections and a.tracker:
        from .detmatch import det_gt_map, match_run
        from .evaluation import EvalConfig, evaluate
        from .io_csv import load_detections_csv, load_gt_csv, load_tracker_csv
        gt = load_gt_csv(a.gt)
        frames = load_detections_csv(a.detections)
        trk = load_tracker_csv(a.tracker)
        dg = det_gt_map(frames, match_run(gt, frames, a.match_gate, 0.1))
        mot = evaluate(gt, trk, EvalConfig(match_thr=a.match_gate)).mot
        ident = track_identities(eps_, trk.times, mot["matches"], a.pre)
        truth = branch_truth_fn(dg, ident)
        t_span = (trk.times[-1] - trk.times[0]) if len(trk.times) > 1 else None
    res = evaluate_episodes(eps_, a.beta, a.eps, truth, t_span, decisions, a.n_bins)
    os.makedirs(a.out_dir, exist_ok=True)
    pngs = []
    if "reliability_all" in res and plot_reliability(res["reliability_all"], res["reliability_top"],
                                                      os.path.join(a.out_dir, "reliability.png")):
        pngs.append("reliability.png")
    if plot_stats(eps_, os.path.join(a.out_dir, "episode_stats.png")):
        pngs.append("episode_stats.png")
    json.dump(res, open(os.path.join(a.out_dir, "episodes.json"), "w"), indent=1, default=lambda o: float(o))
    rep = report_md(res, os.path.basename(a.episodes), pngs)
    open(os.path.join(a.out_dir, "episodes_report.md"), "w").write(rep)
    print(rep)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
