"""Command line entry points (ROS-free).

  python -m scot_bench.cli validate scenario.yaml
  python -m scot_bench.cli label --gt gt.csv --camera camera.csv --scenario scenario.yaml [--out labels.json]
  python -m scot_bench.cli survivability --scenario scene.yaml [--gt gt.csv --t-go T] [--map NAME --maps-root DIR]
        [--d-sample 0.5 --t-max 12 --half-width W --sensitivity]     (no --gt: pre-run from the script; with --gt: post-run)
  python -m scot_bench.cli evaluate --gt gt.csv --tracker tracker.csv [--labels labels.json] [--sigma-a 1.0 --eps 0.05]
  python -m scot_bench.cli calibrate --run-dir RUN [--run-dir ...] --out-dir OUT [...]     (= python -m scot_bench.calibrate)
  python -m scot_bench.cli calibrate-appearance --embeddings emb.csv --out-dir OUT [...]   (= ...calibrate_appearance)
  python -m scot_bench.cli calibrate-motion --gt gt.csv --out-dir OUT [...]               (= python -m scot_bench.calibrate_motion)
  python -m scot_bench.cli episodes --episodes episodes.csv --out-dir OUT [...]            (= python -m scot_bench.episodes)
"""
import argparse
import json

import numpy as np

from . import difficulty, geometry
from .evaluation import EvalConfig, evaluate, summarize_predictive
from .io_csv import load_camera_csv, load_gt_csv, load_tracker_csv
from .labeler import FovParams, label_run, labels_to_dict
from .scenario import load_scenario
from .validator import validate_scenario


def _jsonable(o):
    if isinstance(o, dict):
        return {str(k): _jsonable(v) for k, v in o.items() if k != "matches"}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    return o


def main(argv=None):
    import sys
    args = list(sys.argv[1:] if argv is None else argv)
    if args and args[0] in ("calibrate", "calibrate-appearance", "calibrate-motion", "episodes"):   # tools with their own parsers
        from . import calibrate, calibrate_appearance, calibrate_motion, episodes
        return {"calibrate": calibrate.main, "calibrate-appearance": calibrate_appearance.main,
                "calibrate-motion": calibrate_motion.main, "episodes": episodes.main}[args[0]](args[1:])
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("validate")
    p.add_argument("scenario")
    p = sub.add_parser("label")
    p.add_argument("--gt", required=True)
    p.add_argument("--camera", required=True)
    p.add_argument("--scenario", required=True)
    p.add_argument("--out")
    p = sub.add_parser("survivability")
    p.add_argument("--gt")
    p.add_argument("--scenario", required=True)
    p.add_argument("--t-go", type=float, default=None, help="post-run time origin (absolute, GT clock); default: script clock start found in the GT")
    p.add_argument("--map", default=None, help="Arena map name or dir (default: scene arena.map)")
    p.add_argument("--maps-root", default=None)
    p.add_argument("--half-width", type=float, default=None, help="operating-region half-width W [m] (default: survivability.default_half_width)")
    p.add_argument("--sensitivity", action="store_true")
    p.add_argument("--d-sample", type=float, default=0.5)
    p.add_argument("--t-max", type=float, default=12.0)
    p = sub.add_parser("evaluate")
    p.add_argument("--gt", required=True)
    p.add_argument("--tracker", required=True)
    p.add_argument("--sigma-a", type=float, default=1.0)
    p.add_argument("--eps", type=float, default=0.05)
    p.add_argument("--match-thr", type=float, default=0.5)
    a = ap.parse_args(argv)

    if a.cmd == "validate":
        rep = validate_scenario(load_scenario(a.scenario))
        print(rep)
        return 0 if rep.ok else 1
    if a.cmd == "label":
        scn = load_scenario(a.scenario)
        t, xy, yaw = load_camera_csv(a.camera)
        lab = label_run(load_gt_csv(a.gt), t, xy, yaw, [(o.id, np.array(o.polygon)) for o in scn.occluders],
                        FovParams(scn.camera.h_fov_deg, scn.camera.min_depth, scn.camera.max_depth),
                        {p.id: p.radius for p in scn.pedestrians})
        d = labels_to_dict(lab)
        d["association_difficulty"] = difficulty.association_difficulty(lab)
        s = json.dumps(_jsonable(d), indent=1)
        if a.out:
            open(a.out, "w").write(s)
        else:
            print(s)
        return 0
    if a.cmd == "survivability":
        from . import survivability as sv
        import yaml
        if a.gt is None:
            rep = sv.score_scenario(a.scenario, a.map, a.maps_root, t_max=a.t_max, d_sample=a.d_sample,
                                    half_width=a.half_width, with_sensitivity=a.sensitivity)
        else:
            scn = load_scenario(a.scenario)
            raw = yaml.safe_load(open(a.scenario))
            arena = raw.get("arena", {}) or {}
            off = np.array(arena.get("offset", [0.0, 0.0]), float)
            name = a.map or arena.get("map") or (raw.get("sampled", {}) or {}).get("map")
            omap = sv.load_map(name, a.maps_root) if name else None
            polys = [np.array(o.polygon, float) + off for o in scn.occluders]
            gt = load_gt_csv(a.gt)
            t_go = a.t_go if a.t_go is not None else sv.script_clock_origin(gt)
            rep = sv.score_run(gt, {p.id: p.radius for p in scn.pedestrians}, np.array(scn.robot.start[:2]) + off,
                               np.array(scn.robot.goal[:2]) + off, t_go, sv.static_clearance_fn(omap, polys),
                               scn.robot.radius, a.t_max, a.d_sample, a.half_width, name, a.sensitivity)
        print(json.dumps(_jsonable(rep.to_dict())))
        return 0
    cfg = EvalConfig(match_thr=a.match_thr, sigma_a=a.sigma_a, eps=a.eps)
    res = evaluate(load_gt_csv(a.gt), load_tracker_csv(a.tracker), cfg)
    print(json.dumps(_jsonable({"mot": res.mot, "predictive": summarize_predictive(res.table, cfg)}), indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
