#!/usr/bin/env python3
"""planner_params.py --sf <simulation_framework tree> --scene <scene yaml>: the planner settings arena_scot_run.sh passes to scot_arena.launch,
from the one source each, printed as shell assignments (eval'd by arena_scot_run.sh, copied to the run dir as planner_params.txt):

  YAML_VREF  weights.reference_velocity       src/mpc_planner/mpc_planner_jackalsimulator/config/settings.yaml
  RISK       probabilistic.risk               settings.yaml
  MAXOBS     max_obstacles                    settings.yaml
  ROBOT_R    robot_radius                     settings.yaml (THE robot disc radius)
  OBS_R      obstacle_radius                  settings.yaml
  DT         integrator_step                  settings.yaml
  VMAX       velocity upper bound (index 5 of upper_bound = [a, w, x, y, psi, v, spline]) of ContouringSecondOrderUnicycleModel in
             src/mpc_planner/solver_generator/solver_model.py (regex: the module imports casadi, which the container's venv lacks)
  V_PED_MAX  largest scripted pedestrian speed = max of the upper ends of study_primitives.SPEED_PERSON and motion_library.SPEED_RANGE
             (src/scot_bench; regex on the module-level tuples)
  R_PED      smallest pedestrian radius of the scene (0.25 when none is given)
  MARGIN_DELTA  scot_bridge.chord_margin(ROBOT_R + R_PED, VMAX + V_PED_MAX, DT): the adapter's stage margin (recorded only; the adapter
             derives it itself from the same launch args)

Exit 1 with a message naming the value when any of them cannot be found."""
import argparse
import os
import re
import shlex
import sys

import yaml


def die(msg):
    print("planner_params.py: " + msg, file=sys.stderr)
    sys.exit(1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sf", required=True)
    ap.add_argument("--scene", required=True)
    a = ap.parse_args()
    settings = os.path.join(a.sf, "src/mpc_planner/mpc_planner_jackalsimulator/config/settings.yaml")
    cfg = yaml.safe_load(open(settings))
    out = {}
    for key, path in (("YAML_VREF", ("weights", "reference_velocity")), ("RISK", ("probabilistic", "risk")), ("MAXOBS", ("max_obstacles",)),
                      ("ROBOT_R", ("robot_radius",)), ("OBS_R", ("obstacle_radius",)), ("DT", ("integrator_step",))):
        v = cfg
        for k in path:
            if not isinstance(v, dict) or k not in v:
                die("%s: no %s in %s" % (key, ".".join(path), settings))
            v = v[k]
        if not isinstance(v, (int, float)) or isinstance(v, bool):
            die("%s: %s = %r in %s is not a number" % (key, ".".join(path), v, settings))
        out[key] = v

    src = open(os.path.join(a.sf, "src/mpc_planner/solver_generator/solver_model.py")).read()
    cls = "class ContouringSecondOrderUnicycleModel("
    if cls not in src:
        die("VMAX: no %s in solver_model.py" % cls)
    m = re.search(r"self\.upper_bound = \[([^\]]*)\]", src[src.index(cls):])
    if not m or len(m.group(1).split(",")) < 6:
        die("VMAX: no upper_bound list with >= 6 entries in ContouringSecondOrderUnicycleModel")
    vmax = m.group(1).split(",")[5].strip()
    try:
        float(vmax)
    except ValueError:
        die("VMAX: upper_bound[5] = %r is not a number" % vmax)
    out["VMAX"] = vmax

    sb = os.path.join(a.sf, "src/scot_bench/src/scot_bench/")
    speeds = []
    for f, pat in (("study_primitives.py", r"^SPEED_PERSON = \([^,]*,\s*([0-9.]+)\)"), ("motion_library.py", r"^SPEED_RANGE = \([^,]*,\s*([0-9.]+)\)")):
        m = re.search(pat, open(sb + f).read(), re.M)
        if not m:
            die("V_PED_MAX: no match of %r in %s" % (pat, sb + f))
        speeds.append(float(m.group(1)))
    out["V_PED_MAX"] = max(speeds)

    scn = yaml.safe_load(open(a.scene))
    out["R_PED"] = min([float(p["radius"]) for p in scn.get("pedestrians", []) if p.get("radius")] or [0.25])

    sys.path.insert(0, os.path.join(a.sf, "src/mpc_nav/scripts"))
    import scot_bridge
    out["MARGIN_DELTA"] = repr(scot_bridge.chord_margin(float(out["ROBOT_R"]) + out["R_PED"], float(out["VMAX"]) + out["V_PED_MAX"], float(out["DT"])))

    for k in ("YAML_VREF", "RISK", "MAXOBS", "VMAX", "ROBOT_R", "OBS_R", "DT", "V_PED_MAX", "R_PED", "MARGIN_DELTA"):
        print("%s=%s" % (k, shlex.quote(str(out[k]))))


if __name__ == "__main__":
    main()
