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
  V_PED_MAX  largest scripted pedestrian speed, the constant V_PED_MAX below (1.4 m/s, upper end of the scene generator's speed range;
             owner: the scene generator in src/scot_bench, SPEED_PERSON / SPEED_RANGE)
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


# Largest scripted pedestrian speed [m/s] of the scenes, the upper end of the speed range of the scene generator (src/scot_bench
# study_primitives.SPEED_PERSON = motion_library.SPEED_RANGE = (1.0, 1.4)). One constant here, so this per-run script does not parse generator source;
# change it together with the generator's range.
V_PED_MAX = 1.4


def die(msg):
    print("planner_params.py: " + msg, file=sys.stderr)
    sys.exit(1)


KEYS = ("YAML_VREF", "RISK", "MAXOBS", "VMAX", "ROBOT_R", "OBS_R", "DT", "V_PED_MAX", "R_PED", "MARGIN_DELTA")


def derive(sf, scn):
    """{KEY: value} for the parsed scene yaml ``scn`` and the framework tree ``sf``; exits when a value cannot be found."""
    settings = os.path.join(sf, "src/mpc_planner/mpc_planner_jackalsimulator/config/settings.yaml")
    cfg = yaml.load(open(settings), Loader=yaml.CSafeLoader)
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

    src = open(os.path.join(sf, "src/mpc_planner/solver_generator/solver_model.py")).read()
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

    out["V_PED_MAX"] = V_PED_MAX

    out["R_PED"] = min([float(p["radius"]) for p in scn.get("pedestrians", []) if p.get("radius")] or [0.25])

    sys.path.insert(0, os.path.join(sf, "src/mpc_nav/scripts"))
    import scot_bridge
    out["MARGIN_DELTA"] = repr(scot_bridge.chord_margin(float(out["ROBOT_R"]) + out["R_PED"], float(out["VMAX"]) + out["V_PED_MAX"], float(out["DT"])))

    return out


def shell(out):
    return "\n".join("%s=%s" % (k, shlex.quote(str(out[k]))) for k in KEYS)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sf", required=True)
    ap.add_argument("--scene", required=True)
    a = ap.parse_args()
    print(shell(derive(a.sf, yaml.load(open(a.scene), Loader=yaml.CSafeLoader))))


if __name__ == "__main__":
    main()
