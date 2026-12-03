"""Pilot variant helpers (library), kept for harness/debug/scot_debug_gen.py (debug launcher `gen` mode): the pilot matrix overrides, the variant table
and make_variant (skins, scenario id, `pilot:` block). The pilot generation chain (CLI, queues, seed search, finalize) was deleted in round 3 (2026-12-02);
scenes/pilot_v1 stays as built. Pilot variants: P1 M2_I2_low_S1 distinct, P2 = P1 identical skins, P3 M2_I4_low_S1, P4 M1_I6_mid_S1, P5 M1_I1_low_S1.
"""
import os
for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_k, "1")
import json
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import study_common as C                      # noqa: E402
import make_study_scenes as M                 # noqa: E402

SKIN_TABLE = os.path.join(C.SCOT, "skins", "skin_table.yaml")
# variant -> (study cell, skin mode, copy-of)
VARIANTS = {"P1": ("M2_I2_low_S1", "distinct", None), "P2": ("M2_I2_low_S1", "identical", "P1"), "P3": ("M2_I4_low_S1", "distinct", None),
            "P4": ("M1_I6_mid_S1", "distinct", None), "P5": ("M1_I1_low_S1", "distinct", None)}
PILOT_SEEDS = list(range(1001, 1011))            # pilot range 1001-1010
CALIB_SEEDS = list(range(1011, 1021))            # sim-calibration range 1011-1020
# post_encounter_guard: the sink (route-extension) leg of a pedestrian keeps keep_m = D_ENC 2.0 + 0.5 m from the robot route the robot can still occupy; allowance_s = the robot
# lateness vs nominal measured on the final-code oracle runs of seed 1001 (r-* runs, 10 runs: P1 2.81 2.96 3.79 2.82, P2 2.92 2.76, P5 1.60 3.25 3.59 2.48 s; max 3.79 rounded up to 4.0 s)
OVERRIDES = {"outer_attempts": 8, "i2_force_distinct": True, "job_timeout_s": 900, "anchor_min_s": {"M2": 12.5}, "seeds": PILOT_SEEDS + CALIB_SEEDS,
             "post_encounter_guard": {"keep_m": 2.5, "allowance_s": 4.0},
             "skins": {"status": "final", "pool": None, "similar": {}}}


def skin_pool():
    t = yaml.safe_load(open(SKIN_TABLE))
    return [str(s) for s in t["pool"]]


def resolved_matrix(out, mxpath=None):
    mx = yaml.safe_load(open(mxpath or C.MATRIX_DEFAULT))
    for k, v in OVERRIDES.items():
        mx[k] = v
    mx["skins"] = {"status": "final", "pool": skin_pool(), "similar": {}}
    mx["pilot_variants"] = {k: list(v) for k, v in VARIANTS.items()}
    p = os.path.join(out, "matrix_pilot.yaml")
    os.makedirs(out, exist_ok=True)
    yaml.safe_dump(mx, open(p, "w"), default_flow_style=None, sort_keys=False, width=1 << 30)
    return p


def cell_short(cell):
    return cell.rsplit("_S", 1)[0]          # M2_I2_low_S1 -> M2_I2_low


def sid(variant, seed):
    return "pilot1_%s_%s_s%d" % (variant, cell_short(VARIANTS[variant][0]), seed)


draw_skins = M.draw_skins          # the pilot skin stream (crc32 "pilot_skins", seed); lives in the generator core


def make_variant(base_raw, variant, seed, pool):
    cell, mode, _ = VARIANTS[variant]
    raw = json.loads(json.dumps(base_raw))                              # deep copy (yaml scalars only)
    persons = [p for p in raw["pedestrians"] if "kind" not in p]
    sk = draw_skins(pool, [p["id"] for p in persons], seed, mode)
    for p in persons:
        p["skin"] = sk[p["id"]]
    raw["scenario_id"] = sid(variant, seed)
    st = raw["study"]
    st["variant"], st["cell_base"], st["skin_mode"], st["skins_status"] = variant, cell, mode, "final"
    st["skin_pool"], st["skin_assignment"] = list(pool), {int(k): v for k, v in sk.items()}
    st["seed_role"] = "pilot" if seed in PILOT_SEEDS else "sim_calibration_dev"
    st.setdefault("params", {})["skin_mode"] = mode
    if "skin_pair" in st["params"]:
        st["params"].pop("skin_pair")
    core = [i for i in st["params"].get("design_core_ids", [])]
    if core and st["interaction"] == "I2":
        st["params"]["skin_pair"] = [sk[i] for i in core if i in sk]
    st["params"]["similar_appearance"] = (mode == "identical")
    raw["pilot"] = {"variant": variant, "skin_mode": mode, "seed": int(seed), "seed_role": st["seed_role"], "cell_base": cell, "scenario_id": raw["scenario_id"]}   # copied into every run dir (variant.csv)
    st["repeat_count"] = len(sk) - len(set(sk.values()))              # persons beyond the number of distinct skins used (0 = no repeat; identical: n - 1)
    return raw
