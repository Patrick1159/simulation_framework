#!/usr/bin/env python3
"""render_probe_report.py <run_dir_A> <run_dir_B> ...: table of the gpu_render_probe.sh runs (per camera phase: RTF, image rates, container CPU cores,
GPU util / memory from sampler.csv joined by wall time) and, for the first run as reference, the image difference of the captured frame
(rgb.npy / depth.npy) against every other run: mean abs RGB diff (0-255), depth diff on pixels valid in both (mean / p99 / max, m), validity-mask disagreement."""
import csv, glob, json, os, sys
import numpy as np

def load(d):
    pj = glob.glob(os.path.join(d, "data", "probe_*", "probe.json"))[0]
    res = json.load(open(pj)); od = os.path.dirname(pj)
    with open(os.path.join(d, "sampler.csv")) as f:
        rows = [r for r in csv.DictReader(f) if r.get("gpu_util") not in (None, "")]
    return res, od, rows

def main():
    runs = [(os.path.basename(d.rstrip("/")),) + load(d) for d in sys.argv[1:]]
    print("%-34s %-10s %6s %8s %8s %6s %8s %8s" % ("run", "phase", "RTF", "depth_hz", "rgb_hz", "cores", "gpu_%", "gpu_MiB"))
    for name, res, od, rows in runs:
        base = None
        for ph, v in res["phases"].items():
            sel = [r for r in rows if v["wall_t0"] <= float(r["t_wall"]) <= v["wall_t1"]]
            m = lambda k: float(np.mean([float(r[k]) for r in sel])) if sel else float("nan")
            if base is None: base = m("gpu_mem_mib")
            print("%-34s %-10s %6.3f %8.1f %8.1f %6.2f %8.1f %8.0f" % (name[-34:], ph, v["rtf"], v["depth_hz_wall"], v["rgb_hz_wall"], m("cpu_cores"), m("gpu_util"), m("gpu_mem_mib") - base))
    ref = runs[0]
    r0, d0 = np.load(os.path.join(ref[2], "rgb.npy")).astype(np.float32), np.load(os.path.join(ref[2], "depth.npy"))
    for name, res, od, rows in runs[1:]:
        r1, d1 = np.load(os.path.join(od, "rgb.npy")).astype(np.float32), np.load(os.path.join(od, "depth.npy"))
        v0, v1 = d0 > 0, d1 > 0; both = v0 & v1; dd = np.abs(d0 - d1)[both]
        print("\nimage diff %s vs %s: rgb mean|d|=%.2f/255 (p99 %.0f), mean luma %.1f vs %.1f; depth valid %.3f vs %.3f, mask disagree %.4f; depth |d| mean %.4f m, p99 %.4f, max %.3f, frac<=1cm %.3f"
              % (name, ref[0], np.abs(r0 - r1).mean(), np.percentile(np.abs(r0 - r1), 99), r0.mean(), r1.mean(), v0.mean(), v1.mean(), (v0 != v1).mean(),
                 dd.mean(), np.percentile(dd, 99), dd.max(), (dd <= 0.01).mean()))
main()
