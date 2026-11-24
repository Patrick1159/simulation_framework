"""Skin variant tool: edit the diffuse colour of named materials in a COLLADA (.dae) pedestrian
skin to reach a target CIELAB delta E from the base skin.

Arena's SKIN_man_*_shirt.dae have no textures; skins differ only by material diffuse colours, so
this is a complete appearance dose knob (mesh/skeleton/animation bytes stay untouched: only the
numbers inside the matched <diffuse><color> elements are rewritten).

Colour assumptions: COLLADA colour values are treated as sRGB in [0,1] (this is what Gazebo/OGRE
renders without gamma conversion; verify on rendered frames). Channels outside [0,1] (the stock
jeans material has 1.5) are clipped to [0,1] before computing delta E, assuming the renderer
clamps; the table records whether the base colour was clipped. Delta E is CIE76 or CIEDE2000
(default), D65 white. Parsing is regex-based on purpose (no XML entity expansion).

CLI: python -m scot_bench.skin_variants base.dae --material sweater --material jeans \
         --de 5 10 20 --out out_dir
"""
import argparse
import csv
import math
import os
import re
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

_WHITE = np.array([0.95047, 1.0, 1.08883])
_M = np.array([[0.4124564, 0.3575761, 0.1804375],
               [0.2126729, 0.7151522, 0.0721750],
               [0.0193339, 0.1191920, 0.9503041]])


# --------------------------------------------------------------- colour science
def _lin(c):
    c = np.asarray(c, float)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def _unlin(c):
    c = np.asarray(c, float)
    return np.where(c <= 0.0031308, 12.92 * c, 1.055 * np.sign(c) * np.abs(c) ** (1 / 2.4) - 0.055)


def srgb_to_lab(rgb) -> np.ndarray:
    xyz = _M @ _lin(rgb) / _WHITE
    f = np.where(xyz > (6 / 29) ** 3, np.cbrt(xyz), xyz / (3 * (6 / 29) ** 2) + 4 / 29)
    return np.array([116 * f[1] - 16, 500 * (f[0] - f[1]), 200 * (f[1] - f[2])])


def lab_to_srgb(lab) -> np.ndarray:
    """Unclipped sRGB (values outside [0,1] mean out of gamut)."""
    fy = (lab[0] + 16) / 116
    f = np.array([fy + lab[1] / 500, fy, fy - lab[2] / 200])
    xyz = np.where(f > 6 / 29, f ** 3, 3 * (6 / 29) ** 2 * (f - 4 / 29)) * _WHITE
    return _unlin(np.linalg.solve(_M, xyz))


def delta_e76(l1, l2) -> float:
    return float(np.linalg.norm(np.asarray(l1) - np.asarray(l2)))


def delta_e2000(l1, l2) -> float:
    """CIEDE2000 (Sharma, Wu, Dalal 2005)."""
    L1, a1, b1 = [float(v) for v in l1]
    L2, a2, b2 = [float(v) for v in l2]
    C1, C2 = math.hypot(a1, b1), math.hypot(a2, b2)
    Cb = (C1 + C2) / 2
    G = 0.5 * (1 - math.sqrt(Cb ** 7 / (Cb ** 7 + 25 ** 7)))
    a1p, a2p = (1 + G) * a1, (1 + G) * a2
    C1p, C2p = math.hypot(a1p, b1), math.hypot(a2p, b2)
    h1p = math.degrees(math.atan2(b1, a1p)) % 360 if C1p else 0.0
    h2p = math.degrees(math.atan2(b2, a2p)) % 360 if C2p else 0.0
    dLp, dCp = L2 - L1, C2p - C1p
    if C1p * C2p == 0:
        dhp = 0.0
    else:
        dhp = h2p - h1p
        if dhp > 180:
            dhp -= 360
        elif dhp < -180:
            dhp += 360
    dHp = 2 * math.sqrt(C1p * C2p) * math.sin(math.radians(dhp) / 2)
    Lbp, Cbp = (L1 + L2) / 2, (C1p + C2p) / 2
    if C1p * C2p == 0:
        hbp = h1p + h2p
    elif abs(h1p - h2p) <= 180:
        hbp = (h1p + h2p) / 2
    else:
        hbp = (h1p + h2p + 360) / 2 if h1p + h2p < 360 else (h1p + h2p - 360) / 2
    T = (1 - 0.17 * math.cos(math.radians(hbp - 30)) + 0.24 * math.cos(math.radians(2 * hbp))
         + 0.32 * math.cos(math.radians(3 * hbp + 6)) - 0.20 * math.cos(math.radians(4 * hbp - 63)))
    dth = 30 * math.exp(-(((hbp - 275) / 25) ** 2))
    Rc = 2 * math.sqrt(Cbp ** 7 / (Cbp ** 7 + 25 ** 7))
    Sl = 1 + 0.015 * (Lbp - 50) ** 2 / math.sqrt(20 + (Lbp - 50) ** 2)
    Sc, Sh = 1 + 0.045 * Cbp, 1 + 0.015 * Cbp * T
    Rt = -math.sin(math.radians(2 * dth)) * Rc
    return math.sqrt((dLp / Sl) ** 2 + (dCp / Sc) ** 2 + (dHp / Sh) ** 2 + Rt * (dCp / Sc) * (dHp / Sh))


METRICS = {"de76": delta_e76, "de2000": delta_e2000}


def _in_gamut(rgb, tol=1e-9) -> bool:
    return bool(np.all(rgb >= -tol) and np.all(rgb <= 1 + tol))


def _bisect_param(fn_dE, grid, target):
    """First crossing of fn_dE over increasing grid reaching target, then bisection."""
    vals = [fn_dE(g) for g in grid]
    for i in range(1, len(grid)):
        if vals[i] >= target:
            lo, hi = grid[i - 1], grid[i]
            for _ in range(60):
                mid = 0.5 * (lo + hi)
                if fn_dE(mid) >= target:
                    hi = mid
                else:
                    lo = mid
            return 0.5 * (lo + hi)
    return None


def find_variant(rgb, target_de: float, metric: str = "de2000", direction: str = "auto") -> np.ndarray:
    """New sRGB colour at CIELAB distance ``target_de`` from ``rgb``.
    direction 'hue': rotate the hue angle at constant L*, C* (smallest rotation, either sign);
    'lightness': change L* only; 'auto': hue, falling back to lightness (grey colours, gamut)."""
    if target_de <= 0:
        return np.asarray(rgb, float).copy()
    de = METRICS[metric]
    lab0 = srgb_to_lab(rgb)
    L, a, b = lab0
    C, h = math.hypot(a, b), math.atan2(b, a)
    cands = []

    def hue_fn(sign):
        return lambda th: de(lab0, [L, C * math.cos(h + sign * th), C * math.sin(h + sign * th)])

    def hue_lab(sign, th):
        return [L, C * math.cos(h + sign * th), C * math.sin(h + sign * th)]

    def light_fn(sign):
        return lambda d: de(lab0, [L + sign * d, a, b])

    if direction in ("hue", "auto") and C > 1.0:
        for sign in (1, -1):
            th = _bisect_param(hue_fn(sign), np.linspace(0, math.pi, 361), target_de)
            if th is not None:
                rgb_new = lab_to_srgb(hue_lab(sign, th))
                if _in_gamut(rgb_new):
                    cands.append((th, rgb_new))
    if not cands and direction in ("lightness", "auto"):
        for sign in (1, -1):
            d = _bisect_param(light_fn(sign), np.linspace(0, 100, 401), target_de)
            if d is not None:
                rgb_new = lab_to_srgb([L + sign * d, a, b])
                if 0 <= L + sign * d <= 100 and _in_gamut(rgb_new):
                    cands.append((d, rgb_new))
    if not cands:
        raise ValueError("no in-gamut colour at delta E %.2f from rgb %s (metric %s, direction %s)"
                         % (target_de, np.round(rgb, 3), metric, direction))
    return np.clip(min(cands, key=lambda c: c[0])[1], 0.0, 1.0)


# --------------------------------------------------------------- COLLADA text handling
_MAT_RE = re.compile(r"<material\b([^>]*)>\s*<instance_effect\s+url=\"#([^\"]+)\"", re.S)
_ATTR_RE = re.compile(r"(\w+)=\"([^\"]*)\"")
_EFFECT_RE = re.compile(r"<effect\b[^>]*\bid=\"([^\"]+)\"[^>]*>(.*?)</effect>", re.S)
_DIFFUSE_RE = re.compile(r"(<diffuse>\s*<color(?:\s[^>]*)?>)([^<]+)(</color>)", re.S)


def list_materials(text: str) -> Dict[str, dict]:
    """name -> dict(id, name, effect_id, rgba (list of 4 floats) or None if no plain diffuse colour)."""
    effects = {m.group(1): m.group(2) for m in _EFFECT_RE.finditer(text)}
    out = {}
    for m in _MAT_RE.finditer(text):
        attrs = dict(_ATTR_RE.findall(m.group(1)))
        eff = m.group(2)
        dm = _DIFFUSE_RE.search(effects.get(eff, ""))
        rgba = [float(v) for v in dm.group(2).split()] if dm else None
        name = attrs.get("name", attrs.get("id", ""))
        out[name] = {"id": attrs.get("id", ""), "name": name, "effect_id": eff, "rgba": rgba}
    return out


def match_materials(mats: Dict[str, dict], wanted: Sequence[str]) -> List[dict]:
    out = []
    for w in wanted:
        exact = [m for m in mats.values() if w.lower() in (m["name"].lower(), m["id"].lower())]
        hits = exact or [m for m in mats.values() if w.lower() in m["name"].lower() or w.lower() in m["id"].lower()]
        if not hits:
            raise KeyError("material '%s' not found; available: %s" % (w, sorted(mats)))
        out += [h for h in hits if h not in out]
    for m in out:
        if m["rgba"] is None:
            raise ValueError("material %s has no plain diffuse colour (textured?)" % m["name"])
    return out


def set_diffuse(text: str, effect_id: str, rgb: Sequence[float]) -> str:
    """Rewrite r,g,b of the diffuse colour of ``effect_id`` (alpha and all other text unchanged)."""
    for m in _EFFECT_RE.finditer(text):
        if m.group(1) != effect_id:
            continue
        body = m.group(2)
        dm = _DIFFUSE_RE.search(body)
        if not dm:
            raise ValueError("effect %s has no plain diffuse colour" % effect_id)
        vals = dm.group(2).split()
        new = "%.6f %.6f %.6f" % tuple(float(v) for v in rgb)
        if len(vals) > 3:
            new += " " + " ".join(vals[3:])
        nb = body[:dm.start(2)] + new + body[dm.end(2):]
        return text[:m.start(2)] + nb + text[m.end(2):]
    raise KeyError("effect %s not found" % effect_id)


def effective_rgb(rgba: Sequence[float]) -> np.ndarray:
    """Colour as displayed under the clamping assumption."""
    return np.clip(np.asarray(rgba[:3], float), 0.0, 1.0)


def delta_e_between(text_a: str, text_b: str, materials: Optional[Sequence[str]] = None,
                    metric: str = "de2000") -> Dict[str, float]:
    """Per-material delta E between two skins (materials present in both with plain diffuse)."""
    ma, mb = list_materials(text_a), list_materials(text_b)
    names = list(materials) if materials else [n for n in ma if n in mb]
    out = {}
    for n in names:
        if n in ma and n in mb and ma[n]["rgba"] and mb[n]["rgba"]:
            out[n] = METRICS[metric](srgb_to_lab(effective_rgb(ma[n]["rgba"])), srgb_to_lab(effective_rgb(mb[n]["rgba"])))
    return out


def skin_delta_e(text_a: str, text_b: str, materials: Optional[Sequence[str]] = None, metric: str = "de2000") -> float:
    """Single skin-level number: max over (selected) materials of the per-material delta E."""
    d = delta_e_between(text_a, text_b, materials, metric)
    return max(d.values()) if d else float("nan")


def make_variants(base_path: str, materials: Sequence[str], targets: Sequence[float], out_dir: str,
                  metric: str = "de2000", direction: str = "auto") -> List[dict]:
    with open(base_path) as f:
        base = f.read()
    mats = match_materials(list_materials(base), materials)
    stem = os.path.splitext(os.path.basename(base_path))[0]
    os.makedirs(out_dir, exist_ok=True)
    rows = []
    for tgt in targets:
        text = base
        new_rgbs = {}
        for m in mats:
            new = find_variant(effective_rgb(m["rgba"]), tgt, metric, direction)
            text = set_diffuse(text, m["effect_id"], new)
            new_rgbs[m["name"]] = new
        fname = "%s_dE%s.dae" % (stem, ("%g" % tgt).replace(".", "p"))
        with open(os.path.join(out_dir, fname), "w") as f:
            f.write(text)
        written = {n: v["rgba"] for n, v in list_materials(text).items()}
        for m in mats:  # achieved values re-read from the written file
            l0 = srgb_to_lab(effective_rgb(m["rgba"]))
            l1 = srgb_to_lab(effective_rgb(written[m["name"]]))
            rows.append({"variant_file": fname, "material": m["name"], "effect_id": m["effect_id"],
                         "base_rgb": " ".join("%.6f" % v for v in m["rgba"][:3]),
                         "new_rgb": " ".join("%.6f" % v for v in written[m["name"]][:3]),
                         "base_clipped": bool(np.any(np.asarray(m["rgba"][:3]) != effective_rgb(m["rgba"]))),
                         "target_dE": tgt, "metric": metric, "direction": direction,
                         "dE76": delta_e76(l0, l1), "dE2000": delta_e2000(l0, l1)})
    with open(os.path.join(out_dir, "%s_delta_e_table.csv" % stem), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("base")
    ap.add_argument("--material", action="append", required=True, help="material name (repeatable)")
    ap.add_argument("--de", type=float, nargs="+", required=True, help="target delta E values")
    ap.add_argument("--out", required=True)
    ap.add_argument("--metric", default="de2000", choices=sorted(METRICS))
    ap.add_argument("--direction", default="auto", choices=["auto", "hue", "lightness"])
    a = ap.parse_args(argv)
    for r in make_variants(a.base, a.material, a.de, a.out, a.metric, a.direction):
        print("%-28s %-10s target %5.1f  dE76 %6.2f  dE2000 %6.2f" % (r["variant_file"], r["material"], r["target_dE"], r["dE76"], r["dE2000"]))


if __name__ == "__main__":
    main()
