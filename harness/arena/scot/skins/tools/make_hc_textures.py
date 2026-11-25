#!/usr/bin/env python3
"""make_hc_textures.py: generator of the high-contrast clothing textures of the SCOT pedestrian skins (2026-11-25, spec .planning/2026-11-25-hc-skins/spec.md).

Why: SCOT tracks image points (Shi-Tomasi + KLT) inside the person mask. The stock Arena pedestrians are flat-coloured or low-contrast, far less textured than real clothing
(.planning/2026-11-23-arena-difficulty/sim_texture_check.md). Every texture here is generated from numpy / PIL only (no third-party image enters the result except the
structure of the HuNav / Luca diffuse atlases, which is kept as shading detail), so the textures are licence clean (self-made).

Design rules (all lengths are PHYSICAL, converted to texels with `tpm` = texels per metre measured from the mesh UV map):
  * realistic clothing motifs: irregular tartan / plaid, chalk stripes, colour-block patchwork, chevrons, prints (dots, stars, lettering), denim wash and stitching;
  * feature size 4-18 cm = 5-10 px at 5 m with the robot camera (fx 337: 1 m = 67 px at 5 m);
  * NOT periodic: band widths, spacings and positions are drawn from a seeded rng over the whole atlas, so no spatial frequency repeats (KLT aliases on periodic texture);
  * 2-D structure (crossings, block corners, chevron apexes) rather than pure 1-D stripes, because Shi-Tomasi needs corners;
  * distinct skins use distinct base colours and motifs.
Public API: RECIPES (skin id -> recipe), make_flat_pair(skin_id) for the man_* / actor1 family (sweater + jeans PNG), process_atlas(skin_id, png_in, png_out, tpm) for the
HuNav / Luca clothing atlases, uv_density(dae, material) for tpm. Everything is deterministic (seed per skin id).
"""
import os
import re
import zlib

import numpy as np
from PIL import Image, ImageDraw, ImageFont

# ----------------------------------------------------------------------------------------------------------------------------------------------------------- helpers


def C(h):
    h = h.lstrip("#")
    return np.array([int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4)], np.float32)


def seed_of(name, salt=0):
    return zlib.crc32(("hc_skin_" + name).encode()) ^ salt


def gauss_noise(S, sigma, rng):
    """unit-variance smooth noise, S x S (FFT gaussian, wrap-around is irrelevant: the atlas is not tiled)"""
    n = rng.standard_normal((S, S)).astype(np.float32)
    fx = np.fft.fftfreq(S)[None, :]
    fy = np.fft.fftfreq(S)[:, None]
    g = np.exp(-2 * (np.pi * sigma) ** 2 * (fx ** 2 + fy ** 2))
    o = np.fft.ifft2(np.fft.fft2(n) * g).real
    return (o / (o.std() + 1e-9)).astype(np.float32)


def smoothstep(x, a, b):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def band_idx(n, tpm, rng, w_cm, k):
    """index (0..k-1) of the random band every one of n texels belongs to; band widths uniform in w_cm (physical), consecutive bands differ"""
    out = np.zeros(n, np.int32)
    i, last = 0, -1
    while i < n:
        w = max(1, int(rng.uniform(*w_cm) * tpm / 100.0))
        c = int(rng.integers(k))
        while k > 1 and c == last:
            c = int(rng.integers(k))
        out[i:i + w] = c
        i += w
        last = c
    return out


def plaid(S, tpm, rng, ground, cols, w_cm=(4, 14), p_ground=0.35):
    """irregular tartan: warp and weft bands of random width and colour from `cols` (or the ground colour with probability p_ground), multiplied where they cross"""
    k = len(cols) + 1
    pal = np.vstack([ground[None], np.array(cols, np.float32)])

    ih, iv = band_idx(S, tpm, rng, w_cm, k), band_idx(S, tpm, rng, w_cm, k)
    # bias towards ground bands so the check keeps its base colour: re-map a share of the bands to the ground index
    for idx in (ih, iv):
        starts = np.flatnonzero(np.r_[True, idx[1:] != idx[:-1]])
        for s0, s1 in zip(starts, np.r_[starts[1:], len(idx)]):
            if rng.random() < p_ground:
                idx[s0:s1] = 0
    H = pal[ih][:, None, :]
    V = pal[iv][None, :, :]
    gh, gv = (ih == 0)[:, None, None], (iv == 0)[None, :, None]
    # ground over a band = the band colour; two different bands crossing = their mean, darkened (woven tartan look)
    out = np.where(gh, V, np.where(gv, H, 0.85 * 0.5 * (H + V)))
    return np.clip(out, 0, 1).astype(np.float32)


def stripes_chalk(S, tpm, rng, ground, line, w_cm=(6, 16), line_cm=(1.2, 2.2), vertical=True):
    """irregular chalk / pin stripes: thin lines at random spacing (never uniform)"""
    out = np.broadcast_to(ground, (S, S, 3)).copy()
    x = 0
    while x < S:
        x += int(rng.uniform(*w_cm) * tpm / 100.0)
        w = max(2, int(rng.uniform(*line_cm) * tpm / 100.0))
        col = line * rng.uniform(0.8, 1.0)
        if vertical:
            out[:, x:x + w] = col
        else:
            out[x:x + w, :] = col
    return out


def tri(x):
    return 2 * np.abs(x - np.floor(x + 0.5)) * 2 - 1   # triangle wave in [-1, 1], period 1


def chevron(S, tpm, rng, cols, w_cm=(3, 9), period_cm=(14, 24), amp_cm=(4, 8)):
    """zigzag bands: u = x + amp * tri(y / period); band colours random along u (apexes are strong corners)"""
    period = rng.uniform(*period_cm) * tpm / 100.0
    amp = rng.uniform(*amp_cm) * tpm / 100.0
    k = len(cols)
    pal = np.array(cols, np.float32)
    idx = band_idx(S + int(2 * amp) + 4, tpm, rng, w_cm, k)
    y = np.arange(S, dtype=np.float32)[:, None]
    x = np.arange(S, dtype=np.float32)[None, :]
    u = (x + amp * tri(y / period) + amp + 1).astype(np.int32)
    return pal[idx[u]]


def blocks(S, tpm, rng, canvas, palette, per_m2=22, size_cm=(5, 20), rot=0.35):
    """colour-block patchwork: random rectangles (some rotated) of 5-20 cm in `palette` drawn over `canvas` (S x S x 3 float)"""
    im = Image.fromarray((np.clip(canvas, 0, 1) * 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    n = int(per_m2 * (S / tpm) ** 2)
    for _ in range(n):
        cx, cy = rng.uniform(0, S, 2)
        w, h = rng.uniform(*size_cm, 2) * tpm / 100.0
        a = rng.uniform(-0.6, 0.6) if rng.random() < rot else 0.0
        ca, sa = np.cos(a), np.sin(a)
        pts = [(cx + ca * dx - sa * dy, cy + sa * dx + ca * dy) for dx, dy in ((-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2))]
        c = palette[int(rng.integers(len(palette)))] * rng.uniform(0.85, 1.1)
        d.polygon(pts, fill=tuple(int(v) for v in np.clip(c, 0, 1) * 255))
    return np.asarray(im, np.float32) / 255.0


def shapes(S, tpm, rng, canvas, palette, per_m2=30, r_cm=(2.0, 5.5), star_p=0.4):
    """print: scattered dots and 5-point stars of 2-5 cm radius (random positions, radii and colours)"""
    im = Image.fromarray((np.clip(canvas, 0, 1) * 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    n = int(per_m2 * (S / tpm) ** 2)
    for _ in range(n):
        cx, cy = rng.uniform(0, S, 2)
        r = rng.uniform(*r_cm) * tpm / 100.0
        c = tuple(int(v) for v in np.clip(palette[int(rng.integers(len(palette)))] * rng.uniform(0.9, 1.05), 0, 1) * 255)
        if rng.random() < star_p:
            a0 = rng.uniform(0, 6.28)
            pts = [(cx + (r if i % 2 == 0 else 0.45 * r) * np.cos(a0 + i * np.pi / 5), cy + (r if i % 2 == 0 else 0.45 * r) * np.sin(a0 + i * np.pi / 5)) for i in range(10)]
            d.polygon(pts, fill=c)
        else:
            d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=c)
    return np.asarray(im, np.float32) / 255.0


def _font(px):
    try:
        import matplotlib
        return ImageFont.truetype(os.path.join(os.path.dirname(matplotlib.__file__), "mpl-data", "fonts", "ttf", "DejaVuSans-Bold.ttf"), px)
    except Exception:  # noqa: BLE001
        return ImageFont.load_default()


def lettering(S, tpm, rng, canvas, color, per_m2=3.0, h_cm=(8, 16), words=("NOVA", "RUN 07", "CITY", "SPORT", "24", "ALPHA", "KX", "WEST", "TEAM", "B52")):
    """print: bold lettering / numbers of 8-16 cm height at random places, slightly rotated"""
    base = Image.fromarray((np.clip(canvas, 0, 1) * 255).astype(np.uint8)).convert("RGBA")
    n = int(per_m2 * (S / tpm) ** 2)
    for _ in range(n):
        txt = words[int(rng.integers(len(words)))]
        px = max(8, int(rng.uniform(*h_cm) * tpm / 100.0))
        f = _font(px)
        L = Image.new("RGBA", (px * (len(txt) + 1), int(px * 1.6)), (0, 0, 0, 0))
        ImageDraw.Draw(L).text((px // 4, 0), txt, font=f, fill=tuple(int(v) for v in np.clip(color * rng.uniform(0.9, 1.0), 0, 1) * 255) + (255,))
        L = L.rotate(rng.uniform(-18, 18), expand=True, resample=Image.BICUBIC)
        base.alpha_composite(L, (int(rng.uniform(0, S - L.width)), int(rng.uniform(0, S - L.height))))
    return np.asarray(base.convert("RGB"), np.float32) / 255.0


def denim(S, tpm, rng, base, fade=0.5, stitch=C("#d8b060"), n_seams=14):
    """denim: large contrast-rich wash (light fade patches + dark wear), seam and stitch lines, random pocket-like rectangles outlined by stitches"""
    n1 = gauss_noise(S, 0.10 * tpm, rng)
    n2 = gauss_noise(S, 0.030 * tpm, rng)
    light = smoothstep(n1 + 0.45 * n2, 0.15, 0.75)[..., None]
    dark = smoothstep(-n1 + 0.45 * n2, 0.55, 1.1)[..., None]
    out = base[None, None, :] * (1 - 0.55 * dark) * (1 - light) + (base[None, None, :] * 0.4 + 0.6 * np.array([0.78, 0.84, 0.95], np.float32)) * light
    out = out * (1 - 0.0) + 0 * light
    im = Image.fromarray((np.clip(out, 0, 1) * 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    w = max(2, int(0.8 * tpm / 100.0))
    sc = tuple(int(v * 255) for v in stitch)
    for _ in range(n_seams):                       # dashed stitch lines (random orientation 0 / 90 deg, random dash length)
        if rng.random() < 0.5:
            y = int(rng.uniform(0, S)); x = int(rng.uniform(0, S * 0.6)); L = int(rng.uniform(0.2, 0.6) * S)
            dash = max(3, int(rng.uniform(1.5, 2.8) * tpm / 100.0))
            for xx in range(x, min(S, x + L), 2 * dash):
                d.rectangle((xx, y, xx + dash, y + w), fill=sc)
        else:
            x = int(rng.uniform(0, S)); y = int(rng.uniform(0, S * 0.6)); L = int(rng.uniform(0.2, 0.6) * S)
            dash = max(3, int(rng.uniform(1.5, 2.8) * tpm / 100.0))
            for yy in range(y, min(S, y + L), 2 * dash):
                d.rectangle((x, yy, x + w, yy + dash), fill=sc)
    for _ in range(max(1, int(1.2 * (S / tpm) ** 2))):   # patch pockets: darker or lighter rectangle with stitched border
        cx, cy = rng.uniform(0, S, 2); pw, ph = rng.uniform(10, 22, 2) * tpm / 100.0
        col = np.clip(base * rng.choice([0.5, 1.6]), 0, 1)
        d.rectangle((cx - pw / 2, cy - ph / 2, cx + pw / 2, cy + ph / 2), fill=tuple(int(v * 255) for v in col), outline=sc, width=w)
    return np.asarray(im, np.float32) / 255.0


# ----------------------------------------------------------------------------------------------------------------------------------------------------------- flat family
# man_blue / man_green / man_red / actor1 (moonwalk.dae) share one mesh and UV map: material names "sweater-*" and "jeans-*".
# tpm: the sweater / jeans UV maps have a median 0.93 / 0.82 uv per metre (tools/uvstat, measured), 1024 px textures -> about 950 / 840 texels per metre.
TPM_SWEATER, TPM_JEANS, S_FLAT = 950.0, 840.0, 1024


def sweater_actor1(S, tpm, rng):      # red / black buffalo check with cream accent bands and lettering
    g = C("#9e1b1b")
    t = plaid(S, tpm, rng, g, [C("#151515"), C("#e9dcc0"), C("#5a0d0d")], w_cm=(5, 13), p_ground=0.3)
    return lettering(S, tpm, rng, t, C("#f2ead8"), per_m2=1.5)


def jeans_actor1(S, tpm, rng):        # indigo denim
    return denim(S, tpm, rng, C("#1f3f8a"))


def sweater_man_blue(S, tpm, rng):    # royal blue + white window-pane check, chevron panels
    g = C("#1d4fc4")
    t = plaid(S, tpm, rng, g, [C("#f4f6fb"), C("#0a1f5c"), C("#f4f6fb")], w_cm=(4, 11), p_ground=0.4)
    return blocks(S, tpm, rng, t, [C("#0a1f5c"), C("#f4f6fb"), C("#e4572e")], per_m2=8, size_cm=(6, 14), rot=0.0)


def jeans_man_blue(S, tpm, rng):      # stone-wash light chinos: tan with contrast-rich cargo patches
    t = denim(S, tpm, rng, C("#a9895a"), stitch=C("#4a3a22"))
    return t


def sweater_man_green(S, tpm, rng):   # forest green with mustard / white irregular chevron bands and dot print
    g = C("#1f6b2c")
    t = chevron(S, tpm, rng, [g, C("#e8b923"), g, C("#f2f2e8"), C("#0f3d17")], w_cm=(3, 9))
    return shapes(S, tpm, rng, t, [C("#f2f2e8"), C("#e8b923")], per_m2=10, r_cm=(1.5, 3.5), star_p=0.2)


def jeans_man_green(S, tpm, rng):     # black washed denim with heavy fade
    return denim(S, tpm, rng, C("#16181d"), stitch=C("#c9c9c9"))


FLAT = {   # skin id (skins_src.yaml `id`) -> (sweater fn, jeans fn)
    "actor1": (sweater_actor1, jeans_actor1),
    "man_blue": (sweater_man_blue, jeans_man_blue),
    "man_green": (sweater_man_green, jeans_man_green),
}


def make_flat_pair(skin_id):
    """(sweater RGB uint8 array, jeans RGB uint8 array) for a flat-family skin"""
    fs, fj = FLAT[skin_id]
    a = fs(S_FLAT, TPM_SWEATER, np.random.default_rng(seed_of(skin_id, 1)))
    b = fj(S_FLAT, TPM_JEANS, np.random.default_rng(seed_of(skin_id, 2)))
    return (np.clip(a, 0, 1) * 255 + 0.5).astype(np.uint8), (np.clip(b, 0, 1) * 255 + 0.5).astype(np.uint8)


# ----------------------------------------------------------------------------------------------------------------------------------------------------------- atlas skins
def luma(a):
    return a[..., 0] * 0.299 + a[..., 1] * 0.587 + a[..., 2] * 0.114


def blur(a, sigma):
    """gaussian blur of an (S, S[, 3]) float array via FFT"""
    S0, S1 = a.shape[:2]
    fx = np.fft.fftfreq(S1)[None, :]
    fy = np.fft.fftfreq(S0)[:, None]
    g = np.exp(-2 * (np.pi * sigma) ** 2 * (fx ** 2 + fy ** 2))
    if a.ndim == 2:
        return np.fft.ifft2(np.fft.fft2(a) * g).real.astype(np.float32)
    return np.stack([np.fft.ifft2(np.fft.fft2(a[..., c]) * g).real for c in range(a.shape[2])], -1).astype(np.float32)


def rect_mask(S, rects):
    m = np.zeros((S, S), bool)
    for x0, y0, x1, y1 in rects:
        m[int(y0 * S):int(y1 * S), int(x0 * S):int(x1 * S)] = True
    return m


def islands(rgba):
    """label the UV islands of an atlas (foreground = alpha > 0 and not near-black background), returns (labels, n)"""
    from scipy import ndimage as ndi
    a = np.asarray(rgba, np.float32) / 255.0
    fg = (a[..., 3] > 0.5) & (a[..., :3].max(-1) > 0.06) if a.shape[-1] == 4 else (a[..., :3].max(-1) > 0.06)
    fg = ndi.binary_closing(fg, iterations=3)
    return ndi.label(fg)


def clothing_mask_luca(img):
    """per-pixel split of a Luca atlas: skin = R > G > B ratios of a skin tone (0.55 < G/R < 0.92, 0.35 < B/R < 0.88, V > 0.30); hair / shoes / belts = dark and unsaturated
    (V < 0.35 and S < 0.25); everything else that is foreground is clothing. Specks (eyes, buttons, logos, < 0.4 % of the atlas) are dropped, edges are opened by 2 px."""
    from scipy import ndimage as ndi
    a = np.asarray(img, np.float32)
    fg = (a[..., 3] > 127) & (a[..., :3].max(-1) > 0.06 * 255) if a.shape[-1] == 4 else (a[..., :3].max(-1) > 0.06 * 255)
    a = a[..., :3] / 255.0
    r, g, b = a[..., 0] + 1e-4, a[..., 1], a[..., 2]
    v = a.max(-1)
    s = (v - a.min(-1)) / (v + 1e-4)
    skin = (g / r > 0.55) & (g / r < 0.92) & (b / r > 0.35) & (b / r < 0.88) & (v > 0.30)
    dark = (v < 0.35) & (s < 0.25)
    m = fg & ~skin & ~dark
    m = ndi.binary_opening(m, iterations=2)
    lab, n = ndi.label(m)
    if n:
        sizes = ndi.sum(m, lab, range(1, n + 1))
        keep = np.isin(lab, 1 + np.flatnonzero(sizes > 0.004 * m.size))
        m = keep
    return m


def enhance(a, mask, tpm):
    """contrast-enhance the existing diffuse image: percentile stretch of the masked luma to [0.12, 0.95] (lifts the dark suits) and an unsharp mask at the 3 cm scale"""
    lo, hi = np.percentile(luma(a)[mask], [2, 98]) if mask.any() else (0.0, 1.0)
    g = np.clip((a - lo) / max(hi - lo, 0.05), 0, 1) ** 0.75
    sharp = g + 1.2 * (g - blur(g, 0.03 * tpm))
    return np.clip(0.12 + 0.83 * sharp, 0, 1)


def apply_pattern(enh, pat, mask, tpm, mix=0.88):
    """pattern * (existing shading detail): the pattern sets colour and contrast, the enhanced original contributes seams, folds, wash and logos as local luma ratio"""
    L = luma(enh)
    det = np.clip(L / (blur(L, 0.12 * tpm) + 0.05), 0.55, 1.6)[..., None]
    new = np.clip(pat * det ** 0.7, 0, 1)
    m = (mask.astype(np.float32) * mix)[..., None]
    return enh * (1 - m) + new * m


def _atlas_recipes():
    R = {}

    def casual(S, tpm, rng):     # shirt: orange / cream / dark-teal irregular plaid; jeans: dark denim, strong wash
        sh = plaid(S, tpm, rng, C("#c8641c"), [C("#f3e9d2"), C("#1c2f3a"), C("#7a3510")], w_cm=(4, 12), p_ground=0.3)
        jn = denim(S, tpm, rng, C("#233a63"))
        return sh, jn
    R["hunav_casual_man"] = dict(fn=casual, shirt=[(0, 0, 0.34, 1), (0.55, 0, 1, 1)], jeans=[(0.34, 0, 0.55, 1)], tex="male_casualsuit01_diffuse.png")

    def elegant(S, tpm, rng):    # charcoal suit with irregular chalk stripes and a patchwork tie/handkerchief colour
        sh = stripes_chalk(S, tpm, rng, C("#2c3340"), C("#d9dce3"), w_cm=(5, 11))
        sh = blocks(S, tpm, rng, sh, [C("#7d1f2e"), C("#e6e0cf"), C("#1b3a6b")], per_m2=4, size_cm=(5, 12), rot=0.2)
        return sh, sh
    R["hunav_elegant_man"] = dict(fn=elegant, shirt=[(0, 0, 1, 1)], jeans=[], tex="male_elegantsuit01_diffuse.png.001.png")

    def eleg_woman(S, tpm, rng):  # top: teal + white chevron print; jeans: light-wash denim
        sh = chevron(S, tpm, rng, [C("#0f7a7a"), C("#f2f2ec"), C("#0f7a7a"), C("#e0465a"), C("#073d3d")], w_cm=(3, 8))
        sh = shapes(S, tpm, rng, sh, [C("#f2f2ec"), C("#f6c445")], per_m2=8, r_cm=(1.5, 3.0), star_p=0.3)
        jn = denim(S, tpm, rng, C("#5d86c9"))
        return sh, jn
    R["hunav_elegant_woman"] = dict(fn=eleg_woman, shirt=[(0, 0, 1, 0.46), (0.80, 0.46, 1, 0.9)], jeans=[(0, 0.44, 0.80, 1)], tex="female_casualsuit01_diffuse.png.001.png")

    def regular(S, tpm, rng):     # shirt: charcoal / mustard colour-block + lettering; jeans: grey-black denim
        sh = blocks(S, tpm, rng, np.broadcast_to(C("#2f3236"), (S, S, 3)).copy(), [C("#e1ac1a"), C("#e7e4da"), C("#7b3f1d"), C("#2f3236")], per_m2=26, size_cm=(6, 18), rot=0.0)
        sh = lettering(S, tpm, rng, sh, C("#f6f2e6"), per_m2=2.0)
        jn = denim(S, tpm, rng, C("#434a56"))
        return sh, jn
    R["hunav_regular_man"] = dict(fn=regular, shirt=[(0, 0, 1, 0.42)], jeans=[(0, 0.42, 1, 1)], tex="male_casualsuit06_diffuse.png.001.png")

    def worker(S, tpm, rng):      # olive work overalls with hi-vis orange / grey patchwork and wash
        base = denim(S, tpm, rng, C("#4a5a30"), stitch=C("#d9c27a"))
        sh = blocks(S, tpm, rng, base, [C("#ff7a12"), C("#c7c9cc"), C("#222222")], per_m2=9, size_cm=(6, 16), rot=0.1)
        return sh, sh
    R["hunav_worker_man"] = dict(fn=worker, shirt=[(0, 0, 1, 1)], jeans=[], tex="male_worksuit01_diffuse.png")

    def luca_doctor(S, tpm, rng):  # scrubs: navy / white / teal check
        return plaid(S, tpm, rng, C("#e8eef2"), [C("#1c3b73"), C("#18a0a0"), C("#b8c4cc")], w_cm=(4, 12), p_ground=0.3), None
    R["luca_doctor"] = dict(fn=luca_doctor, luca=True, tex="DoctorFemaleWalk_Diffuse.png")

    def luca_nurse(S, tpm, rng):   # pink / white print with chevrons
        t = chevron(S, tpm, rng, [C("#f2f2ee"), C("#e75480"), C("#f2f2ee"), C("#8b1e45"), C("#f7b6c8")], w_cm=(3, 8))
        return shapes(S, tpm, rng, t, [C("#ffffff"), C("#8b1e45")], per_m2=10, r_cm=(1.5, 3.5), star_p=0.3), None
    R["luca_nurse"] = dict(fn=luca_nurse, luca=True, tex="NurseFemale_Diffuse.png")

    def luca_fvisitor(S, tpm, rng):  # dress: dark red with cream / black irregular plaid
        return plaid(S, tpm, rng, C("#8c1c2c"), [C("#f1e4c8"), C("#16110f"), C("#d8a23a")], w_cm=(4, 12), p_ground=0.3), None
    R["luca_female_visitor"] = dict(fn=luca_fvisitor, luca=True, tex="FemaleVisitor.png")

    def luca_kid(S, tpm, rng):     # yellow shirt with navy colour blocks and stars; trousers blocks
        t = blocks(S, tpm, rng, np.broadcast_to(C("#e8c21a"), (S, S, 3)).copy(), [C("#1a2f66"), C("#e8c21a"), C("#d9382b"), C("#f4f0e0")], per_m2=24, size_cm=(5, 15), rot=0.0)
        return shapes(S, tpm, rng, t, [C("#f4f0e0"), C("#1a2f66")], per_m2=8, r_cm=(1.5, 3.0), star_p=0.5), None
    R["luca_visitor_kid"] = dict(fn=luca_kid, luca=True, tex="VisitorKid.png")
    return R


RECIPES = _atlas_recipes()


def process_atlas(skin_id, png_in, png_out, tpm, debug_mask=None):
    """make the clothing atlas of a HuNav / Luca skin high-contrast: enhance + pattern overlay on the clothing region only. Alpha channel is kept."""
    rec = RECIPES[skin_id]
    im = Image.open(png_in)
    rgba = np.asarray(im.convert("RGBA"), np.float32) / 255.0
    S = rgba.shape[0]
    a = rgba[..., :3]
    rng = np.random.default_rng(seed_of(skin_id, 3))
    sh, jn = rec["fn"](S, tpm, rng)
    if rec.get("luca"):
        mask_sh = clothing_mask_luca(Image.fromarray((rgba * 255).astype(np.uint8)))
        mask_jn = np.zeros_like(mask_sh)
    else:
        mask_sh, mask_jn = rect_mask(S, rec["shirt"]), rect_mask(S, rec["jeans"])
    mask = mask_sh | mask_jn
    if debug_mask:
        Image.fromarray((np.where(mask[..., None], a, a * 0.25) * 255).astype(np.uint8)).resize((512, 512)).save(debug_mask)
    enh = enhance(a, mask if mask.any() else np.ones_like(mask), tpm)
    pat = np.where(mask_jn[..., None], jn if jn is not None else sh, sh)
    out = apply_pattern(enh, pat, mask, tpm)
    # outside the clothing region the original colours stay (skin, hair, shoes of a Luca atlas)
    out = np.where(mask[..., None], out, a)
    res = np.concatenate([np.clip(out, 0, 1), rgba[..., 3:]], -1)
    out_im = Image.fromarray((res * 255 + 0.5).astype(np.uint8), "RGBA")
    if im.mode == "RGBA" and (np.asarray(im)[..., 3] < 255).any():
        out_im.save(png_out)
    else:
        out_im.convert("RGB").save(png_out)
    return float(mask.mean())


# ----------------------------------------------------------------------------------------------------------------------------------------------------------- mesh UV density
def uv_density(dae_path, material_substr, height_m=1.75):
    """median texel density (uv units per metre of surface) of the polygons of the material whose name contains material_substr; positions are rescaled so that the
    mesh bounding box height (longest axis) equals height_m (the HuNav meshes carry a scale on the skeleton)"""
    t = open(dae_path).read()
    srcs = {}
    for s in re.finditer(r'<source id="([^"]+)">.*?<float_array[^>]*>([^<]*)</float_array>.*?<accessor[^>]*stride="(\d+)"', t, re.S):
        srcs[s.group(1)] = np.array(s.group(2).split(), float).reshape(-1, int(s.group(3)))
    ext, dens = 0.0, []
    for g in re.finditer(r'<geometry\b.*?</geometry>', t, re.S):
        gt = g.group(0)
        v = re.search(r'<vertices id="([^"]+)">\s*<input semantic="POSITION" source="#([^"]+)"', gt)
        if not v:
            continue
        P0 = srcs[v.group(2)]
        ext = max(ext, float((P0.max(0) - P0.min(0)).max()))
        for p in re.finditer(r'<(polylist|triangles)\b([^>]*)>(.*?)</\1>', gt, re.S):
            mat = re.search(r'material="([^"]*)"', p.group(2)).group(1)
            if material_substr.lower() not in mat.lower():
                continue
            body = p.group(3)
            ins = {s_: (src, int(o)) for s_, src, o in re.findall(r'<input semantic="(\w+)" source="#([^"]+)" offset="(\d+)"', body)}
            nin = max(o for _, o in ins.values()) + 1
            Pi = np.array(re.search(r'<p>([^<]*)</p>', body).group(1).split(), int).reshape(-1, nin)
            vc = re.search(r'<vcount>([^<]*)</vcount>', body)
            vcs = np.array(vc.group(1).split(), int) if vc else np.full(len(Pi) // 3, 3)
            pos = P0[Pi[:, ins["VERTEX"][1]]]
            uv = srcs[ins["TEXCOORD"][0]][Pi[:, ins["TEXCOORD"][1]]]
            i = 0
            for n in vcs:
                a3 = 0.5 * np.linalg.norm(np.cross(pos[i + 1] - pos[i], pos[i + 2] - pos[i]))
                d1, d2 = uv[i + 1] - uv[i], uv[i + 2] - uv[i]
                au = 0.5 * abs(d1[0] * d2[1] - d1[1] * d2[0])
                if a3 > 1e-12:
                    dens.append(np.sqrt(au / a3))
                i += n
    return float(np.median(dens)) * (ext / height_m if ext > 0 else 1.0)
