#!/usr/bin/env python3
"""dae_gait.py: offline gait statistics of a COLLADA skinned walk animation (numpy only, regex parsing, no entity expansion).

For one .dae that holds a skeleton and baked per-joint matrix animation it computes, by forward kinematics:
  cycle_s        animation length (s)
  stance_u       speed of the stance foot relative to the hips along the walking axis, m per animation second (mean over the frames
                 where the foot is within 3 cm of its lowest height). A character whose animation time advances k animation seconds per metre of
                 ground travelled has no foot sliding iff k * stance_u = 1; the ideal PedsimGazeboActorPlugin `animation_factor` is therefore 1/stance_u.
  stride_m       distance travelled by the stance foot per animation cycle (= stance_u * cycle_s / n_cycles, n_cycles from the foot period)
  hips_h         height of the hips above the lowest foot point over the cycle (m, DAE units = metres)
  height_m       bounding-box height of the bind-pose mesh (m) and its horizontal extent
Usage: dae_gait.py skin_or_anim.dae [--foot LeftFoot RightFoot]
"""
import argparse
import re
import sys

import numpy as np

NUM = r"[-+0-9.eE]+"


def parse(text):
    """-> nodes {id: dict(name, parent, mat (4x4), sid)}, anims {node_id: (times, mats[n,4,4])}, up axis"""
    up = (re.search(r"<up_axis>([^<]*)", text) or [None, "Z_UP"])[1]
    vs = text[text.find("<library_visual_scenes"):]
    nodes = {}
    stack = []
    for m in re.finditer(r"<node\b([^>]*?)(/?)>|</node>|<matrix sid=\"transform\">([^<]*)</matrix>|<(translate|rotate|scale)\b[^>]*>([^<]*)</\4>", vs):
        if m.group(0).startswith("</node"):
            stack.pop()
        elif m.group(0).startswith("<node"):
            a = dict(re.findall(r'(\w+)="([^"]*)"', m.group(1)))
            nid = a.get("id", a.get("name"))
            nodes[nid] = {"name": a.get("name", nid), "sid": a.get("sid", ""), "parent": stack[-1] if stack else None, "mat": np.eye(4)}
            if not m.group(2):
                stack.append(nid)
        elif m.group(3) is not None and stack:
            nodes[stack[-1]]["mat"] = np.array([float(x) for x in m.group(3).split()]).reshape(4, 4)
    anims = {}
    la = text[text.find("<library_animations"):text.find("</library_animations>")]
    for body in la.split("<animation ")[1:]:
        body = body.split("</animation>")[0]
        tgt = re.search(r'<channel source="#[^"]*" target="([^"/]+)/([^"]+)"', body)
        if not tgt or "transform" not in tgt.group(2) and "pose_matrix" not in tgt.group(2):
            continue
        arrs = re.findall(r"<float_array[^>]*>([^<]*)</float_array>", body)
        if len(arrs) < 2:
            continue
        t = np.array([float(x) for x in arrs[0].split()])
        mt = np.array([float(x) for x in arrs[1].split()])
        if mt.size == 16 * t.size:
            anims[tgt.group(1)] = (t, mt.reshape(-1, 4, 4))
    return nodes, anims, up


def chain(nodes, nid):
    c = []
    while nid is not None:
        c.append(nid)
        nid = nodes[nid]["parent"]
    return c[::-1]


def world_track(nodes, anims, nid, t):
    """world position of joint nid at times t (nearest-key sampling of every animated ancestor)."""
    out = np.zeros((len(t), 3))
    for k, tk in enumerate(t):
        M = np.eye(4)
        for c in chain(nodes, nid):
            if c in anims:
                ts, ms = anims[c]
                M = M @ ms[int(np.argmin(np.abs(ts - tk)))]
            else:
                M = M @ nodes[c]["mat"]
        out[k] = M[:3, 3]
    return out


def mesh_bbox(text):
    ps = re.findall(r'<source id="[^"]*positions[^"]*">\s*<float_array[^>]*>([^<]*)</float_array>', text)
    if not ps:
        return None
    p = np.array([float(x) for x in ps[0].split()]).reshape(-1, 3)
    return p.min(0), p.max(0)


def analyse(path, foot=None):
    """-> result dict (see the module docstring); raises KeyError if a foot joint is missing."""
    text = open(path).read()
    nodes, anims, up = parse(text)
    by_name = {v["name"]: k for k, v in nodes.items() if v["parent"] is not None or True}
    feet = foot or (["Foot.L", "Foot.R"] if re.search(r'name="Foot\.L"', text) else ["LeftFoot", "RightFoot"])
    ids = []
    for f in feet:
        hit = [k for k, v in nodes.items() if v["name"].lower() == f.lower() or v["sid"].lower() == f.lower()]
        if not hit:
            raise KeyError("no joint %s" % f)
        ids.append(hit[0])
    hips = [k for k, v in nodes.items() if v["name"] in ("Hips", "Spine1", "mixamorig:Hips")]
    hid = hips[0]
    times = sorted(set(np.concatenate([anims[i][0] for i in anims if len(anims[i][0]) > 5])))
    t = np.array(times)
    H = world_track(nodes, anims, hid, t)
    F = [world_track(nodes, anims, i, t) for i in ids]
    # vertical axis = the DAE up axis; horizontal walking axis = principal direction of foot-minus-hips motion
    ax = {"Z_UP": 2, "Y_UP": 1, "X_UP": 0}[up]
    hor = [i for i in range(3) if i != ax]
    rel = np.concatenate([f - H for f in F])[:, hor]
    u_, s_, vt = np.linalg.svd(rel - rel.mean(0), full_matrices=False)
    w = vt[0]
    res = {"file": path, "up": up, "cycle_s": float(t[-1] - t[0] + (t[1] - t[0])), "frames": len(t), "walk_axis_in_dae_horizontal": w.round(3).tolist(),
           "root_travel_m": float(np.linalg.norm((H[-1] - H[0])[hor])), "hips_range_h": float(np.ptp(H[:, ax]))}
    z_all = np.concatenate([f[:, ax] for f in F])
    zmin = z_all.min()
    res["hips_h"] = float(np.mean(H[:, ax]) - zmin)
    dt = float(np.median(np.diff(t)))
    sp = []
    for f in F:
        fz = f[:, ax]
        stance = fz < fz.min() + 0.03
        pos = (f - H)[:, hor] @ w
        vel = np.gradient(pos, dt)
        sp += list(-vel[stance] * np.sign(-np.median(vel[stance])))
    res["stance_u_m_per_animsec"] = float(np.median(np.abs(sp))) if sp else None
    # gait period (animation s) = dominant FFT period of the left-foot forward position relative to the hips
    pos = (F[0] - H)[:, hor] @ w
    sp_ = np.abs(np.fft.rfft(pos - pos.mean()))
    k = int(np.argmax(sp_[1:])) + 1
    res["period_animsec"] = float(len(pos) * dt / k)
    res["cycles"] = int(k)
    res["stride_m"] = res["stance_u_m_per_animsec"] * res["period_animsec"] if res["stance_u_m_per_animsec"] else None
    res["ideal_animation_factor"] = 1.0 / res["stance_u_m_per_animsec"] if res["stance_u_m_per_animsec"] else None
    bb = mesh_bbox(text)
    if bb:
        res["mesh_bbox_min"], res["mesh_bbox_max"] = bb[0].round(3).tolist(), bb[1].round(3).tolist()
    return res


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("dae")
    ap.add_argument("--foot", nargs=2, default=None)
    a = ap.parse_args(argv)
    for k, v in analyse(a.dae, a.foot).items():
        print("%-28s %s" % (k, v))
    return 0


if __name__ == "__main__":
    sys.exit(main())
