#!/usr/bin/env python3
"""dae_prune.py IN.dae OUT.dae: remove the joints of a COLLADA actor that never move; every pose stays the same within MAX_DEV.

Gazebo builds one link with collision and debug visuals per skeleton joint of every actor, in the physics world and again in the
camera's scene, so an actor's load and first-render time grow with its joint count (measured on omen, 12 actors: 49 -> 19 joints
= 1.1 s less from server start to first camera frame). A joint whose animation channel is constant, like all its descendants
(the fingers of a walking pedestrian), only carries a fixed offset from its nearest moving ancestor K: with L = the product of
the constant local transforms from K down to the joint, its skinning matrix is world_K(t) * L * IBM_joint. Its weights go to K,
and the bind-space position and normals of every vertex that used it are refitted by least squares over the keyframes of the
linear-blend skinning. For a vertex whose joints all end at the same K the fit is exact (residual 0); a vertex that also hangs
on another moving joint (the wrist side of thumb and little finger) keeps a residual, bounded by MAX_DEV.
Only for an actor whose skin file carries its own animation (skins_src.yaml `anim: self`): a joint without a channel in this file is
never removed, and a skin animated by another file must keep that file's skeleton.
The result is checked: skinned positions of all vertices at all keyframes, before against after (exit 1 above MAX_DEV).
Prints: joints before -> after, vertices refitted, largest position difference."""
import sys
import xml.etree.ElementTree as ET

import numpy as np

C = "http://www.collada.org/2005/11/COLLADASchema"
ET.register_namespace("", C)
TOL = 1e-6
MAX_DEV = 1e-3   # [m] largest accepted change of a skinned vertex position at any keyframe


def q(t):
    return "{%s}%s" % (C, t)


def floats(el):
    return np.array(el.text.split(), float)


class Actor:
    def __init__(self, path):
        self.tree = ET.parse(path)
        root = self.root = self.tree.getroot()
        self.up = {c: p for p in root.iter() for c in p}
        self.parent, self.node, self.order, by_id = {}, {}, [], {}

        def walk(n, p):
            if n.get("type") == "JOINT":
                j = n.get("sid") or n.get("name")
                self.order.append(j)
                self.parent[j], self.node[j], by_id[n.get("id")] = p, n, j
                p = j
            for ch in n.findall(q("node")):
                walk(ch, p)
        for vs in root.iter(q("visual_scene")):
            for n in vs.findall(q("node")):
                walk(n, None)
        self.local, self.anim = {}, {}   # joint -> (T, 4, 4) local transforms (animation channel, else the node's matrix), joint -> <animation>
        for a in root.iter(q("animation")):
            ch = a.find(q("channel"))
            if ch is None:
                continue
            j = by_id.get(ch.get("target").split("/")[0])
            out = [i.get("source")[1:] for i in a.find(q("sampler")).findall(q("input")) if i.get("semantic") == "OUTPUT"][0]
            arr = floats([s for s in a.findall(q("source")) if s.get("id") == out][0].find(q("float_array")))
            if j is not None and arr.size % 16 == 0:
                self.local[j], self.anim[j] = arr.reshape(-1, 4, 4), a
        for j in self.order:
            if j not in self.local:
                m = self.node[j].find(q("matrix"))
                self.local[j] = floats(m).reshape(1, 4, 4) if m is not None else np.eye(4)[None]
        skin = self.skin = next(root.iter(q("skin")))
        b = skin.find(q("bind_shape_matrix"))
        self.bsm = floats(b).reshape(4, 4) if b is not None else np.eye(4)
        self.vw = skin.find(q("vertex_weights"))
        sem = {i.get("semantic"): i for i in list(skin.find(q("joints")).findall(q("input"))) + list(self.vw.findall(q("input")))}
        assert sem["JOINT"].get("offset", "0") == "0" and sem["WEIGHT"].get("offset") == "1", "vertex_weights: JOINT, WEIGHT expected"
        src = {s.get("id"): s for s in skin.findall(q("source"))}
        self.name_src, self.ibm_src, self.w_src = (src[sem[k].get("source")[1:]] for k in ("JOINT", "INV_BIND_MATRIX", "WEIGHT"))
        self.names = self.name_src.find(q("Name_array")).text.split()
        self.ibm = dict(zip(self.names, floats(self.ibm_src.find(q("float_array"))).reshape(-1, 4, 4)))
        self.weights = list(floats(self.w_src.find(q("float_array"))))
        self.vcount = [int(x) for x in self.vw.find(q("vcount")).text.split()]
        self.v = np.array(self.vw.find(q("v")).text.split(), int).reshape(-1, 2)
        mesh = [g for g in root.iter(q("geometry")) if g.get("id") == skin.get("source")[1:]][0].find(q("mesh"))
        msrc = {s.get("id"): s for s in mesh.findall(q("source"))}
        self.pos_arr = msrc[[i for i in mesh.find(q("vertices")).findall(q("input")) if i.get("semantic") == "POSITION"][0].get("source")[1:]].find(q("float_array"))
        self.pos = floats(self.pos_arr).reshape(-1, 3)
        self.prims = []   # (<p>, stride, vertex offset, normal offset, normal float_array)
        for pr in list(mesh.findall(q("polylist"))) + list(mesh.findall(q("triangles"))):
            ins = {i.get("semantic"): i for i in pr.findall(q("input"))}
            if "NORMAL" in ins:
                self.prims.append((pr.find(q("p")), 1 + max(int(i.get("offset")) for i in ins.values()), int(ins["VERTEX"].get("offset")),
                                   int(ins["NORMAL"].get("offset")), msrc[ins["NORMAL"].get("source")[1:]].find(q("float_array"))))

    def influences(self):
        i = 0
        for n in self.vcount:
            yield [(self.names[ji], self.weights[wi]) for ji, wi in self.v[i:i + n]]
            i += n

    def world(self):
        """joint -> (T, 4, 4) transforms relative to the armature at every keyframe."""
        T = max(m.shape[0] for m in self.local.values())
        world = {}
        for j in self.order:   # depth-first order: a parent comes before its children
            loc = np.broadcast_to(self.local[j], (T, 4, 4))
            world[j] = loc if self.parent[j] is None else world[self.parent[j]] @ loc
        return world

    def skinned(self):
        """(T, V, 3): linear-blend-skinned vertex positions at every keyframe, relative to the armature."""
        world = self.world()
        T = len(world[self.order[0]])
        p = np.c_[self.pos, np.ones(len(self.pos))] @ self.bsm.T
        W = np.zeros((len(self.pos), len(self.names)))
        for vi, inf in enumerate(self.influences()):
            for j, w in inf:
                W[vi, self.names.index(j)] += w
        out = np.zeros((T, len(self.pos), 3))
        for k, j in enumerate(self.names):
            if W[:, k].any():
                out += W[None, :, k, None] * np.einsum("tab,vb->tva", world[j] @ self.ibm[j], p)[:, :, :3]
        return out


def set_array(src, tag, values, fmt):
    a = src.find(q(tag))
    a.text = " ".join(fmt(x) for x in values)
    a.set("count", str(len(values)))
    acc = src.find(q("technique_common")).find(q("accessor"))
    acc.set("count", str(len(values) // int(acc.get("stride", "1"))))


def prune(a):
    kids = {}
    for j, p in a.parent.items():
        kids.setdefault(p, []).append(j)
    const = {j for j in a.anim if np.abs(a.local[j] - a.local[j][0]).max() < TOL}   # only joints this file animates: a skin without its own animation is left alone

    def static(j):
        return j in const and all(static(k) for k in kids.get(j, []))
    F, keep = set(), {}
    for j in a.order:
        p = a.parent[j]
        if p is not None and static(j) and (p in F or p in a.ibm):
            F.add(j)
            keep[j] = keep[p] if p in F else p
    if not F:
        return 0, 0
    world = a.world()
    skin = {j: world[j] @ a.ibm[j] @ a.bsm for j in a.names}   # (T, 4, 4) per skin joint
    fit = {}   # vertex -> (old blend (T, 4, 4), new blend (T, 4, 4)) of its skinning matrices
    for vi, inf in enumerate(a.influences()):
        if any(j in F for j, _ in inf):
            fit[vi] = (sum(w * skin[j] for j, w in inf), sum(w * skin[keep.get(j, j)] for j, w in inf))
    for vi, (old, new) in fit.items():   # new[:, :3] @ [x; 1] = old[:, :3] @ [v; 1] at every keyframe, least squares in x
        rhs = (old[:, :3] @ np.r_[a.pos[vi], 1.0] - new[:, :3, 3]).ravel()
        a.pos[vi] = np.linalg.lstsq(new[:, :3, :3].reshape(-1, 3), rhs, rcond=None)[0]
    a.pos_arr.text = " ".join("%.9g" % x for x in a.pos.ravel())
    for p_el, stride, ov, on, n_arr in a.prims:   # normals of refitted vertices: a new normal per (vertex, normal) pair, same fit on the rotations
        nrm = [tuple(x) for x in floats(n_arr).reshape(-1, 3)]
        idx = np.array(p_el.text.split(), int).reshape(-1, stride)
        made = {}
        for row in idx:
            if row[ov] in fit:
                key = (row[ov], row[on])
                if key not in made:
                    old, new = fit[row[ov]]
                    rhs = (old[:, :3, :3] @ np.array(nrm[row[on]])).ravel()
                    nrm.append(tuple(np.linalg.lstsq(new[:, :3, :3].reshape(-1, 3), rhs, rcond=None)[0]))
                    made[key] = len(nrm) - 1
                row[on] = made[key]
        p_el.text = " ".join(map(str, idx.ravel()))
        n_arr.text = " ".join("%.9g" % x for n in nrm for x in n)
        n_arr.set("count", str(3 * len(nrm)))
        a.up[n_arr].find(q("technique_common")).find(q("accessor")).set("count", str(len(nrm)))
    names = [j for j in a.names if j not in F]
    idx = {j: i for i, j in enumerate(names)}
    v, vcount = [], []
    for inf in a.influences():
        acc = {}
        for j, w in inf:
            acc[keep.get(j, j)] = acc.get(keep.get(j, j), 0.0) + w
        vcount.append(len(acc))
        for j, w in acc.items():
            a.weights.append(w)
            v += [idx[j], len(a.weights) - 1]
    set_array(a.name_src, "Name_array", names, str)
    set_array(a.ibm_src, "float_array", [x for j in names for x in a.ibm[j].ravel()], lambda x: "%.9g" % x)
    set_array(a.w_src, "float_array", a.weights, lambda x: "%.9g" % x)
    a.vw.find(q("vcount")).text = " ".join(map(str, vcount))
    a.vw.find(q("v")).text = " ".join(map(str, v))
    for j in F:
        if a.parent[j] not in F:
            a.up[a.node[j]].remove(a.node[j])
        if j in a.anim:
            a.up[a.anim[j]].remove(a.anim[j])
    return len(F), len(fit)


def run(src, dst):
    """prune src into dst (may be the same file) and print the summary; False when the pruned mesh is not within MAX_DEV of the original"""
    a = Actor(src)
    before, n0 = a.skinned(), len(a.order)
    pruned, reposed = prune(a)
    a.tree.write(dst, xml_declaration=True, encoding="utf-8")
    b = Actor(dst)
    err = float(np.abs(b.skinned() - before).max())
    print("%s: joints %d -> %d, %d of %d vertices refitted, largest position difference %.2e m over %d keyframes"
          % (dst, n0, len(b.order), reposed, len(a.pos), err, before.shape[0]))
    return err < MAX_DEV and len(b.order) == n0 - pruned


if __name__ == "__main__":
    sys.exit(0 if run(*sys.argv[1:3]) else 1)
