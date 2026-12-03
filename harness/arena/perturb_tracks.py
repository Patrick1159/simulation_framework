#!/usr/bin/env python3
"""perturb_tracks.py: tracking-error injection between the oracle (GT) front end and the bridge (spec 2026-12-02, error-injection study).

The GT front end publishes frontend_msgs/ScotTrackArray on /frontend/tracks_raw (arena_scot_run.sh --inject remaps it); this node publishes the same
message type with the same stamps on /frontend/tracks, so the bridge scot_to_tmpc and the metrics see a normal front end. Per track id three
independent error processes, each zero = passthrough:

* position  x += sigma_p * z_p,  z_p a 2-D unit Ornstein-Uhlenbeck (Gauss-Markov) process, correlation time tau_p (1.0 s), stationary start;
* velocity  v += sigma_v * z_v,  the same process type, tau_v (1.0 s). The bridge propagates the track at constant velocity, so this is the
  prediction error the planner sees;
* coverage  a two-state Markov chain per track at the message rate, visible fraction c, mean gap (hidden run) `gap` s (0.5 s); a hidden track
  is removed from the message. A new track starts visible.

OU: exact discretisation at the message dt, z' = a z + sqrt(1 - a^2) n with a = exp(-dt / tau). Coverage: per message, hidden -> visible with
q = dt / gap and visible -> hidden with p = q (1 - c) / c, so the visible fraction is c and the mean hidden run is gap (both exact for a
constant dt, i.e. measured on the frames the planner gets); if a track was absent for dt >= gap its state is redrawn from the stationary law.
Common random numbers: one generator per (scene seed, scene key, track id, error type); every step draws all three streams whatever the
levels, so a scene gets the same unit noise path at every level and the levels only scale it (the realised path also depends on the closed
loop: which tracks are in view at which stamps).

ROS params: ~spec ("passthrough" or "p=0.1,v=0.2,c=0.75"; missing keys = 0 / 0 / 1), ~seed (int), ~scene_key (str, e.g. the scene yaml
basename), ~tau_p, ~tau_v, ~gap, ~input_topic (/frontend/tracks_raw), ~output_topic (/frontend/tracks), ~stats_file (json written at exit).
ROS-free core (Perturber) is unit-tested by test_perturb_tracks.py.
"""
import json
import math
import zlib

import numpy as np

KINDS = {"p": 0, "v": 1, "c": 2}


def parse_spec(spec):
    """'passthrough' | 'p=0.1,v=0.2,c=0.75' -> dict(p, v, c). Missing keys: p = v = 0, c = 1."""
    out = {"p": 0.0, "v": 0.0, "c": 1.0}
    spec = (spec or "").strip()
    if spec in ("", "passthrough", "none", "0"):
        return out
    for part in spec.replace(";", ",").split(","):
        part = part.strip()
        if not part:
            continue
        k, _, v = part.partition("=")
        k = k.strip()
        if k not in out or not _:
            raise ValueError("bad --inject item %r (want p=, v=, c=)" % part)
        out[k] = float(v)
    if out["p"] < 0 or out["v"] < 0 or not (0.0 < out["c"] <= 1.0):
        raise ValueError("--inject needs p >= 0, v >= 0, 0 < c <= 1 (got %s)" % out)
    return out


def scene_hash(scene_key):
    return zlib.crc32(str(scene_key).encode()) & 0x7FFFFFFF


class TrackNoise:
    """Unit error processes of one track (levels applied by the caller)."""

    def __init__(self, seed, skey, tid):
        self.rng = [np.random.Generator(np.random.PCG64(np.random.SeedSequence([int(seed), skey, int(tid) & 0x7FFFFFFF, k])))
                    for k in range(3)]
        self.zp = self.rng[0].standard_normal(2)   # stationary start
        self.zv = self.rng[1].standard_normal(2)
        self.visible = True                        # a new track starts visible
        self.t = None

    def step(self, t, tau_p, tau_v, gap, c):
        dt = 0.0 if self.t is None else t - self.t
        if self.t is None or dt > 0.0:
            self.t = t
        if dt <= 0.0:                              # first message of the track, or a duplicate stamp: no step
            return
        a = math.exp(-dt / tau_p)
        self.zp = a * self.zp + math.sqrt(max(0.0, 1.0 - a * a)) * self.rng[0].standard_normal(2)
        a = math.exp(-dt / tau_v)
        self.zv = a * self.zv + math.sqrt(max(0.0, 1.0 - a * a)) * self.rng[1].standard_normal(2)
        u = self.rng[2].random()
        if dt >= gap:                              # absent for longer than a mean gap: stationary redraw
            self.visible = u < c
        else:
            q = dt / gap
            p = min(1.0, q * (1.0 - c) / c)
            self.visible = (u >= p) if self.visible else (u < q)


class Perturber:
    def __init__(self, spec, seed, scene_key="", tau_p=1.0, tau_v=1.0, gap=0.5):
        self.lv = parse_spec(spec) if isinstance(spec, str) else dict(spec)
        self.seed, self.skey = int(seed), scene_hash(scene_key)
        self.tau_p, self.tau_v, self.gap = float(tau_p), float(tau_v), float(gap)
        self.passthrough = self.lv["p"] == 0.0 and self.lv["v"] == 0.0 and self.lv["c"] == 1.0
        self.tracks = {}
        self.stats = {"msgs": 0, "track_obs": 0, "dropped": 0}

    def noise(self, tid, t):
        """Advance track tid to stamp t; return (dx, dy, dvx, dvy, visible)."""
        n = self.tracks.get(tid)
        if n is None:
            n = self.tracks[tid] = TrackNoise(self.seed, self.skey, tid)
        n.step(t, self.tau_p, self.tau_v, self.gap, self.lv["c"])
        sp, sv = self.lv["p"], self.lv["v"]
        vis = n.visible if self.lv["c"] < 1.0 else True
        return sp * n.zp[0], sp * n.zp[1], sv * n.zv[0], sv * n.zv[1], vis

    def apply(self, t, tracks):
        """tracks: list of (tid, [x, y, vx, vy]); returns the kept list with perturbed states (inputs untouched)."""
        self.stats["msgs"] += 1
        if self.passthrough:
            return list(tracks)
        out = []
        for tid, s in tracks:
            dx, dy, dvx, dvy, vis = self.noise(tid, t)
            self.stats["track_obs"] += 1
            if not vis:
                self.stats["dropped"] += 1
                continue
            out.append((tid, [s[0] + dx, s[1] + dy, s[2] + dvx, s[3] + dvy] + list(s[4:])))
        return out


def run():
    import rospy
    from frontend_msgs.msg import ScotTrackArray
    rospy.init_node("perturb_tracks")
    spec = rospy.get_param("~spec", "passthrough")
    pert = Perturber(spec, rospy.get_param("~seed", 0), rospy.get_param("~scene_key", ""),
                     rospy.get_param("~tau_p", 1.0), rospy.get_param("~tau_v", 1.0), rospy.get_param("~gap", 0.5))
    in_t = rospy.get_param("~input_topic", "/frontend/tracks_raw")
    out_t = rospy.get_param("~output_topic", "/frontend/tracks")
    stats_file = rospy.get_param("~stats_file", "")
    pub = rospy.Publisher(out_t, ScotTrackArray, queue_size=5)

    def cb(msg):
        if pert.passthrough:                       # bit-identical: the received message itself
            pert.stats["msgs"] += 1
            pub.publish(msg)
            if pert.stats["msgs"] % 50 == 1:
                dump()
            return
        t = msg.header.stamp.to_sec()
        kept = []
        for tk in msg.tracks:
            dx, dy, dvx, dvy, vis = pert.noise(tk.id, t)
            pert.stats["track_obs"] += 1
            if not vis:
                pert.stats["dropped"] += 1
                continue
            for m in tk.modes:
                x = list(m.x)
                x[0] += dx; x[1] += dy; x[2] += dvx; x[3] += dvy
                m.x = x
            kept.append(tk)
        msg.tracks = kept
        pert.stats["msgs"] += 1
        pub.publish(msg)
        if pert.stats["msgs"] % 50 == 1:
            dump()                                 # the harness teardown is a SIGKILL: on_shutdown may never run

    def dump():
        if stats_file:
            try:
                with open(stats_file, "w") as f:
                    json.dump({"levels": pert.lv, "seed": pert.seed, "scene_hash": pert.skey, "tau_p": pert.tau_p, "tau_v": pert.tau_v,
                               "gap": pert.gap, "passthrough": pert.passthrough, "n_tracks": len(pert.tracks), **pert.stats}, f, indent=1)
            except OSError:
                pass
    rospy.on_shutdown(dump)
    rospy.Subscriber(in_t, ScotTrackArray, cb, queue_size=10, tcp_nodelay=True)
    rospy.loginfo("perturb_tracks: %s -> %s, levels %s (passthrough=%s), tau_p %.2f tau_v %.2f gap %.2f, seed %d scene_hash %d",
                  in_t, out_t, pert.lv, pert.passthrough, pert.tau_p, pert.tau_v, pert.gap, pert.seed, pert.skey)
    rospy.spin()


def describe(spec, seed, scene_key):
    """inject.json of a run (arena_scot_run.sh --inject): levels, process constants, seeds. Raises on a bad spec."""
    return {"spec": spec, "levels": parse_spec(spec), "passthrough": Perturber(spec, seed, scene_key).passthrough, "tau_p_s": 1.0,
            "tau_v_s": 1.0, "gap_s": 0.5, "seed": int(seed), "scene_key": scene_key, "scene_hash": scene_hash(scene_key),
            "process": "OU exact discretisation per message dt (position, velocity, per axis); coverage: per-message Markov chain, "
                       "q = dt/gap, p = q(1-c)/c, new track visible",
            "crn": "PCG64(SeedSequence([seed, scene_hash, track_id, kind])), kind 0 position, 1 velocity, 2 coverage"}


if __name__ == "__main__":
    import sys
    if len(sys.argv) > 1 and sys.argv[1] == "--describe":
        try:
            print(json.dumps(describe(sys.argv[2], sys.argv[3], sys.argv[4]), indent=1))
        except (ValueError, IndexError) as e:
            print("perturb_tracks --describe: %s" % e, file=sys.stderr)
            sys.exit(2)
    else:
        run()
