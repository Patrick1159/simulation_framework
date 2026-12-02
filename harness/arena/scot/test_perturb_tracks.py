"""ROS-free tests of perturb_tracks.py (spec 2026-12-02): python3 -m pytest -q scot/test_perturb_tracks.py
Stationary sigma and autocorrelation of the OU processes, visible fraction and mean gap of the coverage chain within 5 % over >= 1e5 steps,
bit-identical passthrough, common random numbers across levels."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import perturb_tracks as P   # noqa: E402

N = 200_000


def series(spec, dt, n=N, seed=7, key="sceneA", tid=3):
    pt = P.Perturber(spec, seed, key)
    ep, ev, vis = np.zeros((n, 2)), np.zeros((n, 2)), np.zeros(n, bool)
    for k in range(n):
        dx, dy, dvx, dvy, v = pt.noise(tid, k * dt)
        ep[k], ev[k], vis[k] = (dx, dy), (dvx, dvy), v
    return ep, ev, vis


def acf(x, lag):
    x = x - x.mean()
    return float(np.dot(x[:-lag], x[lag:]) / np.dot(x, x))


@pytest.mark.parametrize("dt", [1 / 15, 0.1])
def test_ou_position_velocity(dt):
    ep, ev, _ = series("p=0.2,v=0.4", dt)
    for e, sigma in ((ep, 0.2), (ev, 0.4)):
        for ax in range(2):
            assert abs(e[:, ax].std() / sigma - 1) < 0.05
            lag = int(round(0.5 / dt))                 # 0.5 s: rho = exp(-lag dt / tau)
            rho = math.exp(-lag * dt / 1.0)
            assert abs(acf(e[:, ax], lag) / rho - 1) < 0.05
        assert abs(np.corrcoef(e[:, 0], e[:, 1])[0, 1]) < 0.03   # axes independent


@pytest.mark.parametrize("dt,c", [(1 / 15, 0.75), (1 / 15, 0.5), (0.1, 0.9)])
def test_coverage(dt, c):
    _, _, vis = series("c=%g" % c, dt)
    assert abs(vis.mean() / c - 1) < 0.05
    gaps, run = [], 0                                  # hidden runs, in s
    for v in vis:
        if not v:
            run += 1
        elif run:
            gaps.append(run * dt); run = 0
    assert abs(np.mean(gaps) / 0.5 - 1) < 0.05


def test_new_track_visible_and_duplicate_stamp():
    pt = P.Perturber("c=0.5", 1, "k")
    assert pt.noise(9, 10.0)[4] is True
    a = pt.noise(9, 10.0)                              # same stamp: no step
    b = pt.noise(9, 10.0)
    assert a == b


def test_passthrough_bit_identical():
    rng = np.random.default_rng(0)
    for spec in ("passthrough", "p=0,v=0,c=1", ""):
        pt = P.Perturber(spec, 5, "k")
        assert pt.passthrough
        for k in range(200):
            tr = [(int(i), list(rng.standard_normal(4))) for i in range(rng.integers(0, 5))]
            out = pt.apply(k * 0.066, tr)
            assert len(out) == len(tr)
            for (i0, s0), (i1, s1) in zip(tr, out):
                assert i0 == i1 and s1 is s0               # the same objects, untouched


def test_zero_level_streams_are_exact():
    """p only: velocity and coverage untouched exactly (zero level = passthrough for that error type)."""
    pt = P.Perturber("p=0.1", 5, "k")
    s = [1.0, 2.0, 0.3, -0.4]
    for k in range(500):
        (tid, x), = pt.apply(k * 0.1, [(1, list(s))])
        assert x[2] == s[2] and x[3] == s[3]


def test_common_random_numbers():
    """Same scene, track, stamps: the error path at level 2 sigma is exactly 2x the one at sigma; coverage paths nest across c."""
    e1, v1, _ = series("p=0.1,v=0.2", 0.1, n=2000)
    e2, v2, _ = series("p=0.2,v=0.4", 0.1, n=2000)
    assert np.allclose(e2, 2 * e1) and np.allclose(v2, 2 * v1)
    _, _, a = series("c=0.9", 0.1, n=2000)
    _, _, b = series("c=0.9", 0.1, n=2000)
    assert (a == b).all()
    e3, _, _ = series("p=0.1", 0.1, n=2000, key="sceneB")   # other scene: other path
    assert not np.allclose(e3, e1)
    e4, _, _ = series("p=0.1", 0.1, n=2000, tid=4)           # other track: other path
    assert not np.allclose(e4, e1)


def test_parse():
    assert P.parse_spec("p=0.1") == {"p": 0.1, "v": 0.0, "c": 1.0}
    assert P.parse_spec("c=0.75,v=0.2") == {"p": 0.0, "v": 0.2, "c": 0.75}
    for bad in ("x=1", "c=0", "p=-1", "p"):
        with pytest.raises(ValueError):
            P.parse_spec(bad)
