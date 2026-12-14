"""Time-parameterised pedestrian trajectories: the stored samples of a scenario on the uniform grid ``t_k = k*dt``, interpolated linearly."""
from typing import Dict

import numpy as np

from .scenario import Scenario


class Trajectory(object):
    def __init__(self, t: np.ndarray, xy: np.ndarray):
        self.t = np.asarray(t, dtype=float)
        self.xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        if len(self.t) != len(self.xy) or len(self.t) < 2:
            raise ValueError("trajectory needs >= 2 matching samples")

    def pos(self, t):
        """Position at time(s) t; held constant outside the sampled span."""
        t = np.asarray(t, dtype=float)
        x = np.interp(t, self.t, self.xy[:, 0])
        y = np.interp(t, self.t, self.xy[:, 1])
        return np.stack([x, y], axis=-1)

    def pos_ext(self, t):
        """Position at time(s) t: held at the first sample before it (a pedestrian that has not started), and
        continued along the LAST sampled velocity after the last sample (the scripted pedestrian keeps walking
        instead of freezing when the scenario horizon is over)."""
        t = np.asarray(t, dtype=float)
        p = self.pos(t)
        late = t > self.t[-1]
        if np.any(late):
            v = (self.xy[-1] - self.xy[-2]) / (self.t[-1] - self.t[-2])
            p = np.where(late[..., None], self.xy[-1] + (t - self.t[-1])[..., None] * v, p)
        return p

    def vel(self, t):
        """Exact derivative of the piecewise-linear trajectory (slope of the segment containing t): 0 while the
        pedestrian is held (before the first sample / before its onset), the last segment velocity after the end."""
        t = np.asarray(t, dtype=float)
        seg = self.velocity_samples()
        k = np.clip(np.searchsorted(self.t, t, side="right") - 1, 0, len(seg) - 1)
        v = seg[k]
        return np.where((t < self.t[0])[..., None], 0.0, v)

    @property
    def onset_index(self) -> int:
        """Index of the first sample from which the pedestrian moves (|step| > 1e-9 m); len-1 if it never moves."""
        step = np.linalg.norm(np.diff(self.xy, axis=0), axis=1)
        nz = np.nonzero(step > 1e-9)[0]
        return int(nz[0]) if len(nz) else len(self.t) - 1

    @property
    def onset(self) -> float:
        """Script time at which the pedestrian starts to move (GO-anchored clock)."""
        return float(self.t[self.onset_index])

    def velocity_samples(self) -> np.ndarray:
        """Forward-difference velocity between consecutive samples, shape (K-1, 2)."""
        return np.diff(self.xy, axis=0) / np.diff(self.t)[:, None]

    def acceleration_samples(self) -> np.ndarray:
        v = self.velocity_samples()
        return np.diff(v, axis=0) / ((self.t[2:] - self.t[:-2]) / 2.0)[:, None]


def build_trajectories(scn: Scenario) -> Dict[int, Trajectory]:
    """GO-anchored trajectories of all scripted agents: t = 0 is GO; an agent is held at its first sample until its onset."""
    out = {}
    for ped in scn.pedestrians:
        tr = ped.trajectory
        xy = np.asarray(tr["xy"], dtype=float)
        out[ped.id] = Trajectory(tr["t0"] + tr["dt"] * np.arange(len(xy)), xy)
    return out
