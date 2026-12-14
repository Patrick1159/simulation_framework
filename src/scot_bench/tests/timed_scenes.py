"""Hand-made scenes for the tests: straight walks stored as timed trajectories."""
import math

import numpy as np

DT = 0.05


def walk(p0, v, duration, dt=DT, t_start=0.0):
    """Trajectory spec of a straight walk from p0 with velocity v; the pedestrian is held at p0 until t_start."""
    t = np.arange(int(round(duration / dt)) + 1) * dt
    xy = np.asarray(p0, float)[None, :] + np.clip(t - t_start, 0.0, None)[:, None] * np.asarray(v, float)[None, :]
    return {"type": "timed", "t0": 0.0, "dt": dt, "xy": xy.tolist()}


def scene(pedestrians, duration=16.0, robot_start=(-1.0, -6.0, 1.5708), robot_goal=(-1.0, 6.0), occluders=(), pairs=()):
    d = {"scenario_id": "test", "world": "empty", "seed": 0, "duration": duration,
         "robot": {"start": list(robot_start), "goal": list(robot_goal)},
         "occluders": [{"id": i, "polygon": [list(map(float, q)) for q in p]} for i, p in occluders],
         "pedestrians": pedestrians}
    if pairs:
        d["pairs"] = list(pairs)
    return d


def crossing_scene(lateral_offset=0.6, speed=1.2, t_cross=6.0, duration=16.0, centre=(0.0, 0.0), angle_deg=0.0, relative_angle_deg=180.0,
                   designated=True, **kw):
    """Pedestrians 101 and 102 walk straight at ``speed`` and are closest (``lateral_offset`` apart, centre to centre) at ``t_cross``. 101 heads
    ``angle_deg``, 102 heads ``angle_deg + relative_angle_deg``. ``designated``: the two are a designed pair (``pairs``) with the gap they realise."""
    u = [np.array([math.cos(math.radians(a)), math.sin(math.radians(a))]) for a in (angle_deg, angle_deg + relative_angle_deg)]
    w = u[1] - u[0]
    w = w / np.linalg.norm(w)
    d = lateral_offset * np.array([-w[1], w[0]])                       # perpendicular to the relative velocity
    anchors = [np.asarray(centre, float) - d / 2.0, np.asarray(centre, float) + d / 2.0]
    peds = [{"id": 101 + i, "skin": s, "trajectory": walk(anchors[i] - speed * t_cross * u[i], speed * u[i], duration)}
            for i, s in enumerate(("man_blue_shirt", "man_red_shirt"))]
    pairs = [{"type": "cross", "ids": [101, 102], "gap_target_m": lateral_offset - 0.5}] if designated else []
    return scene(peds, duration=duration, pairs=pairs, **kw)
