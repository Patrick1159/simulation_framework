"""Scenario schema (YAML) and loader.

A scenario fixes: world id, robot start/goal, static occluders (polygons), pedestrians (id, skin id, trajectory spec) and a seed.
The script clock t = 0 is the robot's GO. A trajectory is a list of time-stamped samples:

  {type: timed, t0: 0.0, dt: 0.05, xy: [[x, y], ...], meta: {...}}

Sample k is the position at script time ``k*dt`` (``t0`` is 0: every trajectory starts at GO) and the last sample is at ``duration``. The scene
node replays the samples exactly (linear interpolation); ``meta`` is descriptive (route, turns, dwell intervals ``dwells: [[t0, t1, kind], ...]``,
designed encounters) and read by the validator (``dwells`` are the only intervals in which a pedestrian may stand still) and the labeler. Optional
top-level ``pairs`` (list of ``{type: follow|group|cross, ids: [a, b], ...}``) designates pedestrian pairs that are allowed closer than
``PED_GAP_MARGIN`` and are checked against their design value (validator). The generator of the scene set is ``study_primitives``.

Non-human agents (scene type I10): a ``pedestrians[]`` entry may carry ``kind`` (``person`` default | ``robot`` | ``cart`` | ``box`` | any
string without whitespace), and for a non-person ``size: [sx, sy, h]`` (required, metres), ``model`` (``prim`` = one box of ``size``, default; or the path
of an SDF file), ``color`` (rgba, prim only). Its trajectory, clock, validator rules and GT export are those of a pedestrian; its ``radius``
defaults to half the footprint diagonal (:func:`default_radius`) instead of 0.25 m and ``size[2]`` is its height for the occlusion rule
(:attr:`PedSpec.occludes`).
"""
import copy
import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

import yaml


# Depth camera of the scot_disc robot: optical centre ahead of base_link [m] (robot yaml; the sampler and the visibility checks use it)
CAMERA_AHEAD = 0.18
# Height of the depth camera's optical centre above the floor [m] (robot xacro cam_z = H + 0.05 = 0.55, pitch 0). The camera is level, so a scripted agent
# whose top is lower than this does not occlude the centre ray to anything behind it (``PedSpec.occludes``).
CAMERA_HEIGHT = 0.55
PERSON_HEIGHT = 1.7   # [m] nominal height of a pedestrian (GT front end reports 1.7 m too)


class ScenarioError(ValueError):
    pass


@dataclass
class RobotSpec:
    start: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])  # x, y, yaw
    goal: List[float] = field(default_factory=lambda: [10.0, 0.0])
    radius: float = 0.25  # [m] robot disc radius (= planner settings.yaml robot_radius; scot_disc R 0.25 m; Jackal runs used 0.3)


@dataclass
class CameraSpec:
    # Defaults; a scene file overrides them.
    # min_depth / max_depth: sensing range as AXIAL depth z (distance along the optical axis), as the
    # depth camera clips and as the detector's max_dist limits (NOT a Euclidean range). The scene yaml
    # keys min_range / max_range are aliases (same values); both are read, both written.
    h_fov_deg: float = 87.0
    min_depth: float = 0.3
    max_depth: float = 8.0

    min_range = property(lambda self: self.min_depth)   # alias attribute names
    max_range = property(lambda self: self.max_depth)


@dataclass
class Limits:
    v_max: float = 2.0  # [m/s]
    a_max: float = 2.0  # [m/s^2]


@dataclass
class Occluder:
    id: str
    polygon: List[List[float]]


def default_radius(kind: str, size: Optional[List[float]]) -> float:
    """Disc radius used when the scene does not give one: 0.25 m for a person, half the footprint diagonal for a non-person agent."""
    if kind == "person" or size is None:
        return 0.25
    return 0.5 * math.hypot(float(size[0]), float(size[1]))


@dataclass
class PedSpec:
    """The one scripted-agent class. ``kind`` person (default) = a Gazebo actor; any other kind (``robot``, ``cart``, ``box``, ...) = a non-human
    agent that follows the same trajectory and clock but is spawned as a visual-only model (see arena_scene_node.py): ``model`` ``prim`` (a
    box of ``size`` = [sx, sy, h]) or the path of an SDF file; ``color`` rgba of the box. ``radius`` is the disc used for overlap / occlusion /
    clearance (loader default for a non-person: :func:`default_radius`)."""
    id: int
    skin: str
    trajectory: Dict[str, Any]
    radius: float = 0.25  # [m] disc radius used for overlap / occlusion / clearance
    kind: str = "person"
    model: Optional[str] = None            # non-person: "prim" or an SDF path (None = prim)
    size: Optional[List[float]] = None     # non-person: [sx, sy, h] [m]
    color: Optional[List[float]] = None    # non-person prim: rgba

    @property
    def is_person(self) -> bool:
        return self.kind == "person"

    @property
    def height_m(self) -> float:
        return PERSON_HEIGHT if self.size is None else float(self.size[2])

    @property
    def occludes(self) -> bool:
        """May hide another agent from the level depth camera (its top reaches the camera height)."""
        return self.is_person or self.height_m >= CAMERA_HEIGHT - 1e-9


@dataclass
class Scenario:
    scenario_id: str
    world: str
    seed: int
    duration: float
    dt: float = 0.05
    robot: RobotSpec = field(default_factory=RobotSpec)
    camera: CameraSpec = field(default_factory=CameraSpec)
    limits: Limits = field(default_factory=Limits)
    map_bounds: Optional[List[float]] = None  # [xmin, xmax, ymin, ymax]
    occluders: List[Occluder] = field(default_factory=list)
    pedestrians: List[PedSpec] = field(default_factory=list)
    pairs: List[Dict[str, Any]] = field(default_factory=list)  # designated pedestrian pairs, see module docstring

    def to_dict(self) -> Dict[str, Any]:
        d = {
            "scenario_id": self.scenario_id,
            "world": self.world,
            "seed": int(self.seed),
            "duration": float(self.duration),
            "dt": float(self.dt),
            "robot": {"start": list(self.robot.start), "goal": list(self.robot.goal),
                      "radius": float(self.robot.radius)},
            "camera": {"h_fov_deg": self.camera.h_fov_deg, "min_depth": self.camera.min_depth,
                       "max_depth": self.camera.max_depth,
                       # alias keys (same values)
                       "min_range": self.camera.min_depth, "max_range": self.camera.max_depth},
            "limits": {"v_max": self.limits.v_max, "a_max": self.limits.a_max},
            "map_bounds": None if self.map_bounds is None else list(self.map_bounds),
            "occluders": [{"id": o.id, "polygon": [list(map(float, p)) for p in o.polygon]}
                          for o in self.occluders],
            "pedestrians": [_ped_dict(p) for p in self.pedestrians],
        }
        if self.pairs:
            d["pairs"] = copy.deepcopy(self.pairs)
        return d


def _ped_dict(p: PedSpec) -> Dict[str, Any]:
    """One pedestrians[] entry. A person serialises without kind/model/size/color keys."""
    d = {"id": int(p.id), "skin": p.skin, "radius": float(p.radius)}
    if not p.is_person:
        d["kind"] = p.kind
        if p.model is not None:
            d["model"] = p.model
        d["size"] = [float(v) for v in p.size]
        if p.color is not None:
            d["color"] = [float(v) for v in p.color]
    d["trajectory"] = copy.deepcopy(p.trajectory)
    return d


def _req(d: Dict[str, Any], key: str, where: str):
    if key not in d:
        raise ScenarioError("%s: missing key '%s'" % (where, key))
    return d[key]


def scenario_from_dict(d: Dict[str, Any]) -> Scenario:
    where = "scenario"
    scn = Scenario(
        scenario_id=str(_req(d, "scenario_id", where)),
        world=str(_req(d, "world", where)),
        seed=int(d.get("seed", 0)),
        duration=float(_req(d, "duration", where)),
        dt=float(d.get("dt", 0.05)),
    )
    if scn.duration <= 0 or scn.dt <= 0:
        raise ScenarioError("duration and dt must be positive")
    r = d.get("robot", {}) or {}
    scn.robot = RobotSpec(start=[float(v) for v in r.get("start", [0.0, 0.0, 0.0])],
                          goal=[float(v) for v in r.get("goal", [10.0, 0.0])],
                          radius=float(r.get("radius", 0.25)))
    c = d.get("camera", {}) or {}
    scn.camera = CameraSpec(float(c.get("h_fov_deg", 87.0)), float(c.get("min_depth", c.get("min_range", 0.3))),
                            float(c.get("max_depth", c.get("max_range", 8.0))))
    l = d.get("limits", {}) or {}
    scn.limits = Limits(float(l.get("v_max", 2.0)), float(l.get("a_max", 2.0)))
    mb = d.get("map_bounds")
    scn.map_bounds = None if mb is None else [float(v) for v in mb]
    for o in d.get("occluders", []) or []:
        poly = [[float(p[0]), float(p[1])] for p in _req(o, "polygon", "occluder")]
        if len(poly) < 3:
            raise ScenarioError("occluder %s: polygon needs >= 3 vertices" % o.get("id"))
        scn.occluders.append(Occluder(str(_req(o, "id", "occluder")), poly))
    seen = set()
    for p in d.get("pedestrians", []) or []:
        pid = int(_req(p, "id", "pedestrian"))
        if pid in seen:
            raise ScenarioError("duplicate pedestrian id %d" % pid)
        seen.add(pid)
        traj = dict(_req(p, "trajectory", "pedestrian %d" % pid))
        ttype = _req(traj, "type", "pedestrian %d trajectory" % pid)
        if ttype != "timed":
            raise ScenarioError("pedestrian %d: unknown trajectory type '%s'" % (pid, ttype))
        xy = _req(traj, "xy", "pedestrian %d trajectory" % pid)
        if len(xy) < 2:
            raise ScenarioError("pedestrian %d: timed trajectories need >= 2 samples" % pid)
        traj["xy"] = [[float(q[0]), float(q[1])] for q in xy]
        traj["t0"] = float(traj.get("t0", 0.0))
        traj["dt"] = float(traj.get("dt", scn.dt))
        traj["meta"] = dict(traj.get("meta", {}) or {})
        if abs(traj["t0"]) > 1e-9 or traj["dt"] <= 0:
            raise ScenarioError("pedestrian %d: timed trajectory needs t0 = 0 (it starts at GO) and dt > 0" % pid)
        if abs(traj["dt"] * (len(traj["xy"]) - 1) - scn.duration) > 1e-6:
            raise ScenarioError("pedestrian %d: the last timed sample must be at the scenario duration" % pid)
        kind = str(p.get("kind", "person"))
        if not kind or kind != kind.strip() or any(ch.isspace() for ch in kind):
            raise ScenarioError("pedestrian %d: kind must be a non-empty string without whitespace, got %r" % (pid, kind))
        model, size, color = p.get("model"), p.get("size"), p.get("color")
        if kind == "person":
            if model is not None or size is not None or color is not None:
                raise ScenarioError("pedestrian %d: model / size / color are for non-person kinds only (kind: person is the Gazebo actor)" % pid)
        else:
            if size is None or len(size) != 3 or any(float(v) <= 0 for v in size):
                raise ScenarioError("pedestrian %d (kind %s): size [sx, sy, h] (all > 0, metres) is required" % (pid, kind))
            size = [float(v) for v in size]
            model = "prim" if model is None else str(model)
            if color is not None:
                if len(color) != 4 or any(not 0.0 <= float(v) <= 1.0 for v in color):
                    raise ScenarioError("pedestrian %d: color must be rgba in [0, 1]" % pid)
                color = [float(v) for v in color]
            if model == "prim" and "model" not in p:
                model = None      # absent stays absent (round trip); None means prim
        radius = float(p["radius"]) if "radius" in p else default_radius(kind, size)
        scn.pedestrians.append(PedSpec(id=pid, skin=str(p.get("skin", "")), trajectory=traj, radius=radius,
                                       kind=kind, model=model, size=size, color=color))
    ids = set(q.id for q in scn.pedestrians)
    for pr in d.get("pairs", []) or []:
        pr = dict(pr)
        if len(pr.get("ids", [])) != 2 or not set(pr["ids"]) <= ids or pr.get("type") not in ("follow", "group", "cross"):
            raise ScenarioError("pairs: need {type: follow|group|cross, ids: [a, b]} with known pedestrian ids, got %s" % pr)
        pr["ids"] = [int(i) for i in pr["ids"]]
        scn.pairs.append(pr)
    return scn


def load_scenario(path: str) -> Scenario:
    with open(path) as f:
        return scenario_from_dict(yaml.load(f, Loader=yaml.CSafeLoader))
