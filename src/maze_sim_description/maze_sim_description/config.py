"""Load and validate sim.yaml. Every key is required, except the optional `floor` section; a bad
value raises ConfigError whose message starts with the dotted key, e.g. "camera.fps: expected a
positive integer"."""

from dataclasses import dataclass
from typing import Optional
from pathlib import Path

import numpy as np
import yaml


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class CameraConfig:
    position: tuple
    look_at: tuple
    up: tuple
    resolution: tuple
    fps: int
    hfov_deg: float


@dataclass(frozen=True)
class RobotConfig:
    ur_type: str
    initial_joints: tuple


@dataclass(frozen=True)
class GripperConfig:
    closed_position: float
    force_limit: float


@dataclass(frozen=True)
class Pose:
    xyz: tuple
    rpy: tuple


@dataclass(frozen=True)
class GoalHole:
    center: tuple
    radius: float


@dataclass(frozen=True)
class BoardConfig:
    mesh_dir: str  # from the selected level
    units: str
    grasp_offset: Pose
    mass: float
    surface_friction: tuple
    goal_hole: GoalHole  # from the selected level


@dataclass(frozen=True)
class BallConfig:
    radius: float
    mass: float
    start: tuple  # from the selected level
    friction: tuple


@dataclass(frozen=True)
class PhysicsConfig:
    timestep: float
    real_time_factor: float
    noslip_iterations: int


@dataclass(frozen=True)
class FloorConfig:
    """The real floor's slopes, rolling loss and stiction (floor_field.py). Optional: without a
    `floor` section the sim floor is MuJoCo's, flat."""
    coulomb_mps2: float
    stiction_deg: float
    stick_speed: float
    slope_bias_deg: tuple
    field_rms_deg: float
    field_wavelength_mm: tuple
    waves: int
    seed: int


@dataclass(frozen=True)
class SimConfig:
    camera: CameraConfig
    robot: RobotConfig
    gripper: GripperConfig
    board: BoardConfig
    ball: BallConfig
    physics: PhysicsConfig
    level: str
    floor: Optional[FloorConfig] = None


def _is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _vec(n):
    def check(v):
        if not (isinstance(v, list) and len(v) == n and all(_is_num(x) for x in v)):
            raise ValueError(f"expected a list of {n} numbers")
        return tuple(float(x) for x in v)
    return check


def _num(lo=None, hi=None, lo_open=True):
    def check(v):
        if not _is_num(v):
            raise ValueError("expected a number")
        if lo is not None and (v <= lo if lo_open else v < lo):
            raise ValueError(f"must be {'>' if lo_open else '>='} {lo}")
        if hi is not None and v > hi:
            raise ValueError(f"must be <= {hi}")
        return float(v)
    return check


def _pos_int(v):
    if not (isinstance(v, int) and not isinstance(v, bool) and v > 0):
        raise ValueError("expected a positive integer")
    return v


def _nonneg_int(v):
    if not (isinstance(v, int) and not isinstance(v, bool) and v >= 0):
        raise ValueError("expected an integer >= 0")
    return v


def _resolution(v):
    if not (isinstance(v, list) and len(v) == 2 and all(isinstance(x, int) and x > 0 for x in v)):
        raise ValueError("expected [width, height] in pixels")
    return tuple(v)


def _friction(v):
    t = _vec(3)(v)
    if any(x < 0 for x in t):
        raise ValueError("friction values must be >= 0")
    return t


def _choice(*options):
    def check(v):
        if v not in options:
            raise ValueError(f"expected one of {', '.join(options)}")
        return v
    return check


def _str(v):
    if not isinstance(v, str) or not v:
        raise ValueError("expected a non-empty string")
    return v


def _section(d, key, schema):
    """Validate dict d against {field: checker or (sub_schema, ctor)}; return kwargs."""
    if not isinstance(d, dict):
        raise ConfigError(f"{key}: expected a mapping")
    for k in d:
        if k not in schema:
            raise ConfigError(f"{key}.{k}: unknown key")
    out = {}
    for field, check in schema.items():
        path = f"{key}.{field}"
        if field not in d:
            raise ConfigError(f"{path}: missing")
        if isinstance(check, tuple):
            sub_schema, ctor = check
            out[field] = ctor(**_section(d[field], path, sub_schema))
        else:
            try:
                out[field] = check(d[field])
            except ValueError as e:
                raise ConfigError(f"{path}: {e}") from None
    return out


SCHEMA = {
    "camera": ({
        "position": _vec(3),
        "look_at": _vec(3),
        "up": _vec(3),
        "resolution": _resolution,
        "fps": _pos_int,
        "hfov_deg": _num(0.0, 179.0),
    }, CameraConfig),
    "robot": ({
        "ur_type": _choice("ur7e"),
        "initial_joints": _vec(6),
    }, RobotConfig),
    "gripper": ({
        "closed_position": _num(0.0, 1.0, lo_open=False),
        "force_limit": _num(0.0),
    }, GripperConfig),
    "board": ({
        "units": _choice("mm", "m"),
        "grasp_offset": ({"xyz": _vec(3), "rpy": _vec(3)}, Pose),
        "mass": _num(0.0),
        "surface_friction": _friction,
    }, BoardConfig),
    "ball": ({
        "radius": _num(0.0),
        "mass": _num(0.0),
        "friction": _friction,
    }, BallConfig),
    "physics": ({
        "timestep": _num(0.0),
        "real_time_factor": _num(0.0),
        "noslip_iterations": _nonneg_int,
    }, PhysicsConfig),
}

def _wavelengths(v):
    lo, hi = _vec(2)(v)
    if not 0 < lo <= hi:
        raise ValueError("expected [min, max] with 0 < min <= max")
    return (lo, hi)


FLOOR_SCHEMA = {
    "coulomb_mps2": _num(0.0, lo_open=False),
    "stiction_deg": _num(0.0, 10.0, lo_open=False),
    "stick_speed": _num(0.0, lo_open=False),
    "slope_bias_deg": _vec(2),
    "field_rms_deg": _num(0.0, 10.0, lo_open=False),
    "field_wavelength_mm": _wavelengths,
    "waves": _nonneg_int,
    "seed": _nonneg_int,
}

# One entry of the top-level `levels:` block; the selected one fills board.mesh_dir,
# board.goal_hole and ball.start.
LEVEL_SCHEMA = {
    "mesh_dir": _str,
    "goal_hole": ({"center": _vec(2), "radius": _num(0.0)}, GoalHole),
    "ball_start": _vec(2),
}

# Keys that used to live in board / ball, and where they went.
MOVED_KEYS = {
    ("board", "mesh_dir"): "mesh_dir",
    ("board", "goal_hole"): "goal_hole",
    ("ball", "start"): "ball_start",
}


def _check_camera_geometry(cam):
    view = np.subtract(cam.look_at, cam.position)
    if np.linalg.norm(view) < 1e-9:
        raise ConfigError("camera.look_at: must differ from camera.position")
    up = np.asarray(cam.up)
    if np.linalg.norm(up) < 1e-9:
        raise ConfigError("camera.up: must be a non-zero vector")
    if np.linalg.norm(np.cross(view / np.linalg.norm(view), up / np.linalg.norm(up))) < 1e-6:
        raise ConfigError("camera.up: must not be parallel to the viewing direction")


def load_sim_config(path, level="L1"):
    path = Path(path)
    try:
        raw = yaml.safe_load(path.read_text())
    except yaml.YAMLError as e:
        raise ConfigError(f"sim.yaml: not valid YAML ({e})") from None
    if not isinstance(raw, dict):
        raise ConfigError("sim.yaml: expected a mapping at the top level")
    for k in raw:
        if k not in SCHEMA and k not in ("levels", "floor"):
            raise ConfigError(f"{k}: unknown key")
    for (section, key), new in MOVED_KEYS.items():
        if isinstance(raw.get(section), dict) and key in raw[section]:
            raise ConfigError(f"{section}.{key}: moved to levels.<level>.{new}")
    if "levels" not in raw:
        raise ConfigError("levels: missing")
    if not isinstance(raw["levels"], dict) or not raw["levels"]:
        raise ConfigError("levels: expected a mapping of level name to settings")
    levels = {
        name: _section(entry, f"levels.{name}", LEVEL_SCHEMA)
        for name, entry in raw["levels"].items()
    }
    if level not in levels:
        raise ConfigError(f"level {level!r}: not in sim.yaml levels (have {', '.join(map(str, levels))})")
    chosen = levels[level]
    sections = {}
    for name, (schema, ctor) in SCHEMA.items():
        if name not in raw:
            raise ConfigError(f"{name}: missing")
        kwargs = _section(raw[name], name, schema)
        if name == "board":
            kwargs.update(mesh_dir=chosen["mesh_dir"], goal_hole=chosen["goal_hole"])
        elif name == "ball":
            kwargs.update(start=chosen["ball_start"])
        sections[name] = ctor(**kwargs)
    floor = FloorConfig(**_section(raw["floor"], "floor", FLOOR_SCHEMA)) if "floor" in raw else None
    cfg = SimConfig(**sections, level=level, floor=floor)
    _check_camera_geometry(cfg.camera)
    return cfg


def _share_dir(package):
    from ament_index_python.packages import get_package_share_directory

    return get_package_share_directory(package)


def resolve_path(value, base_dir, share_dir=_share_dir):
    """board.mesh_dir as a filesystem path: package://<pkg>/<rest>, absolute, or relative to
    the directory of the sim.yaml that names it."""
    if value.startswith("package://"):
        package, _, rest = value[len("package://"):].partition("/")
        try:
            return Path(share_dir(package)) / rest
        except LookupError:
            raise ConfigError(f"board.mesh_dir: package {package!r} not found") from None
    return Path(base_dir) / value
