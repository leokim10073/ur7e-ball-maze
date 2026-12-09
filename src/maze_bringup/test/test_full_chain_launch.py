"""full_chain.launch.py's `tracker` switch on the robot, without a ROS graph: tracker:=cpp includes
real.launch.py (usb_cam and the C++ tracker in one container) and no separate camera or perception launch;
tracker:=py keeps camera.launch.py + perception.launch.py."""

import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.utilities import perform_substitutions

LAUNCH = Path(__file__).resolve().parents[1] / "launch" / "full_chain.launch.py"

DEFAULTS = {
    "sim": "false", "controller": "none", "controller_config": "", "level": "L1", "ball_radius": "0.0125",
    "viewer": "false", "sim_config": "", "video_device": "/dev/video2", "camera_info_url": "file:///c.yaml",
    "tracker": "cpp", "tilt_params": "", "report": "false", "label": "", "exit_after_run": "false",
}


def _module():
    spec = importlib.util.spec_from_file_location("full_chain_launch", LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    class _Path:  # no installed share dirs needed: only the include arguments are looked at
        def __init__(self, *parts):
            self.parts = parts

        def perform(self, context):
            return "/share/" + "/".join(self.parts)

    module._share = lambda pkg, *parts: _Path(pkg, *parts)
    return module


def _walk(entities):
    for e in entities:
        yield e
        sub = getattr(e, "get_sub_entities", lambda: [])()
        if sub:
            yield from _walk(sub)


def _text(context, value):
    if isinstance(value, str):
        return value
    if isinstance(value, (list, tuple)):
        return "".join(_text(context, v) for v in value)
    return value.perform(context)


def _includes(**overrides):
    """{launch file name: {argument: value}} that full_chain includes with these arguments."""
    context = LaunchContext()
    context.launch_configurations.update({**DEFAULTS, **overrides})
    out = {}
    for e in _walk(_module()._setup(context)):
        if isinstance(e, IncludeLaunchDescription):
            # PathJoinSubstitution([FindPackageShare(pkg), "launch", name]): the file name is its last part
            name = _text(context, e.launch_description_source._LaunchDescriptionSource__location[0].substitutions[-1])
            args = {perform_substitutions(context, k if isinstance(k, list) else [k]) if not isinstance(k, str) else k:
                    _text(context, v) for k, v in e.launch_arguments}
            out[name] = args
    return out


def test_tracker_argument_defaults_to_cpp():
    ld = _module().generate_launch_description()
    args = {e.name: e for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    assert perform_substitutions(LaunchContext(), args["tracker"].default_value) == "cpp"


def test_robot_cpp_uses_the_real_launch_container_layout():
    inc = _includes(tracker="cpp")
    assert "real.launch.py" in inc
    assert "camera.launch.py" not in inc and "perception.launch.py" not in inc
    real = inc["real.launch.py"]
    assert real["tracker"] == "cpp"
    assert real["video_device"] == "/dev/video2"
    assert real["camera_info_url"] == "file:///c.yaml"
    assert real["ball_radius"] == "0.0125" and real["level"] == "L1"
    assert "tilt_control.launch.py" in inc


def test_robot_py_keeps_the_old_layout():
    inc = _includes(tracker="py")
    assert "real.launch.py" not in inc
    assert inc["camera.launch.py"]["video_device"] == "/dev/video2"
    assert inc["perception.launch.py"]["tracker"] == "py"
    assert inc["perception.launch.py"]["use_sim_time"] == "false"


def test_unknown_tracker_is_refused():
    with pytest.raises(RuntimeError, match="tracker"):
        _includes(tracker="rust")


def _fastdds(monkeypatch, **overrides):
    """The FASTRTPS_DEFAULT_PROFILES_FILE values full_chain sets, and the index of each among its
    top-level actions (it has to come before the launches it is for)."""
    monkeypatch.delenv("FASTRTPS_DEFAULT_PROFILES_FILE", raising=False)
    context = LaunchContext()
    context.launch_configurations.update({**DEFAULTS, **overrides})
    out = []
    for i, e in enumerate(_module()._setup(context)):
        if isinstance(e, SetEnvironmentVariable) and _text(context, e.name) == "FASTRTPS_DEFAULT_PROFILES_FILE":
            out.append((i, _text(context, e.value)))
    return out


def test_sim_uses_the_shared_memory_dds_profile(monkeypatch):
    # 1280x720 images are past Fast DDS's default 0.5 MB shared memory segment: best-effort
    # subscribers got 25 of 62.5 frames per second. The profile is set before the sim starts.
    assert _fastdds(monkeypatch, sim="true") == [(0, "/share/maze_sim_bringup/config/fastdds_sim.xml")]


def test_robot_leaves_the_dds_profile_alone(monkeypatch):
    assert _fastdds(monkeypatch, sim="false") == []


def test_sim_keeps_a_dds_profile_set_by_the_user(monkeypatch):
    monkeypatch.setenv("FASTRTPS_DEFAULT_PROFILES_FILE", "/mine.xml")
    context = LaunchContext()
    context.launch_configurations.update({**DEFAULTS, "sim": "true"})
    assert not any(isinstance(e, SetEnvironmentVariable) for e in _module()._setup(context))
