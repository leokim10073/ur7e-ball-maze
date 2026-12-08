"""The launch files' `tracker` switch, without a ROS graph: real.launch.py puts usb_cam and the C++
tracker in one component container; perception.launch.py picks the C++ or the Python node."""

import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
from launch_ros.actions import ComposableNodeContainer, Node

LAUNCH = Path(__file__).resolve().parents[1] / "launch"


def _load(name):
    spec = importlib.util.spec_from_file_location(name.replace(".", "_"), LAUNCH / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def _walk(entities):
    for e in entities:
        yield e
        sub = getattr(e, "entities", None) or getattr(e, "get_sub_entities", lambda: [])()
        if sub:
            yield from _walk(sub)


def _tracker_default(ld):
    args = {e.name: e for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    assert "tracker" in args, "no `tracker` launch argument"
    return perform_substitutions(LaunchContext(), args["tracker"].default_value)


@pytest.mark.parametrize("name", ["real.launch.py", "perception.launch.py"])
def test_tracker_argument_defaults_to_cpp(name):
    assert _tracker_default(_load(name)) == "cpp"


def test_real_launch_has_one_container_with_camera_and_tracker():
    ld = _load("real.launch.py")
    containers = [e for e in _walk(ld.entities) if isinstance(e, ComposableNodeContainer)]
    assert len(containers) == 1
    c = containers[0]
    plugins = [perform_substitutions(LaunchContext(), d.node_plugin) for d in c._ComposableNodeContainer__composable_node_descriptions]
    assert any("usb_cam::UsbCamNode" in str(p) for p in plugins)
    assert any("maze_perception_cpp::BallTracker" in str(p) for p in plugins)
    for d in c._ComposableNodeContainer__composable_node_descriptions:
        flags = {perform_substitutions(LaunchContext(), k): v
                 for extra in d.extra_arguments for k, v in extra.items()}
        assert flags.get("use_intra_process_comms") is True


def test_perception_launch_has_cpp_and_py_tracker_nodes():
    ld = _load("perception.launch.py")
    names = [e.node_executable if isinstance(e.node_executable, str)
             else perform_substitutions(LaunchContext(), e.node_executable)
             for e in _walk(ld.entities) if isinstance(e, Node)]
    assert "ball_tracker_cpp" in names
    assert "ball_tracker" in names


def test_container_default_is_not_single_threaded():
    ld = _load("real.launch.py")
    args = {e.name: e for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    default = perform_substitutions(LaunchContext(), args["container"].default_value)
    assert default in ("component_container_isolated", "component_container_mt")


@pytest.mark.parametrize("name", ["real.launch.py", "camera.launch.py"])
def test_camera_launches_run_c922_setup_after_the_camera_starts(name, monkeypatch):
    """usb_cam resets the C922's controls at every start, so the launch reruns c922_setup.sh itself."""
    from launch.actions import RegisterEventHandler
    from launch.event_handlers import OnProcessStart

    ld = _load(name)
    args = {e.name: e for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    assert perform_substitutions(LaunchContext(), args["c922_setup"].default_value) == "true"
    monkeypatch.delenv("EXPOSURE", raising=False)
    monkeypatch.setenv("GAIN", "200")
    assert perform_substitutions(LaunchContext(), args["exposure"].default_value) == "125"  # the lab's value
    assert perform_substitutions(LaunchContext(), args["gain"].default_value) == "200"      # the shell's wins
    handlers = [e.event_handler for e in ld.entities
                if isinstance(e, RegisterEventHandler) and isinstance(e.event_handler, OnProcessStart)]
    assert len(handlers) == 1
    assert "c922_setup" in (LAUNCH / name).read_text()
