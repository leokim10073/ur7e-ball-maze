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
    assert perform_substitutions(LaunchContext(), args["exposure"].default_value) == "auto"  # by level, below
    assert perform_substitutions(LaunchContext(), args["gain"].default_value) == "200"      # the shell's wins
    assert "c922_setup" in (LAUNCH / name).read_text()


def _scoped_include_setup(camera_module, lc):
    """c922_setup_after's OpaqueFunction run inside a scope that is popped before the timer fires, as
    full_chain.launch.py's GroupAction(scoped=True) include does. Returns its actions and the context."""
    from launch.actions import ExecuteProcess
    from launch.conditions import IfCondition
    from launch.substitutions import LaunchConfiguration
    ctx = LaunchContext()
    ctx._push_launch_configurations()
    ctx.launch_configurations.update(lc)
    out = camera_module.c922_setup_after(ExecuteProcess(cmd=["true"]), IfCondition(LaunchConfiguration("c922_setup")))
    acts = out.execute(ctx) or []
    ctx._pop_launch_configurations()   # the scope ends; the timer fires after this
    return acts, ctx


@pytest.fixture
def camera_module():
    """camera.launch.py as a module (its file name has dots)."""
    spec = importlib.util.spec_from_file_location("camera_launch", LAUNCH / "camera.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_c922_setup_resolves_its_arguments_inside_a_scoped_include(camera_module):
    """2026-12-08: full_chain.launch.py includes real.launch.py in a scoped group; the setup's
    LaunchConfiguration('exposure') was resolved only when its timer fired, after the scope, and the
    launch died with "launch configuration 'exposure' does not exist"."""
    from launch.actions import RegisterEventHandler
    acts, ctx = _scoped_include_setup(camera_module, {"c922_setup": "true", "video_device": "/dev/video6",
                                       "exposure": "125", "gain": "140"})
    assert "exposure" not in ctx.launch_configurations   # popped, as after full_chain's include
    assert len(acts) == 1 and isinstance(acts[0], RegisterEventHandler)
    timer = acts[0].event_handler._OnActionEventBase__actions_on_event[0]
    setup = timer.actions[0]
    # Everything the process needs is plain text now, so the empty (popped) context resolves it.
    env = {perform_substitutions(ctx, k): perform_substitutions(ctx, v) for k, v in setup.additional_env}
    assert env == {"EXPOSURE": "125", "GAIN": "140"}
    cmd = [perform_substitutions(ctx, c) for c in setup.cmd]
    assert cmd[-1] == "/dev/video6" and cmd[0].endswith("c922_setup.sh")


def test_c922_setup_false_adds_nothing(camera_module):
    acts, _ = _scoped_include_setup(camera_module, {"c922_setup": "false", "video_device": "/dev/video6",
                                     "exposure": "125", "gain": "140"})
    assert acts == []


def _setup_env(camera_module, lc):
    acts, ctx = _scoped_include_setup(camera_module, {"c922_setup": "true", "video_device": "/dev/video6",
                                                      "gain": "140", **lc})
    setup = acts[0].event_handler._OnActionEventBase__actions_on_event[0].actions[0]
    return {perform_substitutions(ctx, k): perform_substitutions(ctx, v) for k, v in setup.additional_env}


@pytest.mark.parametrize("level, exposure", [("L1", "125"), ("L2", "150"), ("L3", "125")])
def test_exposure_auto_follows_the_level(camera_module, level, exposure):
    """2026-12-09: L2's board is darker; at 125 the C922 drops to 30 fps there, at 150 it keeps ~59 fps.
    L1 ran at 125 (150 is untested there), so only L2 gets 150."""
    assert _setup_env(camera_module, {"exposure": "auto", "level": level})["EXPOSURE"] == exposure


def test_exposure_auto_without_a_level_is_125(camera_module):
    """camera.launch.py on its own has no level argument."""
    assert _setup_env(camera_module, {"exposure": "auto"})["EXPOSURE"] == "125"


def test_an_explicit_exposure_wins_over_the_level(camera_module):
    """exposure:=166 on the command line, or EXPOSURE=166 in the shell (the argument's default)."""
    assert _setup_env(camera_module, {"exposure": "166", "level": "L2"})["EXPOSURE"] == "166"
    assert _setup_env(camera_module, {"exposure": "125", "level": "L2"})["EXPOSURE"] == "125"
