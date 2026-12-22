from pathlib import Path
import runpy
from unittest.mock import patch

import pytest
import yaml

pytest.importorskip("launch")
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration


SRC = Path(__file__).resolve().parents[2]


def load_launch(package, filename):
    return runpy.run_path(str(SRC / package / "launch" / filename))


def bridge_parameters(context):
    bridge = load_launch("rv_serial", "chassis_bridge.launch.py")
    with patch.dict(bridge["generate_launch_description"].__globals__,
                    get_package_share_directory=lambda pkg: str(SRC / pkg)):
        actions = bridge["generate_launch_description"]().entities
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    with patch.dict(bridge["_bridge"].__globals__, Node=lambda **kwargs: kwargs):
        node, = bridge["_bridge"](context)
    source, overrides = node["parameters"]
    params = yaml.safe_load(Path(source.perform(context)).read_text(encoding="utf-8"))
    return params["chassis_bridge_node"]["ros__parameters"] | overrides


@pytest.mark.parametrize("lio,expected", [("true", False), ("false", True)])
@pytest.mark.parametrize("custom", [False, True])
def test_chassis_config(lio, expected, custom, tmp_path):
    context = LaunchContext()
    context.launch_configurations["use_point_lio"] = lio
    if custom:
        # The caller may omit publish_odom_tf entirely.
        path = tmp_path / "custom.yaml"
        path.write_text("chassis_bridge_node:\n  ros__parameters:\n    baud_rate: 115200\n")
        context.launch_configurations["params_file"] = str(path)
    bringup = load_launch("sentry_bringup", "nano_b_sentry.launch.py")
    with patch.dict(bringup["generate_launch_description"].__globals__,
                    get_package_share_directory=lambda pkg: str(SRC / pkg)):
        actions = bringup["generate_launch_description"]().entities
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            include, = action.execute(context)
            for name, value in include.launch_arguments:
                SetLaunchConfiguration(name, value).execute(context)
            break
    actual = bridge_parameters(context)
    assert actual["publish_odom_tf"] is expected
    assert actual["baud_rate"] == (115200 if custom else 921600)


def test_standalone_preserves_yaml(tmp_path):
    path = tmp_path / "standalone.yaml"
    path.write_text("chassis_bridge_node:\n  ros__parameters:\n    publish_odom_tf: true\n")
    context = LaunchContext()
    context.launch_configurations["params_file"] = str(path)
    assert bridge_parameters(context)["publish_odom_tf"] is True
