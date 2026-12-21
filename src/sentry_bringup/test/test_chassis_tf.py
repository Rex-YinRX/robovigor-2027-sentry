from pathlib import Path
import runpy

import pytest
import yaml

pytest.importorskip("launch")
from launch import LaunchContext


@pytest.mark.parametrize("lio,expected", [("true", False), ("false", True)])
def test_wheel_tf_only_without_point_lio(lio, expected, tmp_path):
    launch = Path(__file__).resolve().parents[1] / "launch" / "nano_b_sentry.launch.py"
    chassis = runpy.run_path(str(launch))["_chassis"]
    context = LaunchContext()
    context.launch_configurations["use_point_lio"] = lio
    (tmp_path / "config").mkdir()
    (tmp_path / "config" / "serial_params.yaml").write_text(
        "chassis_bridge_node:\n  ros__parameters:\n    publish_odom_tf: false\n    baud_rate: 921600\n"
    )
    include, = chassis(context, tmp_path)
    params = dict(include.launch_arguments)["params_file"]
    generated = Path(context.perform_substitution(params))
    try:
        actual = yaml.safe_load(generated.read_text())["chassis_bridge_node"]["ros__parameters"]
        assert actual == {"publish_odom_tf": expected, "baud_rate": 921600}
    finally:
        generated.unlink()
