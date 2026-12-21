from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from remote_py_test import remote_py_test  # noqa: E402


@pytest.mark.parametrize("args", [
    ["--speeed", "0"],
    ["--speed", "nan"],
    ["--speed", "inf"],
    ["--delay-sec", "nan"],
    ["--period-sec", "0"],
])
def test_reject_invalid_arguments_before_ros_init(monkeypatch, args):
    def unexpected_init(**kwargs):
        pytest.fail("invalid input reached ROS initialization")

    monkeypatch.setattr(remote_py_test.rclpy, "init", unexpected_init)
    with pytest.raises(SystemExit) as exc:
        remote_py_test.main(args)
    assert exc.value.code == 2


def test_preserve_ros_args(monkeypatch):
    args = ["--speed", "0", "--ros-args", "-r", "__node:=test_node"]

    def intercept_init(**kwargs):
        assert kwargs["args"][1:] == args
        raise RuntimeError("intercepted")

    monkeypatch.setattr(remote_py_test.rclpy, "init", intercept_init)
    with pytest.raises(RuntimeError, match="intercepted"):
        remote_py_test.main(args)
