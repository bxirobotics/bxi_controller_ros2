import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    onnx_file_name = "mods/com.bxi.basic_actions/assets/model_normal.onnx"
    onnx_file = os.path.join(get_package_share_path("bxi_example_py_elf3"), onnx_file_name)

    return LaunchDescription(
        [
            Node(
                package="bxi_example_py_elf3",
                executable="bxi_example_py_elf3_mjlab",
                name="bxi_example_py_elf3_mjlab",
                output="screen",
                output_format="{line}",
                parameters=[
                    {"/topic_prefix": "hardware/"},
                    {"/onnx_file": onnx_file},
                ],
                emulate_tty=True,
                sigkill_timeout="18.0",
            ),
        ]
    )
