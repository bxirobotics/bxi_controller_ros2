import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    state_machine_config = os.path.join(
        get_package_share_path("bxi_example_py_elf3"),
        "config/elf3_state_machine.yaml",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "imu_runtime_timeout_sec",
                default_value="1.0",
                description="Seconds without IMU data before locked protection",
            ),
            Node(
                package="bxi_example_py_elf3",
                executable="bxi_example_py_elf3_demo",
                name="bxi_example_py_elf3_demo",
                output="screen",
                output_format="{line}",
                parameters=[
                    {"/topic_prefix": "hardware/"},
                    {"/state_machine_config": state_machine_config},
                    {
                        "/imu_runtime_timeout_sec": LaunchConfiguration(
                            "imu_runtime_timeout_sec"
                        )
                    },
                ],
                emulate_tty=False,
                sigkill_timeout="18.0",
            ),
        ]
    )
