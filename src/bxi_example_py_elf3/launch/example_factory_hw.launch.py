import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_path("bxi_example_py_elf3")
    state_machine_config = os.path.join(
        pkg_share,
        "config/elf3_factory_state_machine.yaml",
    )
    suspended_tests_config = os.path.join(
        pkg_share,
        "config/suspended_tests.yaml",
    )
    factory_mods_dir = os.path.join(pkg_share, "factory_mods")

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
                    suspended_tests_config,
                    {"/topic_prefix": "hardware/"},
                    {"/state_machine_config": state_machine_config},
                    {"/extra_mod_paths": factory_mods_dir},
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
