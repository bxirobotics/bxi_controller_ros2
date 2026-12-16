from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "launch_example",
                default_value="false",
                description="Also launch the bxi_example_bms subscriber demo node.",
            ),
            Node(
                package="bxi_bms",
                executable="bxi_bms",
                name="bxi_bms",
                output="screen",
                output_format="{line}",
                emulate_tty=True,
            ),
            Node(
                package="bxi_example_bms",
                executable="bxi_example_bms",
                name="bxi_example_bms",
                output="screen",
                output_format="{line}",
                emulate_tty=True,
                condition=IfCondition(LaunchConfiguration("launch_example")),
            ),
        ]
    )
