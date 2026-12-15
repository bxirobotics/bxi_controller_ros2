# Copyright 2026 BXI Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import glob
import os
import shlex

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory("bxi_imu")
    module_root = os.path.join(package_share, "modules")
    module_configs = sorted(glob.glob(os.path.join(module_root, "*", "config.yaml")))

    candidates = []
    for config_path in module_configs:
        with open(config_path, "r", encoding="utf-8") as config_file:
            document = yaml.safe_load(config_file) or {}
        parameters = document.get("imu_module", {}).get("ros__parameters", {})
        driver = str(parameters.get("driver", "")).strip()
        port = str(parameters.get("port", "")).strip()
        baudrate = int(parameters.get("baudrate", 921600))
        priority = int(parameters.get("priority", 0))
        fallback_ports = parameters.get("fallback_ports", [])
        if not isinstance(fallback_ports, list):
            raise ValueError(f"fallback_ports must be a list in {config_path}")
        ports = [port, *(str(item).strip() for item in fallback_ports)]
        if driver and port:
            axis_mapping = str(parameters.get("axis_mapping", "identity"))
            frequency = float(parameters.get("imu_frequency_hz", 200.0))
            timeout_multiplier = float(parameters.get("imu_timeout_multiplier", 1.5))
            for candidate_port in dict.fromkeys(ports):
                if not candidate_port:
                    raise ValueError(f"empty IMU port in {config_path}")
                candidates.append(
                    "|".join(
                        [
                            driver,
                            candidate_port,
                            str(baudrate),
                            axis_mapping,
                            str(frequency),
                            str(timeout_multiplier),
                            str(parameters.get("frame_id", "imu_link")),
                            str(parameters.get("imu_topic", "/hardware/imu_data")),
                            str(parameters.get("euler_topic", "/euler_data")),
                            str(parameters.get("magnetic_topic", "/magnetic_data")),
                            str(parameters.get("temperature_topic", "/temp_data")),
                            str(parameters.get("pressure_topic", "/pressure_data")),
                            str(parameters.get("imu_enabled", True)).lower(),
                            str(parameters.get("quaternion_norm_tolerance", 0.1)),
                            str(parameters.get("euler_enabled", False)).lower(),
                            str(parameters.get("magnetic_enabled", False)).lower(),
                            str(parameters.get("temperature_enabled", False)).lower(),
                            str(parameters.get("pressure_enabled", False)).lower(),
                            str(parameters.get("imu_record_enabled", False)).lower(),
                            str(parameters.get("imu_record_dir", "/var/log/bxi_log/imu/data")),
                            str(parameters.get("imu_record_max_files", 10)),
                            str(priority),
                        ]
                    )
                )

    if not candidates:
        raise RuntimeError(f"No IMU module config found under {module_root}")

    imu_prefix = []
    imu_cpu = os.environ.get("BXI_IMU_CPU", "").strip()
    imu_prio_raw = os.environ.get("BXI_IMU_RT_PRIO", "").strip()
    try:
        imu_prio = int(imu_prio_raw) if imu_prio_raw else 0
    except ValueError:
        imu_prio = 0
    if imu_prio > 0 and os.geteuid() == 0:
        imu_prefix.extend(["chrt", "-f", str(min(max(imu_prio, 1), 99))])
    if imu_cpu:
        imu_prefix.extend(["taskset", "-c", imu_cpu])

    return LaunchDescription(
        [
            DeclareLaunchArgument("driver", default_value="auto"),
            DeclareLaunchArgument("port", default_value="auto"),
            DeclareLaunchArgument("baudrate", default_value="921600"),
            DeclareLaunchArgument("probe_timeout_ms", default_value="1200"),
            DeclareLaunchArgument("probe_min_frames", default_value="3"),
            DeclareLaunchArgument("imu_freshness_mode", default_value="observe"),
            DeclareLaunchArgument("imu_freshness_lag_limit_ms", default_value="100.0"),
            DeclareLaunchArgument(
                "imu_record_enabled", default_value="auto",
                description="Override module CSV recording setting (auto/true/false)",
            ),
            Node(
                package="bxi_imu",
                executable="imu_node",
                name="imu_node",
                # ROS launch concatenates prefix substitutions before shlex.split().
                prefix=shlex.join(imu_prefix),
                output="screen",
                parameters=[
                    {
                        "driver": LaunchConfiguration("driver"),
                        "port": LaunchConfiguration("port"),
                        "baudrate": ParameterValue(
                            LaunchConfiguration("baudrate"), value_type=int
                        ),
                        "imu_candidates": candidates,
                        "probe_timeout_ms": ParameterValue(
                            LaunchConfiguration("probe_timeout_ms"), value_type=int
                        ),
                        "probe_min_frames": ParameterValue(
                            LaunchConfiguration("probe_min_frames"), value_type=int
                        ),
                        "imu_freshness_mode": LaunchConfiguration("imu_freshness_mode"),
                        "imu_freshness_lag_limit_ms": ParameterValue(
                            LaunchConfiguration("imu_freshness_lag_limit_ms"), value_type=float
                        ),
                        "imu_record_enabled_override": ParameterValue(
                            LaunchConfiguration("imu_record_enabled"), value_type=str
                        ),
                    },
                ],
            ),
        ]
    )
