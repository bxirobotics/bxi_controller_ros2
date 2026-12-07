#!/usr/bin/env python3
"""Check generated configs and ROS domain ID mapping boundaries."""

import os
from pathlib import Path
import subprocess
import pytest

SCRIPTS = Path(__file__).resolve().parent
CASES = [
    ("elf3-001", 31), ("elf3-arm-08.local", 38), ("elf3-202", 232),
    ("elf3-203", 31), ("elf3-404", 232), ("elf3-999", 221),
]


@pytest.fixture
def config_env(tmp_path):
    hostname = tmp_path / "hostname"
    hostname.write_text('#!/bin/sh\nprintf "%s\\n" "$TEST_HOSTNAME"\n')
    hostname.chmod(0o755)
    return {**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}", "BXI_ROBOT_CONFIG_FILE": str(tmp_path / "robot_config.yaml")}


@pytest.mark.parametrize("hostname, domain", CASES)
def test_domain_mapping_and_generated_configs_agree(config_env, hostname, domain):
    config_env["TEST_HOSTNAME"] = hostname
    cmd = (
        f'bash "{SCRIPTS / "generate_robot_config.sh"}" && '
        f'bash "{SCRIPTS / "generate_ros_config.sh"}" && '
        f'source "{SCRIPTS / "generate_ros_config.sh"}"; load_ros_identity; printf "ID=%s\\n" "$domain"'
    )
    res = subprocess.run(["bash", "-euc", cmd], env=config_env, capture_output=True, text=True, check=True)
    cfg = Path(config_env["BXI_ROBOT_CONFIG_FILE"]).read_text().splitlines()
    assert f"ros_domain_id: {domain}" in cfg and f"robot_id: '{hostname.split('.')[0].split('-')[-1]}'" in cfg
    lines = res.stdout.splitlines()
    assert f"Environment=ROS_DOMAIN_ID={domain}" in lines and f"ID={domain}" in lines


def test_invalid_hostname_and_extra_args_rejected(config_env):
    output = Path(config_env["BXI_ROBOT_CONFIG_FILE"])
    output.write_text("existing config\n")
    for bad in ("elf", "elf3-invalid", "elf3-1000", "bad host-203"):
        config_env["TEST_HOSTNAME"] = bad
        res = subprocess.run(["bash", str(SCRIPTS / "generate_robot_config.sh")], env=config_env, capture_output=True, text=True)
        assert res.returncode != 0 and output.read_text() == "existing config\n"
    config_env["TEST_HOSTNAME"] = "elf3-001"
    res = subprocess.run(["bash", str(SCRIPTS / "generate_ros_config.sh"), "1"], env=config_env, capture_output=True, text=True)
    assert res.returncode == 2 and not res.stdout
