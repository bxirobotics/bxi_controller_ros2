#!/usr/bin/env python3
"""Check generated configs and entry-point preflight without changing the system."""

import os
from pathlib import Path
import subprocess

import pytest


SCRIPTS = Path(__file__).resolve().parent
CASES = [
    ("elf3-001", 31),
    ("elf3-arm-08.local", 38),
    ("elf3-124", 154),
    ("elf3-202", 232),
    ("elf3-203", 31),
    ("elf3-204", 32),
    ("elf3-232", 60),
    ("elf3-233", 61),
    ("elf3-255", 83),
    ("elf3-404", 232),
    ("elf3-405", 31),
    ("elf3-406", 32),
    ("elf3-999", 221),
]


@pytest.fixture
def config_env(tmp_path):
    hostname = tmp_path / "hostname"
    hostname.write_text('#!/bin/sh\nprintf "%s\\n" "$TEST_HOSTNAME"\n')
    hostname.chmod(0o755)
    return {
        **os.environ,
        "PATH": f"{tmp_path}:{os.environ['PATH']}",
        "BXI_ROBOT_CONFIG_FILE": str(tmp_path / "robot_config.yaml"),
    }


@pytest.mark.parametrize("hostname, domain", CASES)
def test_generated_configs_agree(config_env, hostname, domain):
    config_env["TEST_HOSTNAME"] = hostname
    subprocess.run(
        ["bash", str(SCRIPTS / "generate_robot_config.sh")],
        env=config_env, capture_output=True, text=True, check=True,
    )
    config = Path(config_env["BXI_ROBOT_CONFIG_FILE"]).read_text()
    assert f"ros_domain_id: {domain}" in config.splitlines()
    assert f"robot_id: '{hostname.split('.')[0].split('-')[-1]}'" in config.splitlines()
    service = subprocess.run(
        ["bash", str(SCRIPTS / "generate_ros_config.sh")],
        env=config_env, capture_output=True, text=True, check=True,
    )
    assert f"Environment=ROS_DOMAIN_ID={domain}" in service.stdout.splitlines()


@pytest.mark.parametrize("hostname, domain", CASES)
def test_load_ros_identity_matches_domain_rule(config_env, hostname, domain):
    config_env["TEST_HOSTNAME"] = hostname
    result = subprocess.run(
        [
            "bash",
            "-euc",
            f'source "{SCRIPTS / "generate_ros_config.sh"}"; load_ros_identity; printf "%s\\n" "$domain"',
        ],
        env=config_env, capture_output=True, text=True, check=True,
    )
    assert result.stdout.strip() == str(domain)


@pytest.mark.parametrize("hostname", ["elf", "elf3-invalid", "elf3-1000", "bad host-203"])
def test_invalid_hostname_preserves_config(config_env, hostname):
    config_env["TEST_HOSTNAME"] = hostname
    output = Path(config_env["BXI_ROBOT_CONFIG_FILE"])
    output.write_text("existing config\n")
    result = subprocess.run(
        ["bash", str(SCRIPTS / "generate_robot_config.sh")],
        env=config_env, capture_output=True, text=True,
    )
    assert result.returncode != 0
    assert output.read_text() == "existing config\n"


@pytest.mark.parametrize("extra_args", [["1"], ["ros_elf_launch.service", "31"]])
def test_generate_ros_config_rejects_extra_arguments(config_env, extra_args):
    config_env["TEST_HOSTNAME"] = "elf3-001"
    result = subprocess.run(
        ["bash", str(SCRIPTS / "generate_ros_config.sh"), *extra_args],
        env=config_env, capture_output=True, text=True,
    )
    assert result.returncode == 2
    assert not result.stdout
