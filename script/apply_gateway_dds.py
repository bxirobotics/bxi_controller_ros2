#!/usr/bin/env python3
"""Apply the gateway's discovery settings to a generated unit, never its domain."""

from pathlib import Path
import re
import shlex
import sys
from xml.etree import ElementTree

GATEWAY_ENV = Path("/opt/bxi/bxi_rc_ros2/env.conf")
KEYS = ("RMW_IMPLEMENTATION", "ROS_LOCALHOST_ONLY", "CYCLONEDDS_URI")


def gateway_settings(path):
    # This file is shell syntax and may contain credentials. Never source or copy it.
    try:
        lines = path.read_text().splitlines()
    except FileNotFoundError:
        if path.is_symlink():
            raise
        return {}
    values = {}
    for line in lines:
        match = re.match(r"^\s*(?:export\s+)?(\w+)\s*=", line)
        if not match or match[1] not in KEYS:
            continue
        words = shlex.split(line, comments=True)
        if words[:1] == ["export"]:
            words = words[1:]
        key = match[1]
        if len(words) != 1 or not words[0].startswith(key + "="):
            raise ValueError(f"{key} must be a single literal assignment")
        value = words[0].split("=", 1)[1]
        if any(c in value for c in "$`\r\n"):
            raise ValueError(f"{key} must be a literal")
        values[key] = value

    if not values:
        return {}
    if values.get("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp") != "rmw_cyclonedds_cpp":
        raise ValueError("expected rmw_cyclonedds_cpp, check the gateway RMW before deployment")
    if values.get("ROS_LOCALHOST_ONLY", "0") not in ("0", "1"):
        raise ValueError("invalid ROS_LOCALHOST_ONLY")
    uri = values.get("CYCLONEDDS_URI", "")
    if uri.startswith("file:///"):
        root = ElementTree.parse(uri[len("file://"):]).getroot()
    elif uri.startswith("<"):
        root = ElementTree.fromstring(uri)
    else:
        raise ValueError("expected inline CycloneDDS XML or file:///absolute/path in CYCLONEDDS_URI")
    if root.tag.split("}")[-1] != "CycloneDDS":
        raise ValueError("invalid CycloneDDS root element")
    return values


def render(unit, path):
    values = gateway_settings(path)
    for key, value in values.items():
        # Quote a single systemd assignment. Escape specifiers as well as C escapes.
        escaped = value.replace("\\", "\\\\").replace('"', '\\"').replace("%", "%%")
        entry = f'Environment="{key}={escaped}"'
        unit, count = re.subn(rf"""^Environment=['"]?{key}=.*$""", lambda _: entry, unit, flags=re.M)
        if count != 1:
            raise ValueError(f"expected one {key} assignment in the service template")
    return unit


if __name__ == "__main__":
    try:
        sys.stdout.write(render(sys.stdin.read(), GATEWAY_ENV))
    except (ValueError, OSError, ElementTree.ParseError) as error:
        sys.exit(f"{GATEWAY_ENV}: cannot prepare ROS discovery settings: {error}")
