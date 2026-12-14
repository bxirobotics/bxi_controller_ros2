"""Shared configuration schema validation and ROS-safe logging helpers."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import cast


def as_mapping(
    value: object,
    context: str,
    *,
    allow_none: bool = True,
) -> Mapping[str, object]:
    if value is None and allow_none:
        return {}
    if not isinstance(value, Mapping):
        raise ValueError(f"{context} must be a string-keyed map")
    if not all(isinstance(key, str) for key in value):
        raise ValueError(f"{context} must be a string-keyed map")
    return cast(Mapping[str, object], value)


def as_string_list(value: object, context: str) -> tuple[str, ...]:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
        raise ValueError(f"{context} must be a list")
    result: list[str] = []
    for index, item in enumerate(value):
        if not isinstance(item, str):
            raise ValueError(f"{context}[{index}] must be a string")
        result.append(item)
    return tuple(result)


def log_at(logger: object | None, level: str, message: str) -> bool:
    """Emit a log message using distinct call sites per severity for rclpy."""
    if logger is None:
        return False
    # rclpy binds severity to the Python source line of the log call; keep each
    # severity on its own line rather than dispatching via one dynamic call.
    if level == "debug":
        if not hasattr(logger, "debug"):
            return False
        logger.debug(message)  # type: ignore[attr-defined]
        return True
    if level == "info":
        logger.info(message)  # type: ignore[attr-defined]
        return True
    if level == "warning":
        logger.warning(message)  # type: ignore[attr-defined]
        return True
    if level == "error":
        logger.error(message)  # type: ignore[attr-defined]
        return True
    return False


__all__ = ["as_mapping", "as_string_list", "log_at"]
