"""Minimal control cycle result type (scheduling runs in C++ RtControlEngine)."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class ControlCycleResult:
    """State produced by one control cycle."""

    state: str
    active: bool = True
    next_period_sec: float | None = None


__all__ = ["ControlCycleResult"]
