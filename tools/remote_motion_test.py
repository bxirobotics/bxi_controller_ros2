#!/usr/bin/env python3
"""Standalone CLI helper to publish alternating motion_commands without a colcon package."""

from pathlib import Path
import sys

_SRC = Path(__file__).resolve().parents[1] / "src" / "remote_py_test"
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from remote_py_test.remote_py_test import main  # noqa: E402

if __name__ == "__main__":
    main()
