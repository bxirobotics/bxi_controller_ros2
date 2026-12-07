"""Opt-in controller instrumentation. Other Python processes are left alone."""
import os
import sys
from importlib.machinery import PathFinder
from importlib.util import module_from_spec

# Preserve the distro's (or an existing tool's) normal startup hook.
_here = os.path.realpath(os.path.dirname(__file__))
_other = PathFinder.find_spec(__name__, [p for p in sys.path if os.path.realpath(p) != _here])
if _other is not None and _other.loader is not None:
    _other.loader.exec_module(module_from_spec(_other))

if os.environ.get("ELF3_PERF_RUN") and os.path.basename(sys.argv[0]) == "bxi_example_py_elf3_demo":
    from elf3_timing import install
    install(os.environ["ELF3_PERF_RUN"])

