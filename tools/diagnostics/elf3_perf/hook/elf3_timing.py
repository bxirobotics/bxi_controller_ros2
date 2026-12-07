"""Time existing calls; the sampling thread handles all disk I/O."""
import atexit
from collections import deque
from functools import wraps
from importlib.abc import MetaPathFinder
from importlib.machinery import PathFinder
import itertools
import json
import os
from pathlib import Path
import sys
import threading
import time


class Sink:
    def __init__(self, root):
        self.root = Path(root)
        self.pid = os.getpid()
        self.queue = deque(maxlen=16384)
        self.seq = itertools.count()
        self.enabled = False
        self.stop = threading.Event()
        self.writer = threading.Thread(target=self.write, name="elf3-perf-io", daemon=True)
        self.writer.start()
        atexit.register(self.close)

    def emit(self, name, label, begin, end, age=None):
        self.queue.append((next(self.seq), begin, end, threading.get_native_id(), name, label, age))

    def write(self):
        try:
            with (self.root / f"example-{self.pid}.jsonl").open("x", buffering=65536) as out:
                while True:
                    try:
                        deadline = int((self.root / "capture.active").read_text())
                    except (OSError, ValueError):
                        deadline = 0
                    self.enabled = not self.stop.is_set() and time.monotonic_ns() < deadline
                    while self.queue:
                        out.write(json.dumps(self.queue.popleft(), separators=(",", ":")) + "\n")
                    out.flush()
                    if self.stop.is_set():
                        break
                    self.stop.wait(0.1)
        except OSError as exc:
            self.enabled = False
            print(f"[elf3-perf] recording disabled: {exc}", file=sys.stderr)

    def close(self):
        self.enabled = False
        self.stop.set()
        self.writer.join(timeout=1)


def install(root):
    sink = Sink(root)
    cycle_data = threading.local()

    def timed(call, name, label="", *, header=False, state=False):
        @wraps(call)
        def wrapped(*args, **kwargs):
            if not sink.enabled:
                return call(*args, **kwargs)
            begin = time.monotonic_ns()
            event = name
            if name == "cycle":
                cycle_data.in_cycle = True
            if name == "inference" and not getattr(cycle_data, "in_cycle", False):
                event = "inference.off_cycle"
            age = None
            if name == "cmd_pub" and getattr(cycle_data, "joints_stamp", 0):
                age = time.time_ns() - cycle_data.joints_stamp
            if header:
                stamp = args[1].header.stamp
                stamp_ns = stamp.sec * 10**9 + stamp.nanosec
                if stamp_ns:
                    age = time.time_ns() - stamp_ns
            try:
                result = call(*args, **kwargs)
            except BaseException:
                sink.emit(event + ".error", label, begin, time.monotonic_ns())
                raise
            finally:
                if name == "cycle":
                    cycle_data.in_cycle = False
            end = time.monotonic_ns()
            if name == "snapshot":
                cycle_data.joints_stamp = result[0].joints.timestamp_ns
            sink.emit(event, result.state if state else label, begin, end, age)
            return result
        return wrapped

    def inference(module):
        cls = module.InferenceRuntime
        original = cls.open_backend

        @wraps(original)
        def open_backend(runtime, spec, *args, **kwargs):
            backend = original(runtime, spec, *args, **kwargs)
            model = Path(runtime._model_path(spec))
            label = f"{'/'.join(model.parts[-3:])}@{backend.backend_name}"
            backend.run = timed(backend.run, "inference", label)
            return backend
        cls.open_backend = open_backend

    def platform(module):
        cls = module.RobotControlRuntime
        cls._run_control_cycle = timed(cls._run_control_cycle, "cycle", state=True)

    def scheduler(module):
        cls = module.ControlScheduler
        original = cls._record_cycle

        @wraps(original)
        def record(self, result, **values):
            if sink.enabled:
                now = time.monotonic_ns()
                sink.emit("scheduler", result.state, now, now, values)
            return original(self, result, **values)
        cls._record_cycle = record

    def demo(module):
        cls = module.BxiExample
        for method, name in (("actuator_callback", "feedback"), ("imu_callback", "imu"),
                             ("snapshot_control_inputs", "snapshot"), ("publish_motor_frame", "cmd_pub")):
            setattr(cls, method, timed(getattr(cls, method), name, header=name in {"feedback", "imu"}))

    targets = {"bxi_example_py_elf3.framework.inference.runtime": inference,
               "bxi_example_py_elf3.framework.platform.runtime": platform,
               "bxi_example_py_elf3.framework.runtime.control_scheduler": scheduler,
               "bxi_example_py_elf3.bxi_example_demo": demo}

    class Instrument(MetaPathFinder):
        def find_spec(self, fullname, path, target=None):
            patch = targets.get(fullname)
            if patch is None:
                return None
            spec = PathFinder.find_spec(fullname, path)
            if spec is None:
                return None
            execute = spec.loader.exec_module

            def load(module):
                execute(module)
                patch(module)
            spec.loader.exec_module = load
            return spec

    sys.meta_path.insert(0, Instrument())

