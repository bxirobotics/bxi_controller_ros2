"""Private tracefs instance, per-thread scheduler filters and ELF file-offset uprobes."""
import gzip
import os
from pathlib import Path
import re
import select
import subprocess
import threading


TRACE = Path("/sys/kernel/tracing")
HW = {
    "hw_cycle": "_ZN7robothw21RobotHwMessageHandler14joint_callbackEv",
    "cmd_rx": "_ZN7robothw21RobotHwMessageHandler21actuator_cmd_callback",
    "motor_wait": "measure_motor_delay",
    "motor_tx": "motor_cmd_trans",
}


def command(*args):
    return subprocess.check_output(args, text=True, env={**os.environ, "LC_ALL": "C"})


def offsets(exe):
    loads = []
    for line in command("readelf", "-lW", exe).splitlines():
        columns = line.split()
        if columns and columns[0] == "LOAD" and "E" in "".join(columns[6:-1]):
            loads.append(tuple(int(columns[i], 16) for i in (1, 2, 4)))
    found = {}
    for line in command("nm", "--defined-only", exe).splitlines():
        parts = line.split()
        if len(parts) != 3 or parts[1] != "T":
            continue
        for event, symbol in HW.items():
            if parts[2] != symbol and not (event == "cmd_rx" and parts[2].startswith(symbol)):
                continue
            addr = int(parts[0], 16)
            for offset, base, size in loads:
                if base <= addr < base + size:
                    found[event] = addr - base + offset
    if set(found) != set(HW):
        raise RuntimeError(f"hardware symbols unavailable in {exe}: {set(HW) - found.keys()}")
    return found


def tids(pid):
    return sorted(int(p.name) for p in Path(f"/proc/{pid}/task").iterdir())


def uprobe(line):
    fd = os.open(TRACE / "uprobe_events", os.O_WRONLY | os.O_APPEND)
    try:
        os.write(fd, (line+"\n").encode())
    finally:
        os.close(fd)


class Trace:
    def __init__(self, root, hw, group):
        self.root = root
        self.hw = hw
        self.group = group
        self.instance = TRACE / "instances" / group
        self.probes = []
        self.reader = None
        self.error = None
        self.done = threading.Event()
        self.filter_ids = ()
        self.created = False

    def setup(self, ids):
        self.instance.mkdir()
        self.created = True
        self.set("tracing_on", "0")
        self.set("trace_clock", "mono")
        self.set("buffer_size_kb", "1024")
        exe = os.readlink(f"/proc/{self.hw}/exe")
        if not os.path.samefile(exe, f"/proc/{self.hw}/exe"):
            raise RuntimeError("hardware executable on disk differs from running process")
        for name, offset in offsets(exe).items():
            for kind in ("p", "r"):
                event = f"{name}_{kind}"
                result = ""
                if kind == "r" and name in ("motor_wait", "motor_tx"):
                    result = " result=$retval:" + ("s64" if name == "motor_wait" else "s32")
                uprobe(f"{kind}:{self.group}/{event} {exe}:0x{offset:x}{result}")
                self.probes.append(event)
        self.update(ids)
        self.set(f"events/{self.group}/enable", "1")
        for name in ("sched_wakeup", "sched_switch"):
            self.set(f"events/sched/{name}/enable", "1")
        self.reader = threading.Thread(target=self.drain, daemon=True)
        self.reader.start()
        self.set("tracing_on", "1")

    def set(self, key, value):
        (self.instance / key).write_text(value)

    def update(self, ids):
        ids = tuple(sorted(ids))
        if ids != self.filter_ids:
            for name, field in (("sched_wakeup", "pid"), ("sched_switch", "next_pid")):
                self.set(f"events/sched/{name}/filter", " || ".join(f"{field}=={t}" for t in ids))
            hw_filter = " || ".join(f"common_pid=={t}" for t in tids(self.hw))
            for event in self.probes:
                self.set(f"events/{self.group}/{event}/filter", hw_filter)
            self.filter_ids = ids

    def drain(self):
        try:
            with (self.instance / "trace_pipe").open("rb", buffering=0) as pipe, gzip.open(
                self.root / "kernel.trace.gz", "wb", compresslevel=1
            ) as out:
                os.set_blocking(pipe.fileno(), False)
                while True:
                    if select.select([pipe], [], [], 0.1)[0]:
                        block = pipe.read(65536)
                        if block:
                            out.write(block)
                            continue
                    if self.done.is_set():
                        return
        except Exception as exc:
            self.error = str(exc)

    def close(self):
        if not self.created:
            return
        self.set("tracing_on", "0")
        self.done.set()
        if self.reader:
            self.reader.join()
        stats = []
        for path in sorted((self.instance / "per_cpu").glob("cpu*/stats")):
            stats.append(path.parent.name + "\n" + path.read_text())
        (self.root / "trace-stats.txt").write_text("\n".join(stats))
        self.instance.rmdir()
        self.created = False
        for event in reversed(self.probes):
            uprobe(f"-:{self.group}/{event}")
        if self.error:
            raise RuntimeError(self.error)

