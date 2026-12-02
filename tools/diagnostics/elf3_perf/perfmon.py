#!/usr/bin/env python3
"""Capture an ELF3 run, mark operator actions, or compare completed runs."""
import argparse
import json
import os
from pathlib import Path
import signal
import sys
import time

from kernel_trace import HW, TRACE, Trace, tids, uprobe


def save(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n")
    tmp.replace(path)


def identify():
    found = {}
    for p in Path("/proc").glob("[0-9]*"):
        try:
            argv = (p / "cmdline").read_bytes().decode(errors="replace").split("\0")[:2]
        except (OSError, ProcessLookupError):
            continue
        for arg in argv:
            for role, suffix in (("example", "/lib/bxi_example_py_elf3/bxi_example_py_elf3_demo"),
                                 ("hardware", "/lib/hardware_elf3/hardware_elf3"),
                                 ("imu", "/lib/bxi_imu/imu_node")):
                if arg.endswith(suffix):
                    if role in found and found[role] != int(p.name):
                        raise RuntimeError(f"multiple processes for {role}")
                    found[role] = int(p.name)
    if not {"hardware", "example"} <= found.keys():
        raise RuntimeError(f"start the normal hardware and example nodes first; found {found}")
    return found


def procstat(path):
    return path.read_text().rsplit(")", 1)[1].split()


def sensor_files():
    sensors = {}
    for policy in Path("/sys/devices/system/cpu/cpufreq").glob("policy*"):
        sensors["freq_khz."+policy.name] = policy/"scaling_cur_freq"
    for zone in Path("/sys/class/thermal").glob("thermal_zone*"):
        kind = (zone/"type").read_text().strip()
        sensors["temperature_mc."+kind+"."+zone.name] = zone/"temp"
    sensors["cpu0_package_throttles"] = Path("/sys/devices/system/cpu/cpu0/thermal_throttle/package_throttle_count")
    return {key:path for key,path in sensors.items() if path.exists()}


def system_sample(pids, sensors):
    stat = Path("/proc/stat").read_text().splitlines()
    cpu = list(map(int, stat[0].split()[1:9]))
    cores = {}
    for line in stat[1:]:
        if not line.startswith("cpu"):
            break
        key,*values = line.split()
        v = list(map(int,values[:8]))
        cores[key] = [sum(v), v[3]+v[4]]
    counters = {v[0]:int(v[1]) for line in stat if (v:=line.split()) and v[0] in ("intr","softirq","ctxt")}
    proc = {}
    rss = {}
    for role, pid in {**pids, "collector":os.getpid()}.items():
        fields = procstat(Path(f"/proc/{pid}/stat"))
        proc[role] = [int(fields[11]) + int(fields[12]), int(fields[19])]
        rss[role] = int(fields[21])*os.sysconf("SC_PAGE_SIZE")/1024
    mem = {v[0].rstrip(":"):int(v[1]) for line in Path("/proc/meminfo").read_text().splitlines() if (v:=line.split())}
    readings = {}
    for k,path in sensors.items():
        try:
            readings[k] = int(path.read_text())
        except (OSError,ValueError):
            continue
    pressure = {}
    for resource in ("cpu","memory","io"):
        path = Path("/proc/pressure")/resource
        if path.exists():
            for line in path.read_text().splitlines():
                parts = line.split()
                pressure[resource+"."+parts[0]] = int(dict(v.split("=") for v in parts[1:])["total"])
    return dict(t=time.monotonic_ns(), ticks=sum(cpu), idle=cpu[3]+cpu[4], processes=proc, counters=counters,
                mem_available_kib=mem["MemAvailable"], mem_used_kib=mem["MemTotal"]-mem["MemAvailable"],
                swap_used_kib=mem["SwapTotal"]-mem["SwapFree"], rss_kib=rss, cores=cores,
                sensors=readings, pressure_us=pressure, load1=os.getloadavg()[0])


def provenance(pids):
    paths = {}
    for role, pid in pids.items():
        argv = Path(f"/proc/{pid}/cmdline").read_bytes().decode(errors="replace").split("\0")
        exe = next((arg for arg in argv[:2] if "/lib/" in arg), argv[0])
        prefix = Path(exe.split("/lib/")[0])
        version = prefix / ".version"
        wanted = {"RMW_IMPLEMENTATION","ROS_DOMAIN_ID","BXI_ONNX_INTRA_OP_THREADS","OMP_NUM_THREADS",
                  "OPENBLAS_NUM_THREADS","BXI_INFERENCE_BACKEND"}
        environment = Path(f"/proc/{pid}/environ").read_bytes().decode(errors="replace").split("\0")
        selected = {k:v for e in environment if "=" in e for k,v in [e.split("=",1)] if k in wanted}
        paths[role] = dict(pid=pid, executable=exe, version=version.read_text().strip() if version.is_file() else None,
                           environment=selected)
    return paths


def thread_map(pids):
    result = {}
    for role, pid in pids.items():
        for tid in tids(pid):
            try:
                comm = Path(f"/proc/{pid}/task/{tid}/comm").read_text().strip()
                result[tid] = dict(role=role, name=comm, policy=os.sched_getscheduler(tid),
                                   priority=os.sched_getparam(tid).sched_priority,
                                   cpus=sorted(os.sched_getaffinity(tid)))
            except (FileNotFoundError, ProcessLookupError):
                pass
    return result


def record(args):
    if os.geteuid() != 0:
        raise ValueError("record needs root to create a private tracefs instance")
    if not 1 <= args.seconds <= 3600:
        raise ValueError("--seconds must be in [1, 3600]")
    root = args.run.resolve()
    root.mkdir(parents=True, exist_ok=True)
    pids = identify()
    app = root / f"example-{pids['example']}.jsonl"
    if not args.external_only and not app.is_file():
        raise ValueError(f"controller hook not ready: {app}; see README; --external-only omits inference")
    with (root / "run.json").open("x") as f:
        f.write("{}\n")
    group = f"elf3perf_{os.getpid()}"
    trace = Trace(root, pids["hardware"], group)
    meta = dict(kernel=os.uname().release, host=os.uname().nodename, boot=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                processes=provenance(pids), hz=os.sysconf("SC_CLK_TCK"), external_only=args.external_only,
                group=group, collector_start_ticks=procstat(Path("/proc/self/stat"))[19],
                started_ns=time.monotonic_ns(), wall_ns=time.time_ns(), complete=False)
    save(root/"run.json", meta)
    active = root/"capture.active"
    stop = False

    def request_stop(*_):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    error = None
    threads = {}
    sensors = sensor_files()
    meta["sensor_paths"] = {key:str(path) for key,path in sensors.items()}
    meta["psi_available"] = Path("/proc/pressure/memory").exists()
    try:
        threads = thread_map(pids)
        trace.setup(threads)
        meta["started_ns"] = time.monotonic_ns()
        end = meta["started_ns"] + int(args.seconds * 1e9)
        active.write_text(str(end))
        print(f"recording {pids} on {meta['kernel']} -> {root}", flush=True)
        if args.external_only:
            print("external only: no model/callback timings", flush=True)
        with (root/"system.jsonl").open("x") as samples:
            baseline = None
            while not stop and time.monotonic_ns() < end:
                sample = system_sample(pids, sensors)
                starts = [v[1] for v in sample["processes"].values()]
                if baseline is not None and baseline != starts:
                    raise RuntimeError("a monitored PID was reused; start a separate run")
                baseline = starts
                samples.write(json.dumps(sample) + "\n")
                samples.flush()
                current_ids = {tid for pid in pids.values() for tid in tids(pid)}
                if set(trace.filter_ids) != current_ids:
                    current = thread_map(pids)
                    threads.update(current)
                    trace.update(current)
                if trace.error:
                    raise RuntimeError(trace.error)
                if os.statvfs(root).f_bavail * os.statvfs(root).f_frsize < 128*1024**2:
                    raise RuntimeError("less than 128 MiB free")
                time.sleep(min(1, max(0, (end-time.monotonic_ns())/1e9)))
    except BaseException as exc:
        error = str(exc) or type(exc).__name__
        raise
    finally:
        meta["ended_ns"] = time.monotonic_ns()
        active.unlink(missing_ok=True)
        try:
            trace.close()
        except Exception as exc:
            error = str(exc)
            raise
        finally:
            meta.update(threads=threads, complete=error is None, error=error)
            save(root/"run.json", meta)
    time.sleep(0.25)
    from report import summarize
    summarize(root)


def mark(root, label):
    meta = json.loads((root/"run.json").read_text())
    if meta.get("ended_ns") or not (root/"capture.active").exists():
        raise ValueError("no active capture in this directory")
    if meta["boot"] != Path("/proc/sys/kernel/random/boot_id").read_text().strip():
        raise ValueError("run is from another boot")
    if not label.strip() or any(c in label for c in "\n\r\t"):
        raise ValueError("invalid phase name")
    with (root/"markers.jsonl").open("a") as out:
        out.write(json.dumps([time.monotonic_ns(), label], ensure_ascii=False)+"\n")
    print(label, flush=True)


def status(root):
    meta = json.loads((root/"run.json").read_text())
    print(meta["kernel"], meta["processes"], flush=True)
    pid = meta["processes"]["example"]["pid"]
    log = root/f"example-{pid}.jsonl"
    if log.exists():
        with log.open("rb") as f:
            f.seek(max(0, log.stat().st_size-256000))
            if f.tell():
                f.readline()
            rows = [json.loads(line) for line in f if line.endswith(b"\n")]
        print("Recent example events:", sorted({r[4] for r in rows}))
        if rows:
            print("Last example sample age (s):",round((time.monotonic_ns()-rows[-1][2])/1e9,2))
        print("Recent model/backend:", sorted({r[5] for r in rows if r[4]=="inference"}))
        print("Recent controller states:", sorted({r[5] for r in rows if r[4]=="cycle"}))
    else:
        print("No application hook data")
    trace = root/"kernel.trace.gz"
    print("Kernel trace bytes:", trace.stat().st_size if trace.exists() else 0)
    print("Capture:", "finished" if meta.get("ended_ns") else "in progress")


def recover(root):
    import re
    meta = json.loads((root/"run.json").read_text())
    group = meta["group"]
    if meta["boot"] != Path("/proc/sys/kernel/random/boot_id").read_text().strip() or not re.fullmatch(r"elf3perf_\d+", group):
        raise ValueError("trace instance does not belong to this boot")
    owner = Path("/proc")/group.split("_")[1]/"stat"
    if owner.exists() and procstat(owner)[19] == meta["collector_start_ticks"]:
        raise ValueError("collector is alive; stop it with Ctrl-C")
    if meta.get("complete"):
        raise ValueError("capture was already closed normally")
    (root/"capture.active").unlink(missing_ok=True)
    instance = TRACE/"instances"/group
    if instance.exists():
        (instance/"tracing_on").write_text("0")
        instance.rmdir()
    events = (TRACE/"uprobe_events").read_text()
    for name in HW:
        for suffix in ("p","r"):
            event = f"{group}/{name}_{suffix}"
            if f":{event} " in events:
                uprobe("-:"+event)
    print("Released interrupted capture probes:", group)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    cmds = parser.add_subparsers(dest="cmd", required=True)
    cap = cmds.add_parser("record")
    cap.add_argument("run", type=Path)
    cap.add_argument("--seconds", type=int, default=600)
    cap.add_argument("--external-only", action="store_true")
    m = cmds.add_parser("mark")
    m.add_argument("run", type=Path)
    m.add_argument("label")
    for name in ("report", "compare", "status", "recover"):
        p = cmds.add_parser(name)
        p.add_argument("run", type=Path)
        if name == "compare":
            p.add_argument("candidate", type=Path)
    args = parser.parse_args()
    if args.cmd == "record":
        record(args)
    elif args.cmd == "mark":
        mark(args.run, args.label)
    elif args.cmd == "status":
        status(args.run)
    elif args.cmd == "recover":
        recover(args.run)
    else:
        from report import summarize, compare
        if args.cmd == "report":
            summarize(args.run)
        else:
            compare(args.run, args.candidate)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError) as exc:
        sys.exit(str(exc))

