"""Offline aggregation. All trace and Python event timestamps use CLOCK_MONOTONIC."""
from array import array
from bisect import bisect_right
from collections import defaultdict
import csv
import gzip
import json
from pathlib import Path
import re
import sys

import numpy as np


def records(path):
    if path.exists():
        with path.open() as stream:
            for line in stream:
                yield json.loads(line)


LINE = re.compile(r"-(\d+)\s+(?:\(.*?\)\s+)?\[\d+\]\s+\S+\s+(\d+)\.(\d+):\s+(?:\w+:)?(\w+):\s+(.*)")
PID = re.compile(r"\b(?:next_)?pid=(\d+)")
KEYS = ("phase", "metric", "detail", "unit")
NUMBERS = ("count", "p50", "p95", "p99", "p99.9", "max", "total_events", "mean")


def summarize(root):
    meta = json.loads((root/"run.json").read_text())
    if "ended_ns" not in meta:
        raise ValueError("capture is still running or was interrupted before cleanup")
    start, end = meta["started_ns"], meta["ended_ns"]
    marks = sorted(records(root/"markers.jsonl"))
    times = [t for t, _ in marks]
    labels = ["unmarked"] + [s for _, s in marks]
    groups = defaultdict(lambda: array("d"))
    last = {}
    quality = defaultdict(int)

    def add(t, metric, detail, value, unit="ms"):
        if start <= t <= end:
            groups[labels[bisect_right(times, t)], metric, detail, unit].append(value)

    def span(a, b, name, detail):
        if b >= a and bisect_right(times, a) == bisect_right(times, b):
            add(b, name, detail, (b-a)/1e6)

    def interval(t, metric, detail, key):
        prev = last.get(key)
        if prev is not None and prev[1] == detail:
            span(prev[0], t, metric+".interval", detail)
        last[key] = t, detail

    control_tids = set()
    seq_max = -1
    seen = 0
    for n, a, b, tid, name, label, age in records(root / f"example-{meta['processes']['example']['pid']}.jsonl"):
        seq_max = max(seq_max, n)
        seen += 1
        if name == "scheduler":
            for field, value in age.items():
                if field.endswith("_ns"):
                    add(a, "scheduler."+field[:-3], label, value/1e6)
                elif field in ("skipped_periods", "deadline_missed", "budget_overrun"):
                    add(a, "scheduler."+field, label, int(value), "count/cycle")
            continue
        if name == "cycle":
            control_tids.add(tid)
        span(a, b, name+".duration", label)
        if name in ("cmd_pub", "cycle", "feedback", "imu"):
            interval(a, name, label, ("app", name, tid) if name=="cycle" else ("app",name))
        if age is not None:
            if age >= 0:
                add(a, "joint_receipt_to_cmd" if name=="cmd_pub" else name+".header_age", label, age/1e6)
            else:
                quality["negative_header_age"] += 1

    quality["example_sequence_gaps"] = seq_max+1-seen
    stacks = defaultdict(list)
    wakes = {}
    threads = meta.get("threads", {})
    hw_tids = set()
    with gzip.open(root/"kernel.trace.gz", "rt", errors="replace") as stream:
        for line in stream:
            if "LOST " in line:
                quality["trace_loss_markers"] += 1
                stacks.clear()
                wakes.clear()
                last.clear()
                continue
            m = LINE.search(line)
            if not m:
                quality["unparsed_trace_lines"] += 1
                continue
            tid, sec, fraction, name, fields = m.groups()
            tid = int(tid)
            t = int(sec)*10**9 + int(fraction.ljust(9, "0"))
            if name.startswith("sched_"):
                pid = re.search(r"\bnext_pid=(\d+)", fields) if name=="sched_switch" else PID.search(fields)
                if not pid:
                    quality["unparsed_sched"] += 1
                    continue
                target = int(pid[1])
                if name == "sched_wakeup":
                    wakes.setdefault(target, t)
                elif name == "sched_switch":
                    begin = wakes.pop(target, None)
                    if begin is not None:
                        role = threads.get(str(target), {}).get("role", "unknown")
                        detail = "example.control" if target in control_tids else (
                            "hardware.control" if target in hw_tids else role+".other")
                        span(begin, t, "kernel.wake_to_run", detail)
                continue
            event, sep, kind = name.rpartition("_")
            if kind == "p":
                if event == "hw_cycle":
                    hw_tids.add(tid)
                stacks[tid,event].append(t)
                interval(t, event, "", ("hw", event, tid))
            elif sep and kind == "r":
                ret = re.search(r"\bresult=(-?\d+)", fields)
                if ret:
                    value = int(ret[1])
                    if event == "motor_wait":
                        add(t, "motor_wait.nonpositive", "", int(value <= 0), "count/call")
                        if value > 0:
                            add(t, "motor.feedback_elapsed", "", value/1000)
                    elif event == "motor_tx":
                        add(t, "motor_tx.failure", "", int(value < 0), "count/call")
                if stacks[tid,event]:
                    span(stacks[tid,event].pop(), t, event+".duration", "")
                else:
                    quality["unpaired_returns"] += 1
    quality["open_calls_at_end"] = sum(map(len, stacks.values()))
    stats = (root/"trace-stats.txt").read_text()
    for key in ("overrun", "commit overrun", "dropped events"):
        quality["kernel_"+key.replace(" ","_")] = sum(map(int,re.findall(r"^"+key+r":\s*(\d+)", stats, re.M)))

    prev = None
    for s in records(root/"system.jsonl"):
        if prev and bisect_right(times,s["t"])==bisect_right(times,prev["t"]):
            total = s["ticks"]-prev["ticks"]
            if total > 0:
                add(s["t"], "cpu", "system", 100*(1-(s["idle"]-prev["idle"])/total), "%machine")
            dt = (s["t"]-prev["t"])/1e9
            for key, value in s["counters"].items():
                add(s["t"], "system."+key, "", (value-prev["counters"][key])/dt, "events/s")
            for role, (ticks, _) in s["processes"].items():
                add(s["t"], "cpu", role, 100*(ticks-prev["processes"][role][0])/meta["hz"]/dt, "%core")
            for key,(ticks,idle) in s["cores"].items():
                if key in prev["cores"]:
                    old_ticks,old_idle=prev["cores"][key]
                    if ticks>old_ticks:
                        add(s["t"],"cpu",key,100*(1-(idle-old_idle)/(ticks-old_ticks)),"%core")
            for key,value in s["pressure_us"].items():
                if key in prev["pressure_us"]:
                    add(s["t"],"pressure",key,(value-prev["pressure_us"][key])/(dt*1e4),"%wall")
            key="cpu0_package_throttles"
            if key in s["sensors"] and key in prev["sensors"]:
                add(s["t"],"thermal_throttle",key,s["sensors"][key]-prev["sensors"][key],"count/sample")
        add(s["t"], "memory_available", "", s["mem_available_kib"]/1024, "MiB")
        add(s["t"], "memory_used", "system", s["mem_used_kib"]/1024, "MiB")
        add(s["t"], "swap_used", "system", s["swap_used_kib"]/1024, "MiB")
        for role,kib in s["rss_kib"].items():
            add(s["t"],"rss",role,kib/1024,"MiB")
        for key,value in s["sensors"].items():
            if key.startswith("freq_khz."):
                add(s["t"],"frequency",key.split(".",1)[1],value/1000,"MHz")
            elif key.startswith("temperature_mc."):
                add(s["t"],"temperature",key.split(".",1)[1],value/1000,"degC")
        prev = s

    rows = {}
    for key, values in sorted(groups.items()):
        quant = np.percentile(values, [50,95,99,99.9,100])
        rows[key] = (len(values), *map(float,quant), sum(values) if key[3].startswith("count/") else "", np.mean(values))
    with (root/"summary.csv").open("w", newline="") as out:
        w = csv.writer(out)
        w.writerow(KEYS+NUMBERS)
        for key, stats in rows.items():
            w.writerow((*key, *stats))
    missing = sorted({"inference.duration","hw_cycle.duration","motor_tx.interval","kernel.wake_to_run",
                      "cycle.duration","scheduler.wake_late","feedback.duration","imu.duration","snapshot.duration",
                      "cmd_pub.duration","cmd_rx.duration","motor_wait.duration","joint_receipt_to_cmd"}-
                     {k[1] for k in rows})
    status = dict(complete=meta["complete"], missing=missing, counters=dict(quality))
    (root/"quality.json").write_text(json.dumps(status,indent=2)+"\n")
    print(f"{root}: {status}",file=sys.stderr)
    return rows


def compare(a,b):
    left,right = summarize(a),summarize(b)
    writer = csv.writer(sys.stdout)
    writer.writerow((*KEYS,"n_baseline","n_candidate","p50_baseline","p50_candidate","p99_baseline","p99_candidate",
                     "delta_p99","p99.9_baseline","p99.9_candidate","max_baseline","max_candidate",
                     "events_baseline","events_candidate","mean_baseline","mean_candidate"))
    for k in sorted(left.keys()|right.keys()):
        x,y=left.get(k),right.get(k)
        def pair(idx):
            return (x[idx] if x else "", y[idx] if y else "")
        writer.writerow((*k,*pair(0),*pair(1),*pair(3), y[3]-x[3] if x and y else "",*pair(4),*pair(5),*pair(6),*pair(7)))

