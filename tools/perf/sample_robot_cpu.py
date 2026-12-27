#!/usr/bin/env python3
"""Read-only process CPU samples on Linux and offline ROS1 SLAM log summaries."""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import re
import time


def distribution(values):
    values = sorted(values)
    if not values:
        return None
    return {"mean": round(sum(values) / len(values), 4),
            "p50": values[math.ceil(len(values) * .50) - 1],
            "p95": values[math.ceil(len(values) * .95) - 1]}


def snapshot(pid):
    # comm may contain spaces and parentheses. Field 3 is the process state.
    stat = (Path("/proc") / str(pid) / "stat").read_text().rsplit(")", 1)[1].split()
    if stat[0] in ("Z", "X"):
        raise RuntimeError("process {} exited during sampling".format(pid))
    return time.monotonic(), int(stat[19]), int(stat[11]) + int(stat[12])


def sample(pids, duration, interval):
    ticks = os.sysconf("SC_CLK_TCK")
    first = {pid: snapshot(pid) for pid in pids}
    prior = first.copy()
    loads = {pid: [] for pid in first}
    deadline = time.monotonic() + duration
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        time.sleep(min(interval, remaining))
        for pid in first:
            now = snapshot(pid)
            if now[1] != first[pid][1]:
                raise RuntimeError("PID {} reused during sampling".format(pid))
            elapsed = now[0] - prior[pid][0]
            if elapsed >= .1:
                loads[pid].append(round((now[2] - prior[pid][2]) / ticks / elapsed, 4))
            prior[pid] = now
    for pid, start in first.items():
        elapsed = prior[pid][0] - start[0]
        cpu = (prior[pid][2] - start[2]) / ticks
        yield {"pid": pid, "seconds": round(elapsed, 3), "cpu_seconds": cpu,
               "cores": round(cpu / elapsed, 4), "interval_cores": distribution(loads[pid])}


def summarize(path):
    states = Counter()
    metrics = {k: [] for k in ("solver_ms", "eval_ms", "mapupd_ms", "fitness", "iter")}
    counters = {}
    time_limits = 0
    with path.open(errors="replace") as log:
        for line in log:
            for drop in re.findall(r"\bdrop_total=(\d+)", line):
                counters["drop_total"] = max(counters.get("drop_total", 0), int(drop))
            if "[quality]" not in line:
                continue
            fields = dict(re.findall(r"\b(\w+)=([^\s]+)", line.split("[quality]", 1)[1]))
            if "state" not in fields:
                continue
            states[fields["state"]] += 1
            time_limits += fields.get("tlim") == "1"
            for name, values in metrics.items():
                try:
                    value = float(fields[name])
                except (ValueError, KeyError):
                    continue
                if math.isfinite(value):
                    values.append(value)
            for name in ("mapupd_drop", "mapupd_fail"):
                if fields.get(name, "").isdigit():
                    counters[name] = max(counters.get(name, 0), int(fields[name]))
    return {"log": str(path), "states": dict(states), "time_limited": time_limits,
            "peak_counters": counters, "metrics": {k: distribution(v) for k, v in metrics.items()}}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pids", type=int, nargs="*")
    parser.add_argument("--seconds", type=float, default=60.)
    parser.add_argument("--interval", type=float, default=1.)
    parser.add_argument("--log", type=Path, action="append", default=[],
                        help="Summarize an entire captured node log (independent of PID sampling).")
    args = parser.parse_args()
    if not args.pids and not args.log:
        parser.error("supply Linux process IDs or --log FILE")
    if not all(math.isfinite(x) and x >= .1 for x in (args.seconds, args.interval)):
        parser.error("sampling times must be finite and at least 0.1 s")
    if args.pids:
        for record in sample(args.pids, args.seconds, args.interval):
            print(json.dumps(record, sort_keys=True))
    for file in args.log:
        print(json.dumps(summarize(file), sort_keys=True))
