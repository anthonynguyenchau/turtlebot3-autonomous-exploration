#!/usr/bin/env python3

import csv
import time
from collections import defaultdict
from datetime import datetime
from pathlib import Path

import psutil


DURATION_SEC = 600
INTERVAL_SEC = 1.0

TARGETS = [
    "slam_toolbox",
    "controller_server",
    "planner_server",
    "bt_navigator",
    "behavior_server",
    "velocity_smoother",
    "exploration_manager",
    "recovery_supervisor",
    "collision_monitor",
    "cmd_vel_safety_filter",
]

ROOT = Path.home() / "tb3_auto_mapping_ws"
EVIDENCE = ROOT / "docs" / "evidence" / "day05"
CSV_PATH = EVIDENCE / "perf_week1_raw.csv"
REPORT_PATH = ROOT / "docs" / "perf_week1.md"

EVIDENCE.mkdir(parents=True, exist_ok=True)
REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)


def identify_process(process):
    try:
        command = " ".join(
            [process.name()] + process.cmdline()
        ).lower()
    except (
        psutil.NoSuchProcess,
        psutil.AccessDenied,
        psutil.ZombieProcess,
    ):
        return None

    for target in TARGETS:
        if target.lower() in command:
            return target

    return None


def scan_processes(cache):
    grouped = defaultdict(list)

    for process in psutil.process_iter():
        target = identify_process(process)

        if target is None:
            continue

        if process.pid not in cache:
            try:
                cached = psutil.Process(process.pid)
                cached.cpu_percent(interval=None)
                cache[process.pid] = cached
            except (
                psutil.NoSuchProcess,
                psutil.AccessDenied,
            ):
                continue

        grouped[target].append(cache[process.pid])

    return grouped


def read_process(process):
    try:
        cpu = process.cpu_percent(interval=None)
        ram = process.memory_info().rss / 1024**2
        return cpu, ram
    except (
        psutil.NoSuchProcess,
        psutil.AccessDenied,
        psutil.ZombieProcess,
    ):
        return 0.0, 0.0


process_cache = {}
statistics = defaultdict(list)
system_cpu_values = []

psutil.cpu_percent(interval=None)
scan_processes(process_cache)

print("Starting the 600-second CPU/RAM measurement.")
print("Now run exploration_manager in another terminal.")

start_wall = datetime.now()
start_time = time.monotonic()

with CSV_PATH.open(
    "w",
    newline="",
    encoding="utf-8",
) as csv_file:
    writer = csv.writer(csv_file)

    writer.writerow([
        "elapsed_sec",
        "process",
        "cpu_percent",
        "ram_mb",
        "system_cpu_percent",
    ])

    while True:
        elapsed = time.monotonic() - start_time

        if elapsed >= DURATION_SEC:
            break

        grouped = scan_processes(process_cache)
        system_cpu = psutil.cpu_percent(interval=None)
        system_cpu_values.append(system_cpu)

        for target in TARGETS:
            total_cpu = 0.0
            total_ram = 0.0

            for process in grouped.get(target, []):
                cpu, ram = read_process(process)
                total_cpu += cpu
                total_ram += ram

            statistics[target].append(
                (total_cpu, total_ram)
            )

            writer.writerow([
                f"{elapsed:.1f}",
                target,
                f"{total_cpu:.3f}",
                f"{total_ram:.3f}",
                f"{system_cpu:.3f}",
            ])

        csv_file.flush()

        if int(elapsed) % 30 == 0:
            print(
                f"elapsed={elapsed:.0f}/600s, "
                f"system_cpu={system_cpu:.1f}%",
                flush=True,
            )

        time.sleep(INTERVAL_SEC)

end_wall = datetime.now()

lines = [
    "# Week 1 Performance Measurements",
    "",
    f"- Start: {start_wall.isoformat(timespec='seconds')}",
    f"- End: {end_wall.isoformat(timespec='seconds')}",
    f"- Duration: {DURATION_SEC} s",
    f"- Sampling interval: {INTERVAL_SEC} s",
    "- Environment: TurtleBot3 Burger Gazebo simple world",
    "- ROS_DOMAIN_ID: 41",
    "- RMW: rmw_fastrtps_cpp",
    "",
    "## System CPU",
    "",
]

if system_cpu_values:
    lines.append(
        f"- Average: "
        f"{sum(system_cpu_values) / len(system_cpu_values):.2f}%"
    )
    lines.append(
        f"- Maximum: {max(system_cpu_values):.2f}%"
    )

lines.extend([
    "",
    "## ROS Node Performance",
    "",
    "| Process | Samples | CPU avg (%) | CPU max (%) | "
    "RAM avg (MB) | RAM max (MB) |",
    "|---|---:|---:|---:|---:|---:|",
])

for target in TARGETS:
    values = statistics[target]
    cpu_values = [item[0] for item in values]
    ram_values = [item[1] for item in values]

    lines.append(
        f"| {target} | {len(values)} | "
        f"{sum(cpu_values) / len(cpu_values):.2f} | "
        f"{max(cpu_values):.2f} | "
        f"{sum(ram_values) / len(ram_values):.2f} | "
        f"{max(ram_values):.2f} |"
    )

lines.extend([
    "",
    "## Evidence",
    "",
    "- `docs/evidence/day05/perf_week1_raw.csv`",
    "- `docs/evidence/day05/simple_world_10min.txt`",
    "- `docs/evidence/day05/nav2_slam_log_audit.txt`",
    "",
    "## Result",
    "",
    "- Checkpoint result: PENDING",
])

REPORT_PATH.write_text(
    "\n".join(lines) + "\n",
    encoding="utf-8",
)

print("\n=== PERFORMANCE MEASUREMENT COMPLETE ===")
print(f"CSV: {CSV_PATH}")
print(f"Report: {REPORT_PATH}")
