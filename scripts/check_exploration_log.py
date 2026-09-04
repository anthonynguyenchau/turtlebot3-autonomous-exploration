#!/usr/bin/env python3

import argparse
import re
from pathlib import Path


parser = argparse.ArgumentParser()
parser.add_argument("exploration_log")
parser.add_argument("--nav-log")
args = parser.parse_args()

log_path = Path(args.exploration_log)
text = log_path.read_text(
    encoding="utf-8",
    errors="replace",
)

frontier_lines = [
    line
    for line in text.splitlines()
    if line.startswith("Frontier:")
]

accounting_errors = []

for number, line in enumerate(frontier_lines, start=1):
    values = {
        key: int(value)
        for key, value in re.findall(
            r"([A-Za-z_]+)=([0-9]+)",
            line,
        )
    }

    seeds = values.get("seeds")
    candidates = values.get("candidates")

    if seeds is None or candidates is None:
        accounting_errors.append(
            (number, "missing seeds/candidates", line)
        )
        continue

    rejected = sum(
        value
        for key, value in values.items()
        if key.startswith("reject_")
    )

    accounted = candidates + rejected

    if accounted != seeds:
        accounting_errors.append(
            (
                number,
                f"seeds={seeds}, accounted={accounted}",
                line,
            )
        )

map_areas = [
    float(value)
    for value in re.findall(
        r"map_area=([0-9.]+)\s*m²",
        text,
    )
]

summary = {}

for key in (
    "runtime_sec",
    "attempts",
    "terminal_state",
    "supervisor_escalated",
    "frontier_goals_succeeded",
):
    matches = re.findall(
        rf"^{key}=(.+)$",
        text,
        flags=re.MULTILINE,
    )

    if matches:
        summary[key] = matches[-1]

print("=== EXPLORATION SUMMARY ===")

for key, value in summary.items():
    print(f"{key}={value}")

print()
print("=== GOAL EVENTS ===")
print(
    "succeeded=",
    len(re.findall(
        r"FRONTIER GOAL \d+: SUCCEEDED",
        text,
    )),
)
print(
    "failed=",
    len(re.findall(
        r"FRONTIER GOAL \d+: FAILED",
        text,
    )),
)
print(
    "cancelled=",
    len(re.findall(
        r"FRONTIER GOAL \d+: CANCEL",
        text,
    )),
)
print(
    "unproductive=",
    text.count("UNPRODUCTIVE GOAL"),
)
print(
    "regional_blacklists=",
    text.count("BLACKLIST REGION"),
)

print()
print("=== MAP AREA ===")

if map_areas:
    print(f"first={map_areas[0]:.3f} m²")
    print(f"last={map_areas[-1]:.3f} m²")
    print(
        f"net_growth="
        f"{map_areas[-1] - map_areas[0]:.3f} m²"
    )
    print(f"maximum={max(map_areas):.3f} m²")
else:
    print("No map_area values found.")

print()
print("=== SEED ACCOUNTING ===")
print(f"frontier_cycles={len(frontier_lines)}")

if accounting_errors:
    print(
        f"FAIL: {len(accounting_errors)} "
        "frontier cycles have accounting errors."
    )

    for item in accounting_errors:
        print(f"cycle={item[0]}: {item[1]}")
        print(item[2])
else:
    print(
        "PASS: candidates + all rejects = seeds "
        "for every frontier cycle."
    )

if args.nav_log:
    nav_text = Path(args.nav_log).read_text(
        encoding="utf-8",
        errors="replace",
    )

    print()
    print("=== NAV2 / SLAM LOG ===")
    print(
        "worldToMap_failed=",
        nav_text.count("worldToMap failed"),
    )
    print(
        "errors=",
        len(re.findall(
            r"\[ERROR\]",
            nav_text,
        )),
    )
    print(
        "fatals=",
        len(re.findall(
            r"\[FATAL\]",
            nav_text,
        )),
    )
    print(
        "slam_errors=",
        len(re.findall(
            r"slam_toolbox.*"
            r"(error|failed|exception)",
            nav_text,
            flags=re.IGNORECASE,
        )),
    )
