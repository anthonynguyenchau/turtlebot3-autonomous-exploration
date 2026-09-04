#!/usr/bin/env python3

from pathlib import Path
import ast
import sys
import xml.etree.ElementTree as ET


workspace = Path.home() / 'tb3_auto_mapping_ws'
checks = []

python_files = [
    workspace / 'src/tb3_mission/tb3_mission/mission_manager.py',
    workspace / 'src/tb3_mission/tb3_mission/battery_simulator.py',
    workspace / 'src/tb3_mission/tb3_mission/fault_injector.py',
    workspace / 'src/tb3_mission/tb3_mission/architecture_audit.py',
    workspace
    / 'src/tb3_exploration/tb3_exploration/exploration_manager.py',
]

for path in python_files:
    try:
        ast.parse(path.read_text(), filename=str(path))
        checks.append((str(path), 'PASS'))
    except Exception as error:
        checks.append((str(path), f'FAIL: {error}'))

xml_files = [
    workspace / 'src/tb3_mission/package.xml',
    workspace / 'src/tb3_exploration/package.xml',
    workspace
    / 'src/tb3_auto_mapping/behavior_trees/tb3_navigate_recovery.xml',
]

for path in xml_files:
    try:
        ET.parse(path)
        checks.append((str(path), 'PASS'))
    except Exception as error:
        checks.append((str(path), f'FAIL: {error}'))

exploration = python_files[-1].read_text()
for marker in [
    'MISSION STOP INTERFACE',
    "'/mission/stop_requested'",
    "'/exploration/status'",
    "cancel_reason = 'mission_stop_requested'",
]:
    checks.append(
        (
            f'exploration_marker:{marker}',
            'PASS' if marker in exploration else 'FAIL',
        )
    )

failed = [item for item in checks if item[1] != 'PASS']

print('===== ENGINEERING DAYS 6-10 STATIC GATE =====')
for name, result in checks:
    print(f'{result} {name}')
print(f'failures={len(failed)}')
print('RESULT=' + ('PASS' if not failed else 'FAIL'))

sys.exit(0 if not failed else 1)
