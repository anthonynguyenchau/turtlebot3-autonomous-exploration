#!/usr/bin/env bash
set -euo pipefail

WS="$HOME/tb3_auto_mapping_ws"
cd "$WS"

stamp="$(date +%Y%m%d_%H%M%S)"
output="docs/engineering_days6_10/day10_evidence_${stamp}.tar.gz"
mkdir -p "$(dirname "$output")"

tar -czf "$output" \
  src/tb3_mission \
  src/tb3_exploration \
  src/tb3_interfaces \
  src/tb3_auto_mapping/config \
  src/tb3_auto_mapping/behavior_trees \
  scripts \
  docs/day5_endurance \
  docs/perf_week1.md 2>/dev/null || {
    echo "FAIL: Could not create complete evidence bundle"
    exit 1
  }

sha256sum "$output" > "${output}.sha256"
echo "EVIDENCE_BUNDLE=$output"
echo "SHA256=${output}.sha256"
