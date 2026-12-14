#!/usr/bin/env bash
# Copy the robot's raw traces here, then replay them with the current code:
#   bash tools/robot/pull_traces.sh [out_dir]       -> out_dir/traces_encounter.jsonl, out_dir/traces_probe.jsonl
#   python tools/replay_traces.py out_dir/traces_probe.jsonl
# The traces hold face sizes/positions only (no images), but they are participant data: keep them out of git.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${1:-traces}"
mkdir -p "$OUT"
bash "$HERE/run_on_robot.sh" "$HERE/robot_print_traces.sh" | awk -v o="$OUT" '
  /^=====FILE encounter_traces/ {f = o "/traces_encounter.jsonl"; printf "" > f; next}
  /^=====FILE probe_traces/     {f = o "/traces_probe.jsonl";     printf "" > f; next}
  /^=====END/ {f = ""}
  f && /^\{/ {print >> f}'
wc -l "$OUT"/traces_*.jsonl 2>/dev/null
