#!/bin/bash
# Runs ON the robot: prints the raw encounter / motion-test traces (used by pull_traces.sh).
for f in encounter_traces probe_traces; do
  echo "=====FILE $f"
  cat /data/hri/$f.jsonl 2>/dev/null
done
echo "=====END"
