#!/bin/bash
# Runs ON the robot: is anything running (route / encounter / operator mode / motion test)? Addresses, battery.
ip -4 -br addr | grep -E 'eth0|wlan0'
python3 - <<'PY'
import json, urllib.request as u
try:
    d = json.loads(u.urlopen("http://127.0.0.1:8888/status", timeout=6).read())
except Exception as e:
    print("teleop not answering:", e); raise SystemExit
r, h, o, p = (d.get(k) or {} for k in ("route", "hri", "operator", "probe"))
print("route:", r.get("state"), "| hri:", h.get("state"), "| operator:", o.get("on"), "| probe:", p.get("phase"),
      "| face:", (d.get("face") or {}).get("enabled"))
PY
tail -n 5 /data/hri/encounters.jsonl 2>/dev/null
