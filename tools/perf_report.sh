#!/usr/bin/env bash
# Performance snapshot ON the robot: boot timeline, CPU per process (10 s), memory, battery draw.
#   bash ~/duckie_teleop/perf_report.sh          (same numbers before/after each optimisation step)
D=/home/duckie/duckie_teleop
boot_epoch=$(( $(date +%s) - $(cut -d. -f1 /proc/uptime) ))
since_boot() { local t; t=$(date -d "$1" +%s 2>/dev/null) || return; echo $(( t - boot_epoch )); }

echo "== boot (seconds after power-on)"
echo "uptime now: $(cut -d. -f1 /proc/uptime) s"
dock=$(journalctl -b -u docker -o short-monotonic --no-pager 2>/dev/null | grep -m1 "Daemon has completed initialization" | sed -E 's/^\[ *([0-9]+)\..*/\1/')
echo "docker ready:   ${dock:-?}"
LOG=$D/hri-setup.log
if [ -f "$LOG" ]; then
  blk=$(awk '/=== hri-setup start/{b=""} {b=b $0 "\n"} END{printf "%s", b}' "$LOG")
  for key in "hri-setup start" "Docker ready" "starting teleop" "teleop ready" "self-test exit" "hri-setup done"; do
    line=$(printf '%s' "$blk" | grep -m1 "$key")
    [ -n "$line" ] && printf '%-16s %s\n' "$key:" "$(since_boot "$(echo "$line" | cut -c1-19)")"
  done
fi
echo "(boot timeline is only meaningful right after a boot; the clock may jump when NTP syncs)"

echo "== CPU over 10 s (top), load: $(cut -d' ' -f1-3 /proc/loadavg)"
top -b -d 10 -n 2 | awk '/^top -/{n++} n==2' | sed -n '3p;8,20p' | cut -c1-120

echo "== memory"; free -m | sed -n 1,3p
echo "== containers"; docker stats --no-stream --format '{{.Name}} cpu={{.CPUPerc}} mem={{.MemUsage}}' 2>/dev/null
echo "== cpu policy"; echo "online $(cat /sys/devices/system/cpu/online), max $(( $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq) / 1000 )) MHz"
echo "== battery / power"
python3 - <<'PY'
import json, urllib.request as u
try:
    s = json.loads(u.build_opener(u.ProxyHandler({})).open("http://127.0.0.1:8888/system", timeout=4).read())
    b, p = s.get("battery") or {}, s.get("power") or {}
    print({k: b.get(k) for k in ("present", "percentage", "charging", "power_w", "current_a", "cell_voltage", "usb_mode")})
    print("profile:", p.get("active"), "| cpu", s.get("cpu_pct"), "% | temp", s.get("cpu_temp_c"), "C")
except Exception as exc:
    print("teleop /system not answering:", exc)
PY
