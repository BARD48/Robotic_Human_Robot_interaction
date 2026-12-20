#!/usr/bin/env bash
# Boot-time Wi-Fi choice (runs as root from hri-wifi-boot.service).
#   1. Look for the phone hotspots in order (default: see ORDER below),
#      again and again for HRI_WIFI_WINDOW_S seconds (default 60).
#   2. If none could be joined, broadcast the robot's own network chicken-hri (10.42.0.1).
#   3. Afterwards check every 20 s: if wlan0 has been without any network for 60 s
#      (e.g. the phone hotspot went away), run the same search again.
# Why: NetworkManager starts the hotspot ~4 s after boot, before a phone is seen, and a
# card in hotspot mode never scans again, so the robot stayed on chicken-hri.
# Ethernet (192.168.77.2) is not touched. Log: /home/duckie/duckie_teleop/hri-wifi-boot.log
set -u
ORDER="${HRI_WIFI_ORDER:-hri-galaxy hri-internet hri-baha}"   # NetworkManager connection names, in order
WINDOW="${HRI_WIFI_WINDOW_S:-60}"
AP=hri-hotspot
DEV=wlan0
LOG=/home/duckie/duckie_teleop/hri-wifi-boot.log

log() { echo "$(date '+%F %T') $*" >> "$LOG"; }
active() { nmcli -t -f NAME,DEVICE con show --active 2>/dev/null | grep ":$DEV$" | cut -d: -f1; }
exists() { nmcli -t -f NAME con show 2>/dev/null | grep -qxF "$1"; }
ssid_of() { nmcli -g 802-11-wireless.ssid con show "$1" 2>/dev/null; }

search() {
  local end=$(( $(date +%s) + WINDOW )) c s seen
  nmcli dev set "$DEV" autoconnect no >/dev/null 2>&1      # we choose, not NetworkManager
  [ "$(active)" = "$AP" ] && nmcli con down "$AP" >/dev/null 2>&1 && sleep 2
  while [ "$(date +%s)" -lt "$end" ]; do
    nmcli dev wifi rescan ifname "$DEV" >/dev/null 2>&1; sleep 4
    seen="$(nmcli -t -f SSID dev wifi list ifname "$DEV" 2>/dev/null)"
    for c in $ORDER; do
      exists "$c" || continue
      s="$(ssid_of "$c")"
      printf '%s\n' "$seen" | grep -qxF "$s" || continue
      log "found '$s', joining $c"
      if timeout 30 nmcli con up "$c" ifname "$DEV" >/dev/null 2>&1; then
        log "joined $c: $(ip -4 -br addr show "$DEV" | awk '{print $3}')"
        nmcli dev set "$DEV" autoconnect yes >/dev/null 2>&1
        return 0
      fi
      log "could not join $c"
    done
    sleep 2
  done
  log "no phone hotspot within ${WINDOW}s: broadcasting $AP"
  nmcli con up "$AP" ifname "$DEV" >/dev/null 2>&1 || log "could not start $AP"
  nmcli dev set "$DEV" autoconnect yes >/dev/null 2>&1
  return 1
}

# Wait for NetworkManager and wlan0 (at most 90 s).
for _ in $(seq 1 45); do nmcli -t -f DEVICE dev 2>/dev/null | grep -qx "$DEV" && break; sleep 2; done
log "start: order '$ORDER', window ${WINDOW}s, now on '$(active)'"
search

idle=0
while sleep 20; do
  if [ -n "$(active)" ]; then idle=0; continue; fi
  idle=$((idle + 1))
  if [ "$idle" -ge 3 ]; then log "wlan0 without a network for 60 s: searching again"; search; idle=0; fi
done
