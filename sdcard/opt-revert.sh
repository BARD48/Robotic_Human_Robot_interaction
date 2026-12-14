#!/usr/bin/env bash
# Undo opt-apply.sh. Run ON the robot:  sudo bash ~/duckie_teleop/opt-revert.sh
# (The project code itself is reverted by deploying the backup folder
#  yedek_2026-12-13_optimizasyon_oncesi from the laptop.)
set -u
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
B="$DIR/opt-backup"
C=duckiebot-interface
CAM=/code/catkin_ws/src/dt-duckiebot-interface/packages/camera_driver/config/jetson_nano_camera_node/duckiebot.yaml
LAUNCH=/code/catkin_ws/src/dt-duckiebot-interface/packages/duckiebot_interface/launch/all_drivers.launch
OV=/etc/systemd/system/docker.service.d/options.conf
[ "$(id -u)" = "0" ] || { echo "run with sudo"; exit 1; }
log() { echo "$(date '+%F %T') $*" | tee -a "$DIR/opt-apply.log"; }
log "=== opt-revert start ==="

# Docker TCP API (takes effect at the next boot or Docker restart)
if [ -f "$B/docker-options.conf" ]; then
  cp "$B/docker-options.conf" "$OV" && systemctl daemon-reload && rm -f "$B/docker-options.conf"
  log "Docker options restored (TCP 2375 open again from the next boot)"
fi

# services
if [ -f "$B/services.disabled" ]; then
  while read -r u; do
    [ -n "$u" ] && systemctl enable --now "$u" >/dev/null 2>&1 && log "enabled $u"
  done < "$B/services.disabled"
  rm -f "$B/services.disabled"
fi

# device-health
if docker inspect device-health >/dev/null 2>&1; then
  pol="$(cat "$B/device-health.restart" 2>/dev/null)"; pol="${pol:-always}"
  docker update --restart="$pol" device-health >/dev/null && docker start device-health >/dev/null \
    && log "device-health started, restart=$pol"
  rm -f "$B/device-health.restart"
fi

# CPU: every core and the full clock; the teleop server then keeps "performance"
for c in /sys/devices/system/cpu/cpu[1-9]*/online; do [ -f "$c" ] && echo 1 > "$c"; done
cat /sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq > /sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq 2>/dev/null
for f in /data/hri/power_profile.json; do
  [ -d "$(dirname "$f")" ] && echo '{"profile": "performance", "auto_saver": false}' > "$f"
done
log "CPU back to all cores, full clock (power profile: performance)"

# camera fps + launch file
if docker exec "$C" sh -c "[ -f $CAM.hri-orig ] && cp $CAM.hri-orig $CAM && rm $CAM.hri-orig; [ -f $LAUNCH.hri-orig ] && cp $LAUNCH.hri-orig $LAUNCH && rm $LAUNCH.hri-orig; true"; then
  log "camera and launch files restored; restarting $C"
  docker restart -t 10 "$C" >/dev/null
  HRI_QUICK=1 bash "$DIR/hri-setup.sh"
fi
log "=== opt-revert done ==="
