#!/usr/bin/env bash
# Robot optimisation for the HRI project (docs/OPTIMIZASYON_PLANI.md). Run ON the robot as root:
#   sudo bash ~/duckie_teleop/opt-apply.sh        (idempotent: running it again changes nothing)
# Undo all of it:  sudo bash ~/duckie_teleop/opt-revert.sh
#  1. device-health stopped: its battery driver spins a full CPU core; the teleop server reads the battery
#  2. host services the robot does not use are disabled (ModemManager also probes the battery's serial port)
#  3. camera 30 -> 15 fps (the stream shows 15, faces are checked 1-4 times a second); the ROS nodes
#     the project does not use (2 screen renderers, robot HTTP API) are not started
#  4. untagged leftover Docker image layers are removed (tagged images and all containers stay)
#  5. the Docker API is no longer open without a password on TCP 2375 (from the next boot);
#     `sudo bash hri-docker-tcp.sh on` reopens it when dts needs it (battery firmware update)
set -u
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
B="$DIR/opt-backup"
C=duckiebot-interface
CAM=/code/catkin_ws/src/dt-duckiebot-interface/packages/camera_driver/config/jetson_nano_camera_node/duckiebot.yaml
LAUNCH=/code/catkin_ws/src/dt-duckiebot-interface/packages/duckiebot_interface/launch/all_drivers.launch
OV=/etc/systemd/system/docker.service.d/options.conf
SERVICES="snapd.service snapd.socket snapd.seeded.service snapd.apparmor.service snapd.autoimport.service
snapd.core-fixup.service snapd.recovery-chooser-trigger.service snapd.snap-repair.timer snapd.system-shutdown.service
ModemManager.service whoopsie.service kerneloops.service apport-autoreport.path apport-forward.socket
spice-vdagent.service spice-vdagentd.service rpcbind.service rpcbind.socket nfs-client.target ubuntu-fan.service
gpsd.socket pppd-dns.service udisks2.service apt-daily.timer apt-daily-upgrade.timer motd-news.timer
anacron.timer anacron.service"

[ "$(id -u)" = "0" ] || { echo "run with sudo"; exit 1; }
mkdir -p "$B"
log() { echo "$(date '+%F %T') $*" | tee -a "$DIR/opt-apply.log"; }
log "=== opt-apply start ==="

# 1. device-health
if docker inspect device-health >/dev/null 2>&1; then
  [ -f "$B/device-health.restart" ] || docker inspect -f '{{.HostConfig.RestartPolicy.Name}}' device-health > "$B/device-health.restart"
  docker update --restart=no device-health >/dev/null && docker stop -t 5 device-health >/dev/null \
    && log "device-health stopped, restart=no (was: $(cat "$B/device-health.restart"))"
fi

# 2. host services
for u in $SERVICES; do
  if [ "$(systemctl is-enabled "$u" 2>/dev/null)" = "enabled" ]; then
    echo "$u" >> "$B/services.disabled"
    if systemctl disable --now "$u" >/dev/null 2>&1; then log "disabled $u"; else log "could not disable $u"; fi
  fi
done
[ -f "$B/services.disabled" ] && sort -u -o "$B/services.disabled" "$B/services.disabled"

# 3. camera fps + unused ROS nodes (inside the container; originals kept as *.hri-orig)
changed=0
docker exec "$C" sh -c "[ -f $CAM.hri-orig ] || cp $CAM $CAM.hri-orig; [ -f $LAUNCH.hri-orig ] || cp $LAUNCH $LAUNCH.hri-orig"
if ! docker exec "$C" grep -q '^framerate: 15$' "$CAM"; then
  docker exec "$C" sed -i 's/^framerate: .*/framerate: 15/' "$CAM" && changed=1 && log "camera framerate -> 15"
fi
if ! docker exec "$C" grep -q HRI_DT_EXTRAS "$LAUNCH"; then
  docker cp "$DIR/opt_patch_launch.py" "$C:/tmp/hri_patch_launch.py" \
    && docker exec "$C" python3 /tmp/hri_patch_launch.py "$LAUNCH" \
    && changed=1 && log "launch: health/robot_info renderers and robot_http_api off" \
    || log "launch file not changed (pattern not found)"
fi
if [ "$changed" = "1" ]; then
  log "restarting $C for the driver changes"
  docker restart -t 10 "$C" >/dev/null
  HRI_QUICK=1 bash "$DIR/hri-setup.sh"
  log "teleop restarted"
fi

# 4. untagged leftover image layers
freed="$(docker image prune -f 2>/dev/null | tail -n1)"
log "docker image prune: ${freed:-nothing}"

# 5. Docker TCP API
if grep -q "tcp://0.0.0.0:2375" "$OV" 2>/dev/null; then
  if grep -qs "2375" /usr/local/bin/dt-* /etc/environment; then
    log "TCP 2375 is used by a dt-* script: left open"
  else
    [ -f "$B/docker-options.conf" ] || cp "$OV" "$B/docker-options.conf"
    sed -i 's#^ExecStart=/usr/bin/dockerd .*#ExecStart=/usr/bin/dockerd -H unix://#' "$OV"
    systemctl daemon-reload
    log "Docker TCP 2375 closed from the next boot (hri-docker-tcp.sh on reopens it)"
  fi
fi
log "=== opt-apply done ==="
