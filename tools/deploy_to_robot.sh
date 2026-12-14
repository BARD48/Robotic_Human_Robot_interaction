#!/usr/bin/env bash
# Laptop -> robot over the Ethernet cable: copy the current code and models, restart the teleop UI.
# Works from Git Bash on Windows, WSL or Linux (needs ssh/scp; laptop Ethernet 192.168.77.1/24).
#   tools/deploy_to_robot.sh                # copy + restart the teleop server (no boot self-test)
#   tools/deploy_to_robot.sh --no-restart   # copy only
# Never touches the robot's hri.env (settings) or /data/hri (face gallery).
set -euo pipefail

CONFIG_FILE="${XDG_CONFIG_HOME:-$HOME/.config}/duckie-teleop/config.env"
[ -f "$CONFIG_FILE" ] && source "$CONFIG_FILE"
BOT_IP="${BOT_IP:-192.168.77.2}"
BOT_USER="${BOT_USER:-duckie}"
PORT="${PORT:-8888}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REMOTE_DIR="/home/${BOT_USER}/duckie_teleop"
TARGET="${BOT_USER}@${BOT_IP}"
SSH_OPTS=(-o ConnectTimeout=8)
RESTART=1
[ "${1:-}" = "--no-restart" ] && RESTART=0

ssh "${SSH_OPTS[@]}" "$TARGET" "docker ps >/dev/null" \
  || { echo "Cannot run docker as ${BOT_USER} on ${BOT_IP} (cable? IP? docker group?)" >&2; exit 1; }

echo "=== Copying code to ${TARGET}:${REMOTE_DIR}"
ssh "${SSH_OPTS[@]}" "$TARGET" "mkdir -p ${REMOTE_DIR}/models"
scp -q "${SSH_OPTS[@]}" "$REPO"/server/*.py "$REPO/tools/duckie_selftest.py" \
    "$REPO/sdcard/hri-setup.sh" "$REPO/sdcard/hri-test.sh" "${TARGET}:${REMOTE_DIR}/"
ssh "${SSH_OPTS[@]}" "$TARGET" "chmod 755 ${REMOTE_DIR}/hri-setup.sh ${REMOTE_DIR}/hri-test.sh"

echo "=== Models (only those that differ)"
remote_sums="$(ssh "${SSH_OPTS[@]}" "$TARGET" "cd ${REMOTE_DIR}/models 2>/dev/null && sha256sum * 2>/dev/null || true")"
for f in "$REPO"/models/*; do
  [ -f "$f" ] || continue
  name="$(basename "$f")"
  sum="$(sha256sum "$f" | awk '{print $1}')"
  if printf '%s\n' "$remote_sums" | grep -q "^${sum}  ${name}$"; then
    echo "  same  $name"
  else
    echo "  send  $name"
    scp -q "${SSH_OPTS[@]}" "$f" "${TARGET}:${REMOTE_DIR}/models/${name}"
  fi
done

[ "$RESTART" = "1" ] || { echo "Copied. Not restarted (--no-restart)."; exit 0; }

echo "=== Restarting the teleop server"
ssh "${SSH_OPTS[@]}" "$TARGET" "docker exec duckiebot-interface pkill -f 'python3 /tmp/duckie_teleop.*server.py' || true; \
  HRI_QUICK=1 setsid nohup bash ${REMOTE_DIR}/hri-setup.sh </dev/null >/dev/null 2>&1 &"
for _ in $(seq 1 45); do
  if curl -fs --max-time 2 "http://${BOT_IP}:${PORT}/faces/gallery" >/dev/null 2>&1; then
    echo "Up: http://${BOT_IP}:${PORT}"
    curl -fs --max-time 2 "http://${BOT_IP}:${PORT}/faces/gallery"; echo
    exit 0
  fi
  sleep 2
done
echo "Teleop did not answer within 90 s. Logs on the robot: ${REMOTE_DIR}/hri-setup*.log and /tmp/duckie_teleop.log" >&2
exit 1
