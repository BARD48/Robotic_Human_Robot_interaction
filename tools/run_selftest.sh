#!/usr/bin/env bash
# Run from the laptop (Linux, or WSL/Git Bash with ssh). Uses the same config as duckie-teleop.
#   tools/run_selftest.sh host                 # read-only host checks only (Jetson, disk, containers, OpenCV)
#   tools/run_selftest.sh                      # host checks + all sensor tests (no motor motion)
#   tools/run_selftest.sh camera tof           # selected tests
#   tools/run_selftest.sh wheels --motion      # drive motors: ROBOT ON A STAND, WHEELS IN THE AIR
#   tools/run_selftest.sh --interactive        # ask for hand / button / LED / face checks
set -euo pipefail

CONFIG_FILE="${XDG_CONFIG_HOME:-$HOME/.config}/duckie-teleop/config.env"
[ -f "$CONFIG_FILE" ] && source "$CONFIG_FILE"
BOT_IP="${BOT_IP:-192.168.77.2}"
BOT_USER="${BOT_USER:-duckie}"
SSH_HOST="${SSH_HOST:-duckie}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REMOTE_DIR="/home/${BOT_USER}/duckie_teleop"
CONTAINER="duckiebot-interface"

if [ -f "$HOME/.ssh/config" ] && grep -qE "^Host[[:space:]]+${SSH_HOST}([[:space:]]|$)" "$HOME/.ssh/config"; then
  TARGET="$SSH_HOST"
else
  TARGET="${BOT_USER}@${BOT_IP}"
fi
SSH_OPTS=(-o ConnectTimeout=8)

HOST_ONLY=0
ARGS=()
for a in "$@"; do
  if [ "$a" = "host" ]; then HOST_ONLY=1; else ARGS+=("$a"); fi
done

echo "=== Host checks on ${TARGET} (read-only) ==="
ssh "${SSH_OPTS[@]}" "$TARGET" "CONTAINER=${CONTAINER} bash -s" <<'EOF'
echo "model     : $(tr -d '\0' < /proc/device-tree/model 2>/dev/null || echo unknown)"
echo "L4T       : $(head -n1 /etc/nv_tegra_release 2>/dev/null || echo unknown)"
echo "OS        : $(. /etc/os-release && echo "$PRETTY_NAME")"
echo "RAM       : $(free -m | awk '/Mem:/{print $2" MiB total, "$7" MiB available"}')"
echo "swap      : $(free -m | awk '/Swap:/{print $2" MiB"}')"
echo "disk /    : $(df -h / | awk 'NR==2{print $4" free of "$2" ("$5" used)"}')"
echo "power mode: $(nvpmodel -q 2>/dev/null | head -n2 | tr '\n' ' ' || echo n/a)"
echo "--- containers"
docker ps -a --format '  {{.Names}}\t{{.Status}}\t{{.Image}}' 2>/dev/null | sort
echo "--- images: $(docker images -q | wc -l) images, $(docker system df --format '{{.Type}} {{.Size}}' 2>/dev/null | head -n1)"
if [ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" = "true" ]; then
  echo "--- inside $CONTAINER"
  docker exec "$CONTAINER" python3 -c "
import sys; print('  python', sys.version.split()[0])
for m in ('cv2','numpy','rospy'):
    try:
        mod=__import__(m); print('  %-6s %s' % (m, getattr(mod,'__version__','ok')))
    except Exception as e: print('  %-6s MISSING (%s)' % (m, e))
"
  docker exec "$CONTAINER" bash -c 'pip3 --version 2>/dev/null || echo "  pip3 MISSING"'
else
  echo "  $CONTAINER not running (start it, or run duckie-teleop once)"
fi
EOF

[ "$HOST_ONLY" = "1" ] && exit 0

echo "=== Copying test files into ${CONTAINER} ==="
ssh "${SSH_OPTS[@]}" "$TARGET" "mkdir -p ${REMOTE_DIR}/models"
scp -q "${SSH_OPTS[@]}" "${REPO_DIR}/tools/duckie_selftest.py" "${REPO_DIR}/server/face_detection.py" "${REPO_DIR}/server/face_identity.py" "${TARGET}:${REMOTE_DIR}/"
scp -q "${SSH_OPTS[@]}" "${REPO_DIR}"/models/* "${TARGET}:${REMOTE_DIR}/models/"
ssh "${SSH_OPTS[@]}" "$TARGET" "docker exec ${CONTAINER} mkdir -p /tmp/duckie_teleop && docker cp ${REMOTE_DIR}/. ${CONTAINER}:/tmp/duckie_teleop/"

echo "=== Sensor tests ==="
QUOTED="$(printf ' %q' "${ARGS[@]+"${ARGS[@]}"}")"
ssh -t "${SSH_OPTS[@]}" "$TARGET" "docker exec -it ${CONTAINER} bash -lc '
  source /opt/ros/noetic/setup.bash
  [ -f /code/catkin_ws/devel/setup.bash ] && source /code/catkin_ws/devel/setup.bash
  [ -f /environment.sh ] && source /environment.sh 2>/dev/null || true
  python3 /tmp/duckie_teleop/duckie_selftest.py ${QUOTED}
'"
