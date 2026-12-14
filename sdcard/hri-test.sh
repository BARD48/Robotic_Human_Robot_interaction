#!/usr/bin/env bash
# Run ON THE ROBOT (ssh duckie@192.168.77.2, or a keyboard/monitor on the Jetson):
#   ~/duckie_teleop/hri-test.sh host               # read-only host checks only (Jetson, disk, containers, OpenCV)
#   ~/duckie_teleop/hri-test.sh                    # host checks + all sensor tests (no motor motion)
#   ~/duckie_teleop/hri-test.sh camera tof face    # selected tests
#   ~/duckie_teleop/hri-test.sh wheels --motion    # drive motors: ROBOT ON A STAND, WHEELS IN THE AIR
#   ~/duckie_teleop/hri-test.sh --interactive      # ask for hand / button / LED / face checks
# Tests: topics camera tof encoders imu wheels leds button display face faceid   (see duckie_selftest.py -h)
# Same checks as tools/run_selftest.sh on the laptop, without needing the laptop.
set -uo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONTAINER=duckiebot-interface

HOST_ONLY=0
ARGS=()
for a in "$@"; do
  if [ "$a" = "host" ]; then HOST_ONLY=1; else ARGS+=("$a"); fi
done

echo "=== Host checks (read-only) ==="
echo "model     : $(tr -d '\0' < /proc/device-tree/model 2>/dev/null || echo unknown)"
echo "L4T       : $(head -n1 /etc/nv_tegra_release 2>/dev/null || echo unknown)"
echo "OS        : $(. /etc/os-release && echo "$PRETTY_NAME")"
echo "RAM       : $(free -m | awk '/Mem:/{print $2" MiB total, "$7" MiB available"}')"
echo "swap      : $(free -m | awk '/Swap:/{print $2" MiB"}')"
echo "disk /    : $(df -h / | awk 'NR==2{print $4" free of "$2" ("$5" used)"}')"
echo "power mode: $(nvpmodel -q 2>/dev/null | head -n2 | tr '\n' ' ' || echo n/a)"
echo "eth0      : $(ip -4 -br addr show eth0 2>/dev/null || echo 'not found')"
echo "wlan0     : $(ip -4 -br addr show wlan0 2>/dev/null || echo 'not found')"
echo "boot setup: $(systemctl is-active duckie-hri-setup.service 2>/dev/null), last log line: $(tail -n1 "${DIR}/hri-setup.log" 2>/dev/null || echo none)"
echo "--- containers"
docker ps -a --format '  {{.Names}}\t{{.Status}}\t{{.Image}}' 2>/dev/null | sort
if [ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" != "true" ]; then
  echo "  $CONTAINER not running: start it with  docker start ros $CONTAINER"
  exit 1
fi
echo "--- inside $CONTAINER"
docker exec "$CONTAINER" python3 -c "
import sys; print('  python', sys.version.split()[0])
for m in ('cv2','numpy','rospy'):
    try:
        mod=__import__(m); print('  %-6s %s' % (m, getattr(mod,'__version__','ok')))
    except Exception as e: print('  %-6s MISSING (%s)' % (m, e))
"
echo "  teleop server: $(docker exec "$CONTAINER" pgrep -f 'python3 /tmp/duckie_teleop.*server.py' >/dev/null && echo running || echo 'not running')"

[ "$HOST_ONLY" = "1" ] && exit 0

echo "=== Copying test files into ${CONTAINER} ==="
docker exec "$CONTAINER" mkdir -p /tmp/duckie_teleop/models
for f in duckie_selftest.py face_detection.py face_identity.py; do docker cp "${DIR}/$f" "${CONTAINER}:/tmp/duckie_teleop/$f"; done
docker cp "${DIR}/models/." "${CONTAINER}:/tmp/duckie_teleop/models/"

echo "=== Sensor tests ==="
TTY=(-i); [ -t 0 ] && TTY=(-it)
docker exec "${TTY[@]}" "$CONTAINER" bash -lc '
  source /opt/ros/noetic/setup.bash
  [ -f /code/catkin_ws/devel/setup.bash ] && source /code/catkin_ws/devel/setup.bash
  [ -f /environment.sh ] && source /environment.sh 2>/dev/null || true
  exec python3 /tmp/duckie_teleop/duckie_selftest.py "$@"
' hri-test "${ARGS[@]+"${ARGS[@]}"}"
