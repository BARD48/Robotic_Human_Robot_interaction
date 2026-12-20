#!/usr/bin/env bash
# Runs on the Duckiebot HOST at every boot (systemd: duckie-hri-setup.service). Idempotent.
#  1. waits for Docker and the ros / duckiebot-interface containers (starts them if stopped)
#  2. copies teleop server, face detector, self-test and models into the container
#     (straight into the shared /tmp when the container mounts the host's /tmp: no docker cp)
#  3. installs OpenCV from the bundled wheel ONLY if `import cv2` fails (checked once per container)
#  4. starts the teleop web UI FIRST, under a loop that restarts it if it ever exits
#  5. then runs the non-motion self-test at low priority and logs it
# Progress also goes to the HDMI screen (tty1) when run at boot.
# Log: /home/duckie/duckie_teleop/hri-setup.log      Settings: hri.env next to this script
set -u

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG="${DIR}/hri-setup.log"
# At boot this runs as root; tools/deploy_to_robot.sh re-runs it as duckie, who may not own the root log.
if [ -e "$LOG" ] && [ ! -w "$LOG" ]; then LOG="${DIR}/hri-setup-$(id -un).log"; fi
exec >>"$LOG" 2>&1
log() { echo "$(date '+%F %T') $*"; }
# say: log + one line on the HDMI console, so a monitor shows boot progress (root at boot only)
say() { log "$*"; [ -w /dev/tty1 ] && echo "[HRI $(date '+%T')] $*" > /dev/tty1 2>/dev/null; true; }

AUTOSTART_TELEOP=1
TELEOP_BIND=0.0.0.0
TELEOP_PORT=8888
FACE_DETECT=1
FACE_ID=1
FACE_ID_THRESHOLD=0.45
FACE_HZ=4
FACE_THREADS=2
FACE_ON_DEMAND=1
FACE_AUTO_ENROLL=1
RUN_SELFTEST=1
CONTAINER=duckiebot-interface
# shellcheck disable=SC1091
[ -f "${DIR}/hri.env" ] && . "${DIR}/hri.env"
# HRI_QUICK=1 (used by tools/deploy_to_robot.sh): skip the boot self-test, just refresh and restart.
[ "${HRI_QUICK:-0}" = "1" ] && RUN_SELFTEST=0

ROS_ENV='source /opt/ros/noetic/setup.bash
[ -f /code/catkin_ws/devel/setup.bash ] && source /code/catkin_ws/devel/setup.bash
[ -f /environment.sh ] && source /environment.sh 2>/dev/null || true'

running() { [ "$(docker inspect -f '{{.State.Running}}' "$1" 2>/dev/null)" = "true" ]; }
in_c() { docker exec "$CONTAINER" bash -c "$1"; }

say "=== hri-setup start: waiting for Docker ==="

for _ in $(seq 1 60); do docker info >/dev/null 2>&1 && break; sleep 5; done
docker info >/dev/null 2>&1 || { log "Docker not available, giving up"; exit 1; }

# Give Duckietown's own autostart a chance first, then start what is still stopped.
for _ in $(seq 1 12); do running ros && running "$CONTAINER" && break; sleep 5; done
started=0
for c in ros "$CONTAINER"; do
  if ! running "$c"; then
    log "starting container $c"
    docker start "$c" >/dev/null || log "could not start $c"
    started=1
  fi
done
[ "$started" = "1" ] && sleep 5
running "$CONTAINER" || { say "$CONTAINER not running, giving up"; exit 1; }
say "Docker ready, containers running"

# The container mounts the host's /tmp (Duckietown's default): copy there directly, much faster
# than docker cp. Otherwise (or when the folder belongs to another user) fall back to docker cp.
shared_tmp="$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/tmp"}}{{.Source}}{{end}}{{end}}' "$CONTAINER" 2>/dev/null)"
if [ "$shared_tmp" = "/tmp" ] && mkdir -p /tmp/duckie_teleop/models 2>/dev/null \
   && [ -w /tmp/duckie_teleop ] && [ -w /tmp/duckie_teleop/models ]; then
  log "copying files to the shared /tmp/duckie_teleop"
  cp -f "${DIR}"/*.py /tmp/duckie_teleop/ \
    && cp -fu "${DIR}"/models/* /tmp/duckie_teleop/models/ \
    || log "copy failed"
  [ "$(id -u)" = "0" ] && chmod -R a+rwX /tmp/duckie_teleop  # a later deploy runs as duckie
else
  log "copying files into $CONTAINER:/tmp/duckie_teleop (docker cp)"
  in_c "mkdir -p /tmp/duckie_teleop/models"
  for f in "${DIR}"/*.py; do   # server, face detection/recognition, self-test
    docker cp "$f" "${CONTAINER}:/tmp/duckie_teleop/$(basename "$f")"
  done
  docker cp "${DIR}/models/." "${CONTAINER}:/tmp/duckie_teleop/models/"
fi

# OpenCV is checked once per container (its id is remembered): python imports cost ~1 min at boot.
cid="$(docker inspect -f '{{.Id}}' "$CONTAINER" 2>/dev/null)"
CV2_STAMP="${DIR}/.cv2_ok"
if [ -n "$cid" ] && [ "$(cat "$CV2_STAMP" 2>/dev/null)" = "$cid" ]; then
  log "OpenCV checked before for this container"
elif in_c "python3 -c 'import cv2, numpy'" 2>/dev/null; then
  log "OpenCV already present: $(in_c "python3 -c 'import cv2; print(cv2.__version__)'")"
  echo "$cid" > "$CV2_STAMP" 2>/dev/null || true
else
  WHEEL="$(ls "${DIR}"/wheels/opencv_python_headless-*.whl 2>/dev/null | head -n1)"
  if [ -z "$WHEEL" ]; then
    log "cv2 missing and no bundled wheel: face detection will be off"
  else
    log "cv2 missing: installing $(basename "$WHEEL") from the card"
    docker cp "$WHEEL" "${CONTAINER}:/tmp/$(basename "$WHEEL")"
    # --no-deps keeps ROS's numpy untouched. Fallback: unpack the wheel without pip.
    in_c "pip3 install --no-deps --no-index /tmp/$(basename "$WHEEL") || python3 -m pip install --no-deps --no-index /tmp/$(basename "$WHEEL") || python3 -c \"import site,zipfile; zipfile.ZipFile('/tmp/$(basename "$WHEEL")').extractall(site.getsitepackages()[0])\""
    if in_c "python3 -c 'import cv2, numpy; print(cv2.__version__)'"; then
      log "OpenCV install OK"
    else
      log "OpenCV still not importable (numpy missing?): face detection will be off"
    fi
  fi
fi

if [ "$AUTOSTART_TELEOP" = "1" ]; then
  # [p]ython3: the bash -c running pgrep has this pattern in its own command line; the bracket
  # keeps pgrep from matching that shell (which made "already running" true every boot).
  if in_c "pgrep -f '[p]ython3 /tmp/duckie_teleop.*server.py'" >/dev/null; then
    log "teleop server already running"
  else
    # Bound to one address (e.g. the Ethernet IP): wait until it is up (checked every 10 s).
    # 0.0.0.0 (every network: Ethernet and the Wi-Fi hotspot) needs no wait.
    if [ "$TELEOP_BIND" != "0.0.0.0" ]; then
      while ! ip -4 addr show | grep -q "inet ${TELEOP_BIND}/"; do sleep 10; done
    fi
    say "starting teleop on http://${TELEOP_BIND}:${TELEOP_PORT}"
    # The loop restarts the server if it ever exits (crash): previous run's log -> duckie_teleop.prev.log.
    # Deploys stop it with pkill -f 'python3 /tmp/duckie_teleop.*server.py', which matches this loop too.
    docker exec -d -e "TELEOP_PORT=${TELEOP_PORT}" -e "TELEOP_BIND=${TELEOP_BIND}" -e "FACE_DETECT=${FACE_DETECT}" \
      -e "FACE_ID=${FACE_ID}" -e "FACE_ID_THRESHOLD=${FACE_ID_THRESHOLD}" \
      -e "FACE_HZ=${FACE_HZ}" -e "FACE_THREADS=${FACE_THREADS}" -e "FACE_ON_DEMAND=${FACE_ON_DEMAND}" -e "FACE_AUTO_ENROLL=${FACE_AUTO_ENROLL}" \
      -e "MALLOC_ARENA_MAX=2" -e "OPENBLAS_NUM_THREADS=1" \
      "$CONTAINER" bash -c "${ROS_ENV}
while :; do
  python3 /tmp/duckie_teleop/duckie_teleop_server.py > /tmp/duckie_teleop.log 2>&1
  cp -f /tmp/duckie_teleop.log /tmp/duckie_teleop.prev.log
  sleep 3
done"
    probe_host=127.0.0.1; [ "$TELEOP_BIND" != "0.0.0.0" ] && probe_host="$TELEOP_BIND"
    # Bash TCP connect, no python start-up per try: the server binds its port right before serve_forever(),
    # so an accepted connect means /system answers. 70 x 2 s keeps the old ~140 s give-up time.
    teleop_up=0; t0=$SECONDS
    for _ in $(seq 1 70); do
      timeout 2 bash -c 'exec 3<>"/dev/tcp/$1/$2"' _ "$probe_host" "$TELEOP_PORT" 2>/dev/null && { teleop_up=1; break; }
      sleep 2
    done
    ips="$(ip -4 -o addr show 2>/dev/null | awk '$2 != "lo" && $2 != "docker0" {sub("/.*", "", $4); printf "http://%s:'"${TELEOP_PORT}"'  ", $4}')"
    if [ "$teleop_up" = "1" ]; then
      say "teleop ready: ${ips}"
    else
      say "teleop NOT ready after $((SECONDS - t0)) s (restart loop keeps trying, see /tmp/duckie_teleop.log): ${ips}"
    fi
  fi
fi

if [ "$RUN_SELFTEST" = "1" ]; then
  # Wait for the ROS master and the camera before testing.
  for _ in $(seq 1 36); do
    in_c "${ROS_ENV}
rostopic list 2>/dev/null | grep -q camera_node/image/compressed" && break
    sleep 5
  done
  log "running self-test (no motion, low priority) -> selftest-boot.log"
  in_c "${ROS_ENV}
FACE_MODEL_DIR=/tmp/duckie_teleop/models timeout 200 nice -n 15 python3 /tmp/duckie_teleop/duckie_selftest.py topics camera tof encoders imu leds button display face faceid" \
    > "${DIR}/selftest-boot.log" 2>&1
  rc=$?
  log "self-test exit code $rc ($(tail -n1 "${DIR}/selftest-boot.log"))"
fi

log "=== hri-setup done ==="
