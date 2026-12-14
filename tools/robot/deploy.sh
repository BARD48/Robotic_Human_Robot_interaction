#!/usr/bin/env bash
# Copy the current code and the robot-side scripts to the Duckiebot, then restart the teleop server.
#   bash tools/robot/deploy.sh                 # copy + restart (~10-20 s)
#   bash tools/robot/deploy.sh --no-restart    # copy only
#   ROBOT_IP=<wifi ip> bash tools/robot/deploy.sh
# Login as in run_on_robot.sh (SSH key, or ROBOT_PASS, or asked). Never touches the robot's hri.env (settings)
# nor /data/hri (face gallery, yield history, encounter logs). Models: tools/deploy_to_robot.sh also sends them.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
HOST="${ROBOT_USER:-duckie}@${ROBOT_IP:-192.168.77.2}"
OPTS=(-o ConnectTimeout=40 -o StrictHostKeyChecking=accept-new)
tmp="$(mktemp -d)"; chmod 700 "$tmp"
trap 'rm -rf "$tmp"' EXIT
if ! ssh "${OPTS[@]}" -o BatchMode=yes "$HOST" true 2>/dev/null && [ -n "${ROBOT_PASS:-}" ]; then
  printf '#!/bin/sh\nprintf "%%s\\n" "$ROBOT_PASS"\n' > "$tmp/ap"; chmod 700 "$tmp/ap"
  export ROBOT_PASS SSH_ASKPASS="$tmp/ap" SSH_ASKPASS_REQUIRE=force DISPLAY=none
  OPTS+=(-o NumberOfPasswordPrompts=1 -o PreferredAuthentications=password -o PubkeyAuthentication=no)
fi
mkdir "$tmp/up"
for f in "$REPO"/server/*.py "$REPO/tools/duckie_selftest.py" "$REPO/tools/perf_report.sh" \
         "$REPO/sdcard/hri-setup.sh" "$REPO/sdcard/hri-test.sh" "$REPO/sdcard/hri-hotspot.sh" \
         "$REPO/sdcard/opt-apply.sh" "$REPO/sdcard/opt-revert.sh" "$REPO/sdcard/hri-docker-tcp.sh" \
         "$REPO/sdcard/opt_patch_launch.py"; do
  tr -d '\r' < "$f" > "$tmp/up/$(basename "$f")"      # Windows checkouts: no CRLF on the robot
done
scp -q "${OPTS[@]}" "$tmp"/up/* "$HOST:/home/${ROBOT_USER:-duckie}/duckie_teleop/" || { echo "scp failed" >&2; exit 1; }
echo "copied $(ls "$tmp/up" | wc -l) files to $HOST"
[ "${1:-}" = "--no-restart" ] && exit 0
bash "$HERE/run_on_robot.sh" "$HERE/robot_restart.sh"
