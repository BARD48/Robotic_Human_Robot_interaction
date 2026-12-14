#!/usr/bin/env bash
# Run a script from THIS computer on the Duckiebot over SSH (WSL, Linux or Git Bash).
#   bash tools/robot/run_on_robot.sh tools/robot/robot_status.sh
#   ROBOT_IP=<robot-wifi-ip> bash tools/robot/run_on_robot.sh <script>     # over Wi-Fi instead of the cable
# The script is sent as a file (not as ssh arguments): quoting survives, and commands in it that read stdin
# (docker exec -i ...) cannot swallow the rest of it.
#
# Login, in this order (the password is NEVER stored in the repo):
#   1. an SSH key (set one up once: ssh-copy-id duckie@192.168.77.2, or ./install.sh on Linux);
#   2. ROBOT_PASS in the environment, e.g.  read -rs ROBOT_PASS; export ROBOT_PASS  (kept only in a private temp file
#      for this one call, removed on exit);
#   3. otherwise ssh asks for the password.
set -u
SCRIPT="${1:?usage: run_on_robot.sh <script-on-this-computer>}"
HOST="${ROBOT_USER:-duckie}@${ROBOT_IP:-192.168.77.2}"
OPTS=(-o ConnectTimeout=40 -o StrictHostKeyChecking=accept-new)   # the robot's sshd can take >8 s to answer
REMOTE='f=$(mktemp); cat > "$f"; bash "$f" </dev/null; rc=$?; rm -f "$f"; exit $rc'

if ssh "${OPTS[@]}" -o BatchMode=yes "$HOST" true 2>/dev/null; then
  exec ssh "${OPTS[@]}" "$HOST" "$REMOTE" < <(tr -d '\r' < "$SCRIPT")
fi
if [ -n "${ROBOT_PASS:-}" ]; then
  tmp="$(mktemp -d)"; chmod 700 "$tmp"
  trap 'rm -rf "$tmp"' EXIT
  printf '#!/bin/sh\nprintf "%%s\\n" "$ROBOT_PASS"\n' > "$tmp/ap"; chmod 700 "$tmp/ap"
  ROBOT_PASS="$ROBOT_PASS" SSH_ASKPASS="$tmp/ap" SSH_ASKPASS_REQUIRE=force DISPLAY=none \
    ssh "${OPTS[@]}" -o NumberOfPasswordPrompts=1 -o PreferredAuthentications=password -o PubkeyAuthentication=no \
        "$HOST" "$REMOTE" < <(tr -d '\r' < "$SCRIPT")
  exit $?
fi
# interactive: ssh reads the password from the terminal, the script goes in on stdin
ssh "${OPTS[@]}" "$HOST" "$REMOTE" < <(tr -d '\r' < "$SCRIPT")
