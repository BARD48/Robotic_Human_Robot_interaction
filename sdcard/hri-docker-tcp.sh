#!/usr/bin/env bash
# Open or close Docker's unauthenticated TCP API (port 2375). opt-apply.sh closes it; dts commands
# run from a laptop (e.g. `dts duckiebot battery upgrade`) need it open while they run.
#   sudo bash ~/duckie_teleop/hri-docker-tcp.sh on|off|status
# Changing it restarts Docker: the containers and the teleop server restart too (~1-2 min).
set -u
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OV=/etc/systemd/system/docker.service.d/options.conf
case "${1:-status}" in
  status) grep -q "tcp://" "$OV" && echo "TCP 2375: open" || echo "TCP 2375: closed"; exit 0 ;;
  on)  line='ExecStart=/usr/bin/dockerd -H unix:// -H tcp://0.0.0.0:2375' ;;
  off) line='ExecStart=/usr/bin/dockerd -H unix://' ;;
  *) echo "usage: $0 on|off|status"; exit 1 ;;
esac
[ "$(id -u)" = "0" ] || { echo "run with sudo"; exit 1; }
sed -i "s#^ExecStart=/usr/bin/dockerd .*#${line}#" "$OV"
systemctl daemon-reload
systemctl restart docker
for _ in $(seq 1 30); do docker info >/dev/null 2>&1 && break; sleep 2; done
HRI_QUICK=1 bash "$DIR/hri-setup.sh"
bash "$0" status
