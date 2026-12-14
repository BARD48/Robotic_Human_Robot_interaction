#!/bin/bash
# Runs ON the robot (via run_on_robot.sh / deploy.sh): restart the teleop server with the copied code, report.
D=~/duckie_teleop
chmod 755 $D/hri-setup.sh $D/hri-test.sh 2>/dev/null
docker exec duckiebot-interface pkill -f '[p]ython3 /tmp/duckie_teleop.*server.py' && echo "old teleop stopped"
sleep 1
HRI_QUICK=1 setsid nohup bash $D/hri-setup.sh </dev/null >/dev/null 2>&1 &
get() { python3 -c 'import sys,urllib.request as u; print(u.urlopen(sys.argv[1], timeout=4).read().decode())' "$1" 2>/dev/null; }
for i in $(seq 1 90); do get http://127.0.0.1:8888/system >/dev/null && { echo "teleop up after ~$((i*2)) s"; break; }; sleep 2; done
docker exec duckiebot-interface grep -E 'Face|listening|Odometry' /tmp/duckie_teleop.log | tail -n 6
