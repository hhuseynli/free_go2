#!/bin/bash
# Starts Go2 Wander in the background on the Jetson:  http://192.168.123.18:8080
#   ./run_wander.sh               - start, wandering OFF (switch it on in the panel)
#   ./run_wander.sh --auto        - start wandering at once
#   ./run_wander.sh --dry-run     - sensors work, NO motion command is sent to the robot
#   ./run_wander.sh stop          - stop
# Other options: python3 wander.py --help
cd "$(dirname "$0")"
# Two programs must not send motion commands to the robot at the same time; the old viewer also holds port 8080
pkill -f "[r]ealsense_viewer.py" 2>/dev/null
pkill -f "[a]pp.py --iface" 2>/dev/null
if pkill -f "[w]ander.py --iface" 2>/dev/null; then
    # on exit the old program sends StopMove and restores the Go2's built-in obstacle avoidance - wait for it to finish
    for i in $(seq 1 16); do pgrep -f "[w]ander.py --iface" >/dev/null || break; sleep 0.5; done
    # it already sent StopMove on SIGTERM; if it still hangs at exit (seen once), do not let it block the port
    if pgrep -f "[w]ander.py --iface" >/dev/null; then
        echo "old wander.py did not exit in 8 s - killing it"
        pkill -9 -f "[w]ander.py --iface"; sleep 1
    fi
fi
[ "$1" = "stop" ] && { echo "stopped"; exit 0; }
# the cyclonedds Python package was built against this library; with the version in /usr/local/lib it crashes on write
export LD_LIBRARY_PATH=$HOME/cyclonedds_ws/install/cyclonedds/lib:$LD_LIBRARY_PATH
export OMP_NUM_THREADS=1
# the log of the last run stays (logs/, the newest 30)
mkdir -p logs
if [ -s wander.log ]; then                      # never over an older log: after a power cut the clock can start in the past
    L=logs/wander_$(date -r wander.log +%Y%m%d_%H%M%S); K=$L; I=1
    while [ -e "$K.log" ]; do I=$((I+1)); K=${L}_$I; done
    mv wander.log "$K.log"
fi
ls -t logs/wander_*.log 2>/dev/null | tail -n +31 | xargs -r rm -f
nohup python3 -u wander.py --iface eth0 "$@" > wander.log 2>&1 < /dev/null &
echo "started, PID $!  (log: $(pwd)/wander.log)"
echo "panel: http://<IP>:8080   (Jetson IPs: $(hostname -I))"
