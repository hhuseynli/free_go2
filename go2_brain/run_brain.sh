#!/bin/bash
# Starts Go2 Brain in the background on the Jetson:  http://192.168.123.18:8080
#   ./run_brain.sh            - normal
#   ./run_brain.sh --dry-run  - sensors work, NO motion command is sent to the robot
#   ./run_brain.sh stop       - stop
cd "$(dirname "$0")"
pkill -f "[r]ealsense_viewer.py" 2>/dev/null   # the old viewer holds the camera and port 8080
pkill -f "[w]ander.py --iface" 2>/dev/null   # the wandering program sends commands to the robot too
pkill -f "[a]pp.py --iface" 2>/dev/null && sleep 2
[ "$1" = "stop" ] && { echo "stopped"; exit 0; }
# the cyclonedds Python package was built against this library; with the version in /usr/local/lib it crashes on write
export LD_LIBRARY_PATH=$HOME/cyclonedds_ws/install/cyclonedds/lib:$LD_LIBRARY_PATH
export OMP_NUM_THREADS=1   # otherwise the librealsense OpenMP threads eat ~400% CPU
nohup python3 -u app.py --iface eth0 "$@" > brain.log 2>&1 < /dev/null &
echo "started, PID $!  (log: $(pwd)/brain.log)"
