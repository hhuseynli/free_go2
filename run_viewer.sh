#!/bin/bash
# Starts the Go2 RealSense viewer in the background on the Jetson.
# Browser: http://192.168.123.18:8080      Stop: ./run_viewer.sh stop
cd "$(dirname "$0")"
pkill -f "[r]ealsense_viewer.py --no-gui" 2>/dev/null && sleep 1
[ "$1" = "stop" ] && { echo "stopped"; exit 0; }
nohup python3 -u realsense_viewer.py --no-gui --web --imu "$@" > viewer.log 2>&1 < /dev/null &
echo "started, PID $!  (log: $(pwd)/viewer.log)"
