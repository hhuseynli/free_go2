#!/bin/bash
# Go2 RealSense viewer-i Jetson-da arxa planda işə salır.
# Brauzer: http://192.168.123.18:8080      Dayandırmaq: ./run_viewer.sh stop
cd "$(dirname "$0")"
pkill -f "[r]ealsense_viewer.py --no-gui" 2>/dev/null && sleep 1
[ "$1" = "stop" ] && { echo "dayandırıldı"; exit 0; }
nohup python3 -u realsense_viewer.py --no-gui --web --imu "$@" > viewer.log 2>&1 < /dev/null &
echo "işə düşdü, PID $!  (log: $(pwd)/viewer.log)"
