#!/bin/bash
# Starts Neo's program after the robot was switched on. He stands still until somebody switches "Let him live" on in the app.
#   ./start_at_boot.sh on    - from now on, after every start of the Jetson
#   ./start_at_boot.sh off   - not any more
#   ./start_at_boot.sh       - what the Jetson runs (log: boot.log)
cd "$(dirname "$0")"
line="@reboot $(pwd)/start_at_boot.sh > $(pwd)/boot.log 2>&1"
others=$(crontab -l 2>/dev/null | grep -vF "start_at_boot.sh")          # read first, then write: nobody else's line gets lost
case "$1" in
    on)  printf '%s\n' "$others" "$line" | sed '/^$/d' | crontab - && echo "starts after every reboot"; exit ;;
    off) printf '%s\n' "$others" | sed '/^$/d' | crontab - && echo "does not start by itself any more"; exit ;;
esac
date
# the cable to the dog's own computer comes up a while after the Jetson
for i in $(seq 60); do ip -4 addr show eth0 2>/dev/null | grep -q "192.168.123." && break; sleep 2; done
sleep 15
pgrep -f "[w]ander.py --iface" >/dev/null && { echo "runs already"; exit 0; }
./run_showroom.sh
wait
