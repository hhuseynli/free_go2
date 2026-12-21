#!/bin/bash
# Go2 Brain-i Jetson-da arxa planda işə salır:  http://192.168.123.18:8080
#   ./run_brain.sh            - normal iş
#   ./run_brain.sh --dry-run  - sensorlar işləyir, robota hərəkət əmri GÖNDƏRİLMİR
#   ./run_brain.sh stop       - dayandır
cd "$(dirname "$0")"
pkill -f "[r]ealsense_viewer.py" 2>/dev/null   # köhnə viewer kameranı və 8080 portunu tutur
pkill -f "[w]ander.py --iface" 2>/dev/null   # gəzinti proqramı da robota əmr göndərir
pkill -f "[a]pp.py --iface" 2>/dev/null && sleep 2
[ "$1" = "stop" ] && { echo "dayandırıldı"; exit 0; }
# cyclonedds Python paketi bu kitabxanaya qarşı qurulub; /usr/local/lib-dəki versiya ilə yazma zamanı çökür
export LD_LIBRARY_PATH=$HOME/cyclonedds_ws/install/cyclonedds/lib:$LD_LIBRARY_PATH
export OMP_NUM_THREADS=1   # librealsense OpenMP thread-ləri əks halda ~400% CPU yeyir
nohup python3 -u app.py --iface eth0 "$@" > brain.log 2>&1 < /dev/null &
echo "işə düşdü, PID $!  (log: $(pwd)/brain.log)"
