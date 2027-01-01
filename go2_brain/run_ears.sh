#!/bin/bash
# Neo's ears on the Jetson: starts the speech-to-text (GigaAM, ~/neptun/stt, see README) if it is not running, then listens.
#   ./run_ears.sh                  - the default microphone
#   ./run_ears.sh --mic dog        - the one in the Go2's own head
#   ./run_ears.sh --mic plughw:1,0 - another one (python3 ears.py --list)
#   ./run_ears.sh --stt-only       - no microphone, only the speech-to-text (hold to talk in the app)
#   ./run_ears.sh stop             - stop listening (the speech-to-text keeps running)
cd "$(dirname "$0")"
pkill -f "[e]ars.py" 2>/dev/null
[ "$1" = "stop" ] && { echo "stopped"; exit 0; }
STT=${STT_DIR:-$HOME/neptun/stt}
if ! curl -fsS -m 2 http://127.0.0.1:8769/health >/dev/null 2>&1; then
    [ -x "$STT/run_robot.sh" ] || { echo "no speech-to-text in $STT - see README, Neo"; exit 1; }
    # this computer only, and never in the way of the 10 Hz control loop
    STT_HOST=127.0.0.1 STT_THREADS=${STT_THREADS:-2} nohup nice -n 10 "$STT/run_robot.sh" > stt.log 2>&1 < /dev/null &
    for i in $(seq 90); do curl -fsS -m 1 http://127.0.0.1:8769/health >/dev/null 2>&1 && break; sleep 1; done
fi
[ "$1" = "--stt-only" ] && { echo "speech-to-text is running"; exit 0; }
export OMP_NUM_THREADS=1
# for --mic dog: the same library as in run_wander.sh
export LD_LIBRARY_PATH=$HOME/cyclonedds_ws/install/cyclonedds/lib:$LD_LIBRARY_PATH
# the voice detector needs the onnxruntime and numpy that came with the speech-to-text; for this program only
PYTHONPATH="$STT/pylib" nohup python3 -u ears.py "$@" > ears.log 2>&1 < /dev/null &
echo "listening, PID $!  (log: $(pwd)/ears.log)"
