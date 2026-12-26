#!/bin/bash
# Neo in the showroom, with everything on.   ./run_showroom.sh [more options]   ·   ./run_showroom.sh stop
# Settings of this place, not in git: showroom.env, for example
#   MIC=plughw:2,0                      a USB microphone (python3 ears.py --list); without it the Go2's own; MIC=off: none
#   CAM_UP=45                           how far the depth camera looks up, deg (only counts when it has no IMU)
#   VOLUME=10                           speaker, 0-10, set at every start
#   TLS_CERT=/home/unitree/cert/fullchain.pem
#   TLS_KEY=/home/unitree/cert/privkey.pem
cd "$(dirname "$0")"
[ "$1" = "stop" ] && { ./run_ears.sh stop; exec ./run_wander.sh stop; }
[ -f showroom.env ] && . ./showroom.env
opt=(--life --no-pauses --moods --greet --card-for-new --speed 0.3 --cam-up "${CAM_UP:-45}" --volume "${VOLUME:-10}")
[ -f models/face_recognition_sface_2021dec.onnx ] && opt+=(--faces)
# the speech-to-text needs a while to start: not in the way of the robot
if [ "$MIC" = off ]; then ./run_ears.sh --stt-only & else ./run_ears.sh --mic "${MIC:-dog}" & fi
[ -n "$TLS_CERT" ] && [ -n "$TLS_KEY" ] && opt+=(--tls-cert "$TLS_CERT" --tls-key "$TLS_KEY")
# It starts standing still. Switch "Let it live" on in the app when the floor is clear.
exec ./run_wander.sh "${opt[@]}" "$@"
