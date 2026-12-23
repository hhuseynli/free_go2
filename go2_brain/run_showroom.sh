#!/bin/bash
# Neo in the showroom, with everything on.   ./run_showroom.sh [more options]   ·   ./run_showroom.sh stop
# Settings of this place, not in git: showroom.env, for example
#   STT=http://192.168.1.20:9000
#   CAM_UP=45                # how far the depth camera looks up, deg (only counts when it has no IMU)
#   TLS_CERT=/home/unitree/cert/fullchain.pem
#   TLS_KEY=/home/unitree/cert/privkey.pem
cd "$(dirname "$0")"
[ "$1" = "stop" ] && exec ./run_wander.sh stop
[ -f showroom.env ] && . ./showroom.env
opt=(--life --moods --greet --card-for-new --speed 0.3 --cam-up "${CAM_UP:-45}")
[ -f models/face_detection_yunet_2023mar.onnx ] && opt+=(--faces)
[ -n "$STT" ] && opt+=(--stt "$STT")
[ -n "$TLS_CERT" ] && [ -n "$TLS_KEY" ] && opt+=(--tls-cert "$TLS_CERT" --tls-key "$TLS_KEY")
# It starts standing still. Switch "Let it live" on in the app when the floor is clear.
exec ./run_wander.sh "${opt[@]}" "$@"
