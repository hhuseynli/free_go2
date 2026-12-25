#!/bin/bash
# The object model: names for sofas, chairs, tables, plants, screens... in the app. Two steps; model files never go into git.
#
#   1. on a PC (needs uv, internet, about 2 GB):  ./get_objects.sh pc
#        downloads YOLO26m from Ultralytics' own release page, checks it and makes models/objects.onnx. Then copy it to the robot:
#        scp models/objects.onnx models/objects.sha256 models/objects_check.* unitree@<robot>:free_go2/go2_brain/models/
#   2. on the robot (no internet needed):         ./get_objects.sh
#        checks the copy, builds models/objects.engine for its graphics chip, tries it out and only then puts it in place.
#        Stop wander.py first: both want the graphics chip, and that also spoils the build. Longer than the pose model, which took 19 minutes.
#
# To take it away: rm models/objects.engine and start again. The app then shows shapes without names.
# Licence of YOLO26: AGPL-3.0 (https://ultralytics.com/license). Selling Neo with it needs their licence.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"
URL=https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26m.pt
SHA=401cea9ab23ad19246ff7744859816bc599f350e93c9dd30367b6f0a0745d0b7
PICTURE=http://images.cocodataset.org/val2017/000000013923.jpg      # a room with furniture, to see that the robot finds the same in it as the PC
PSHA=91494500cd053f1c4e547edc53f62edce2b088588bf9b4dbc8ceaea86ad4d49e
TRT=/usr/src/tensorrt/bin/trtexec
mkdir -p models

if [ "${1:-}" = pc ]; then
    W=${NEO_OBJECTS_CACHE:-$HOME/.cache/neo_objects}; mkdir -p "$W"
    [ -f "$W/yolo26m.pt" ] || { curl -fL --retry 3 -o "$W/part" "$URL"; mv "$W/part" "$W/yolo26m.pt"; }
    curl -fsSL --retry 3 -o "$W/room.jpg" "$PICTURE"
    echo "$SHA  $W/yolo26m.pt
$PSHA  $W/room.jpg" | sha256sum -c -
    [ -x "$W/venv/bin/python" ] || uv venv -q -p 3.12 "$W/venv"
    uv pip install -q -p "$W/venv/bin/python" --index https://download.pytorch.org/whl/cpu --index-strategy unsafe-best-match ultralytics==8.4.257 onnx onnxslim onnxruntime
    # opset 12 like the pose model; 640 x 384: the front picture without grey bars; end2end off: the plain (84, N) answer that spotter.decode reads
    (cd "$W" && YOLO_CONFIG_DIR="$W" venv/bin/python -c "
from ultralytics import YOLO
YOLO('yolo26m.pt').export(format='onnx', imgsz=[384, 640], opset=12, simplify=True, end2end=False, device='cpu')")
    mv "$W/yolo26m.onnx" models/objects.onnx
    cp "$W/room.jpg" models/objects_check.jpg
    "$W/venv/bin/python" spotter.py models/objects.onnx --write
    (cd models && sha256sum objects.onnx objects_check.jpg objects_check.json > objects.sha256)
    echo "Ready. Copy to the robot: models/objects.onnx models/objects.sha256 models/objects_check.jpg models/objects_check.json"
    exit 0
fi

[ -x "$TRT" ] || { echo "No $TRT: this step belongs on the robot. On a PC: ./get_objects.sh pc"; exit 1; }
[ -f models/objects.sha256 ] || { echo "models/objects.onnx is not here yet: ./get_objects.sh pc on a PC, then copy it"; exit 1; }
(cd models && sha256sum -c objects.sha256)
if pgrep -f "python3.* wander.py" > /dev/null && [ "${1:-}" != --beside ]; then
    echo "wander.py is running: stop it first (or: ./get_objects.sh --beside, slower and not as good)"; exit 1
fi
date
nice -n 10 "$TRT" --onnx=models/objects.onnx --saveEngine=models/objects_new.engine --fp16 --buildOnly > models/objects_build.log 2>&1 \
    || { tail -20 models/objects_build.log; rm -f models/objects_new.engine; echo "NOT built. Nothing was changed."; exit 1; }
date
python3 spotter.py models/objects_new.engine || { rm -f models/objects_new.engine; echo "The new engine is NOT good. Nothing was changed."; exit 1; }
mv models/objects_new.engine models/objects.engine
echo "models/objects.engine is in place. wander.py reads it when it starts: look for \"Object model loaded\"."
