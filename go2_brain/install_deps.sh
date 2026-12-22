#!/bin/bash
# Installs the Go2 Brain dependencies on the Jetson (without internet). All for the user only (--user), no sudo needed.
#   1) typing_extensions   - for cyclonedds
#   2) cyclonedds 0.10.2   - Python DDS; built against the cyclonedds 0.10.2 C library already on the Jetson
#   3) unitree_sdk2py      - official Unitree Python SDK (in editable mode)
set -e
cd ~/free_go2/deps
export CYCLONEDDS_HOME=$HOME/cyclonedds_ws/install/cyclonedds
pip3 install --user --no-index --no-deps typing_extensions-4.12.2-py3-none-any.whl
pip3 install --user --no-index --no-deps --no-build-isolation cyclonedds-0.10.2.tar.gz
pip3 install --user --no-index --no-deps -e unitree_sdk2_python
python3 -c "import cyclonedds, unitree_sdk2py; print('OK: cyclonedds + unitree_sdk2py')"
