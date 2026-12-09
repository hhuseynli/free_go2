#!/bin/bash
# Jetson-da (internetsiz) Go2 Brain asılılıqlarını quraşdırır. Hamısı yalnız istifadəçi üçün (--user), sudo lazım deyil.
#   1) typing_extensions   - cyclonedds üçün
#   2) cyclonedds 0.10.2   - Python DDS; Jetson-dakı hazır cyclonedds 0.10.2 C kitabxanasına qarşı qurulur
#   3) unitree_sdk2py      - Unitree rəsmi Python SDK (redaktə edilə bilən rejimdə)
set -e
cd ~/free_go2/deps
export CYCLONEDDS_HOME=$HOME/cyclonedds_ws/install/cyclonedds
pip3 install --user --no-index --no-deps typing_extensions-4.12.2-py3-none-any.whl
pip3 install --user --no-index --no-deps --no-build-isolation cyclonedds-0.10.2.tar.gz
pip3 install --user --no-index --no-deps -e unitree_sdk2_python
python3 -c "import cyclonedds, unitree_sdk2py; print('OK: cyclonedds + unitree_sdk2py')"
