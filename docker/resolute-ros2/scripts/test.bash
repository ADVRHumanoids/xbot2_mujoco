#!/bin/bash
set -e

# setup env
source env/bin/activate
source /opt/ros/lyrical/setup.bash
source /opt/xbot/setup.sh
# TODO: remove once fixed upstream (setup.sh misses the python3.14 path)
export PYTHONPATH=/opt/xbot/lib/python3.14/site-packages:$PYTHONPATH
source ~/test_ws/setup.bash 

# run tests
cd ~/test_ws/build/xbot2_mujoco
ctest --output-on-failure