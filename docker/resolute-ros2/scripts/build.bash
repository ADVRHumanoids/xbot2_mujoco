#!/bin/bash
set -e

# chown to user (needed after mounting volumes)
sudo chown -R user:user ~/test_ws

# pip deps
source env/bin/activate

# make forest https
export HHCM_FOREST_CLONE_DEFAULT_PROTO=https

# create ws and source it
mkdir -p ~/test_ws && cd ~/test_ws
forest init

# setup env
source /opt/ros/lyrical/setup.bash
source /opt/xbot/setup.sh
# TODO: remove once fixed upstream (setup.sh misses the python3.14 path)
export PYTHONPATH=/opt/xbot/lib/python3.14/site-packages:$PYTHONPATH
source setup.bash

# add recipes
forest add-recipes git@github.com:advrhumanoids/multidof_recipes.git -t ros2

# build
export PYTHONUNBUFFERED=1
forest grow xbot2_mujoco --verbose --clone-depth 1 -j ${FOREST_JOBS:-1}

# build tests
cd build/xbot2_mujoco
make -j ${FOREST_JOBS:-1}
