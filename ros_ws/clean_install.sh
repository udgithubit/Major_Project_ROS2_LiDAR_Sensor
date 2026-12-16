#!/bin/bash
cd "$(dirname "$0")"
rm -rf build install log
colcon build --symlink-install
source install/setup.bash
