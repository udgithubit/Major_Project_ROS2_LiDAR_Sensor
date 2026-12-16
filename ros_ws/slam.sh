#!/bin/bash
# Run from ros_ws/ after building, while ./launch.sh is running.
# Builds a map live with slam_toolbox (mapping mode). Drive the robot around, then save the map:
#   ros2 run nav2_map_server map_saver_cli -f src/my_bot/map/my_map
cd "$(dirname "$0")"
source install/setup.bash
PKG_SHARE="$(ros2 pkg prefix my_bot)/share/my_bot"
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:="$PKG_SHARE/config/mapper_params_mapping.yaml" \
  use_sim_time:=true
