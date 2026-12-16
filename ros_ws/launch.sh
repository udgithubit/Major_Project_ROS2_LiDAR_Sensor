#!/bin/bash
# Run from ros_ws/ after building. Starts Gazebo with the robot in the obstacle world.
# Pick another world with: ./launch.sh obstacle2.world
cd "$(dirname "$0")"
source install/setup.bash
WORLD="${1:-obstacle.world}"
ros2 launch my_bot launch_sim.launch.py world:="$(ros2 pkg prefix my_bot)/share/my_bot/worlds/$WORLD"
