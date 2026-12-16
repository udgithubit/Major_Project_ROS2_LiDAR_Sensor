#!/bin/bash
# Run from ros_ws/ after building. Starts Gazebo Harmonic with the robot in the obstacle world.
#   ./launch.sh                      obstacle world (64 racks)
#   ./launch.sh obstacle2.world      smaller world (4 racks)
#   ./launch.sh obstacle.world headless:=true   no Gazebo window
cd "$(dirname "$0")"
source install/setup.bash
WORLD="${1:-obstacle.world}"
shift
ros2 launch my_bot launch_sim.launch.py world:="$(ros2 pkg prefix my_bot)/share/my_bot/worlds/$WORLD" "$@"
