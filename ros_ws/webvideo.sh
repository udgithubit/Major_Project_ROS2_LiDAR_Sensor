#!/bin/bash
cd "$(dirname "$0")"
source install/setup.bash
ros2 run web_video_server web_video_server
