#!/bin/bash
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$HOME/ardu_ws/install/setup.bash"
source "$ROOT/install/setup.bash"

if [ $# -ge 2 ]; then
    ros2 run fpv_course obstacle --ros-args -p x:="$1" -p y:="$2" -p name:="${3:-static_obstacle}"
else
    ros2 run fpv_course obstacle --ros-args -p name:="dynamic_obstacle" -p use_sim_time:=true
fi
