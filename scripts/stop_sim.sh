#!/bin/bash
for process in "ros2 launch" "gz sim" arducopter micro_ros_agent mavproxy \
               parameter_bridge robot_state_publisher cartographer rviz2; do
    pkill -9 -f "$process" 2>/dev/null
done
echo "Процеси симуляції зупинено"
