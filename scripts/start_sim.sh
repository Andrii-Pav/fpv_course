#!/bin/bash

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
LOGS="$ROOT/logs"
CONFIG="$ROOT/src/fpv_course/config"
mkdir -p "$LOGS"

source /opt/ros/humble/setup.bash
source "$HOME/ardu_ws/install/setup.bash"
source "$ROOT/install/setup.bash"

"$ROOT/scripts/stop_sim.sh" > /dev/null

echo "[1/4] Gazebo (сервер) + ArduPilot SITL + ROS 2 міст"
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch ardupilot_gz_bringup iris_maze.launch.py \
    lidar_dim:=2 use_gz_sim_gui:=false rviz:=false > "$LOGS/sim.log" 2>&1 &

echo "      очікування даних лідара /scan ..."
until ros2 topic list 2>/dev/null | grep -x "/scan" > /dev/null; do sleep 2; done

echo "[2/4] Cartographer SLAM"
ros2 run cartographer_ros cartographer_node \
    -configuration_directory "$CONFIG" -configuration_basename cartographer.lua \
    --ros-args -p use_sim_time:=true -r odom:=/odometry > "$LOGS/slam.log" 2>&1 &
ros2 run cartographer_ros cartographer_occupancy_grid_node -resolution 0.1 \
    --ros-args -p use_sim_time:=true > "$LOGS/map.log" 2>&1 &

echo "[3/4] Вікно Gazebo"
gz sim -g --render-engine-gui ogre > "$LOGS/gz_gui.log" 2>&1 &

echo "[4/4] RViz"
rviz2 -d "$CONFIG/mission.rviz" --ros-args -p use_sim_time:=true > "$LOGS/rviz.log" 2>&1 &

echo "Перевірка готовності: карта /map і pre-arm ArduPilot ..."
until ros2 topic list 2>/dev/null | grep -x "/map" > /dev/null; do sleep 2; done
until ros2 service call /ap/v1/prearm_check std_srvs/srv/Trigger 2>/dev/null \
        | grep "success=True" > /dev/null; do
    sleep 3
done

echo "Готово до місії. Логи: $LOGS. Зупинка: scripts/stop_sim.sh"
