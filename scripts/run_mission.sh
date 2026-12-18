#!/bin/bash
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT" || exit 1
mkdir -p logs

source /opt/ros/humble/setup.bash
source "$HOME/ardu_ws/install/setup.bash"
source "$ROOT/install/setup.bash"

OVERRIDES=()
for argument in "$@"; do
    OVERRIDES+=(-p "$argument")
done

ros2 run fpv_course mission --ros-args -r __node:=mission \
    --params-file src/fpv_course/config/mission.yaml "${OVERRIDES[@]}" \
    2>&1 | tee "logs/mission_$(date +%Y%m%d_%H%M%S).log"
