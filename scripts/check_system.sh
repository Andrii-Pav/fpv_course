#!/bin/bash
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$HOME/ardu_ws/install/setup.bash"
source "$ROOT/install/setup.bash"

FAILED=0
report() {
    if [ "$2" = "0" ]; then echo "[ OK ] $1"; else echo "[FAIL] $1"; FAILED=1; fi
}

TOPICS="$(ros2 topic list 2>/dev/null)"
for topic in /scan /map /odometry /tf /clock /ap/v1/status /ap/v1/pose/filtered /ap/v1/cmd_vel; do
    grep -qx "$topic" <<< "$TOPICS"; report "тема $topic" $?
done

SERVICES="$(ros2 service list 2>/dev/null)"
for service in /ap/v1/prearm_check /ap/v1/mode_switch /ap/v1/arm_motors /ap/v1/experimental/takeoff; do
    grep -qx "$service" <<< "$SERVICES"; report "сервіс $service" $?
done

TF="$(timeout 6 ros2 run tf2_ros tf2_echo map base_link 2>&1)"
grep -q "Translation" <<< "$TF"; report "TF map -> base_link" $?

PREARM="$(ros2 service call /ap/v1/prearm_check std_srvs/srv/Trigger 2>&1)"
grep -q "success=True" <<< "$PREARM"; report "ArduPilot pre-arm" $?

[ $FAILED = 0 ] && echo "Система готова до місії" || echo "Є проблеми — див. [FAIL]"
exit $FAILED
