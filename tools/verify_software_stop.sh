#!/usr/bin/env bash
# Isolated workspace, PTY-only UART and fixture DDS. No hardware launch.
set -eo pipefail
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=188
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset DUCT_HOST_MOTION_STOP
bash tools/vision/verify_obstacle_review.sh
source deploy/env.sh s100p
export CHASSIS_WS="${CHASSIS_WS:-/media/mcap_data/robot_chassis_ros2ctrl}"
source "$CHASSIS_WS/install/local_setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=188
root="$PWD"
evidence=$(mktemp -d "$root/.runtime/s100p/validation/software_stop_XXXXXXXX")
export STOP_TEST_BUILD=$(mktemp -d /tmp/rdk24-overlay-XXXXXXXX)
export ROS_LOG_DIR="$evidence/ros_logs" XDG_CONFIG_HOME="$evidence/xdg"
echo "Software stop evidence: $evidence"
(
  cd "$STOP_TEST_BUILD"
  CMAKE_BUILD_PARALLEL_LEVEL=3 colcon --log-base log build --base-paths \
    "$CHASSIS_WS/src/duct_robot_msgs" "$CHASSIS_WS/src/duct_stm32_driver_node" \
    "$CHASSIS_WS/src/duct_robot_web_bridge" --cmake-args -DBUILD_TESTING=OFF
) |& tee "$evidence/build.log"
source "$STOP_TEST_BUILD/install/local_setup.bash"
export DUCT_DRIVER_EXECUTABLE="$STOP_TEST_BUILD/install/duct_stm32_driver_node/lib/duct_stm32_driver_node/duct_stm32_driver_node"
python3 -m pytest -p no:cacheprovider -q -s --basetemp="$evidence/pytest" \
  tests/operations/test_software_stop_ros.py tests/operations/test_robot_gateway.py \
  "$CHASSIS_WS/src/duct_robot_web_bridge/test/test_bridge_core.py" \
  "$CHASSIS_WS/src/duct_robot_web_bridge/test/test_bridge_ros_ws.py" \
  "$CHASSIS_WS/src/duct_stm32_driver_node/test/test_driver_node_pty.py" \
  |& tee "$evidence/verification.log"
