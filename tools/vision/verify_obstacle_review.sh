#!/usr/bin/env bash
# Only localhost DDS, fixture depth and the existing chassis test receivers.
set -eo pipefail
cd "$(dirname "$0")/../.."
bash tools/vision/verify_micro_obstacle.sh
export PYTHONDONTWRITEBYTECODE=1
source deploy/env.sh s100p
export CHASSIS_WS="${CHASSIS_WS:-/media/mcap_data/robot_chassis_ros2ctrl}"
source "$CHASSIS_WS/install/local_setup.bash"
export ROS_DOMAIN_ID=188 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p .runtime/s100p/validation
evidence=$(mktemp -d "$PWD/.runtime/s100p/validation/obstacle_review_XXXXXXXX")
export ROS_LOG_DIR="$evidence/ros_logs" XDG_CONFIG_HOME="$evidence/xdg"
echo "Review evidence: $evidence"
python3 -m pytest -p no:cacheprovider -q -s --basetemp="$evidence/pytest" \
    tests/operations/test_obstacle_review_ros.py \
    "$CHASSIS_WS/src/duct_robot_web_bridge/test/test_bridge_ros_ws.py::test_tracking_service_through_websocket_and_disconnect_stop" \
    "$CHASSIS_WS/src/duct_robot_web_bridge/test/test_bridge_ros_ws.py::test_normal_remote_return_releases_lease_but_preserves_rejection_locks" \
    |& tee "$evidence/verification.log"
