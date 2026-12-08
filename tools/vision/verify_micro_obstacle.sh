#!/usr/bin/env bash
# RDK offline verification. Only the replayed ROS nodes and test receivers run.
set -eo pipefail
cd "$(dirname "$0")/../.."
export PYTHONDONTWRITEBYTECODE=1
source deploy/env.sh s100p
export CHASSIS_WS="${CHASSIS_WS:-/media/mcap_data/robot_chassis_ros2ctrl}"
source "$CHASSIS_WS/install/local_setup.bash"
export ROS_DOMAIN_ID=188 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p .runtime/s100p/validation
evidence=$(mktemp -d "$PWD/.runtime/s100p/validation/micro_obstacle_XXXXXXXX")
export ROS_LOG_DIR="$evidence/ros_logs" XDG_CONFIG_HOME="$evidence/xdg"
echo "Evidence directory: $evidence"
tracking_tests="$CHASSIS_WS/src/duct_robot_tracking/test/test_tracking_node.py"
python3 -m pytest -p no:cacheprovider -q -s --basetemp="$evidence/pytest" \
    tests/operations/test_micro_obstacle.py tests/operations/test_micro_obstacle_ros.py \
    tests/operations/test_robot_session.py::test_default_session_enables_sensor_streams_and_keeps_candidate_tracking \
    "$tracking_tests::test_inhibit_clear_never_automatically_resumes" \
    "$tracking_tests::test_dry_run_enable_errors_and_explicit_restart" \
    "$tracking_tests::test_real_output_short_loss_stops_then_resumes_but_operator_stop_latches" \
    "$tracking_tests::test_short_takeover_return_counter_also_cancels_tracking" \
    "$tracking_tests::test_manual_publisher_can_use_idle_tracker_topic_and_must_release_before_enable" \
    |& tee "$evidence/verification.log"
