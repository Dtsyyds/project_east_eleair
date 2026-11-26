"""Do not accept ros2 launch's zero status as evidence of a clean device stop."""
from tools.system.validate_d405_delivery import evaluate_shutdown, d405_released


def test_launch_zero_after_killing_child_is_not_graceful():
    result = evaluate_shutdown("Close Sensor.\nfailed to terminate, escalating to 'SIGKILL'\n"
                               "process has died [exit code -9]", 0)
    assert result['escalated']
    assert not result['graceful']
    assert not result['close_completed']


def test_completed_destructor_and_successful_exit_are_both_required():
    complete = 'RealSense lifecycle close complete\nRealSense lifecycle destructor complete'
    assert evaluate_shutdown(complete, 0)['graceful']
    assert not evaluate_shutdown(complete, 1)['graceful']
    assert not evaluate_shutdown(complete, 0, forced=True)['graceful']
    assert not evaluate_shutdown('RealSense lifecycle close complete', 0)['graceful']


def test_other_camera_does_not_fail_d405_release_check():
    evidence = {'matching_processes': [{'cmdline': '/usr/bin/python3 mindvision_camera_node'}],
                'open_video_fds': []}
    assert d405_released(0, evidence)
    assert not d405_released(None, evidence)
    evidence['matching_processes'].append({'cmdline': '/opt/realsense2_camera_node'})
    assert not d405_released(0, evidence)
    evidence['matching_processes'] = []
    evidence['open_video_fds'] = [{'pid': 1, 'target': '/dev/video0'}]
    assert not d405_released(0, evidence)
