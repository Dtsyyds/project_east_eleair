#!/usr/bin/env python3
"""Bounded real-device Color/Depth lifecycle validation; source deploy/env.sh first.

Uses the installed project ROS driver. Never resets USB or starts robot motion.
Stops only its own launch process group; preserves evidence on failure.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from inspection_tools.usb_lifecycle import snapshot, analyze_logs, run_bounded


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')


def evaluate_shutdown(log_text, launch_returncode, forced=False):
    """ros2 launch may return zero after killing its camera child."""
    escalated = any(marker in log_text for marker in (
        "escalating to 'SIGTERM'", "escalating to 'SIGKILL'",
        "sending signal 'SIGTERM'", "sending signal 'SIGKILL'", "process has died"))
    close_completed = 'RealSense lifecycle close complete' in log_text
    destructor_completed = 'RealSense lifecycle destructor complete' in log_text
    return dict(escalated=escalated, close_completed=close_completed,
                destructor_completed=destructor_completed,
                graceful=launch_returncode == 0 and not forced and not escalated
                and close_completed and destructor_completed)


def d405_released(launch_returncode, evidence):
    # The shared USB collector also lists MindVision processes. They do not
    # own the D405 and must not turn its clean shutdown into a false failure.
    owners = [p for p in evidence['matching_processes']
              if 'realsense' in p['cmdline'] or 'rs-enumerate' in p['cmdline']]
    return launch_returncode is not None and not evidence['open_video_fds'] and not owners


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--durations', nargs='+', type=int, default=[60, 1800, 60])
    parser.add_argument('--serial', default='352122271190')
    parser.add_argument('--initial-reset', action='store_true',
                        help='Request one SDK device reset before each launch (explicit recovery trial)')
    args = parser.parse_args()
    if any(n < 30 for n in args.durations):
        parser.error('each observation must be at least 30 seconds')
    root = Path(__file__).resolve().parents[2]
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID='187', ROS_LOCALHOST_ONLY='1',
                      RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    os.environ.pop('FASTRTPS_DEFAULT_PROFILES_FILE', None)
    command = ['ros2', 'launch', 'realsense2_camera', 'rs_launch.py',
               'camera_namespace:=d405', 'camera_name:=camera',
               'serial_no:=_' + args.serial, 'device_type:=D405',
               'enable_color:=true', 'enable_depth:=true',
               'enable_infra1:=false', 'enable_infra2:=false',
               'depth_module.color_profile:=640x480x15',
               'depth_module.depth_profile:=640x480x15',
               'initial_reset:=' + str(args.initial_reset).lower(), 'diagnostics_period:=0.0',
               'config_file:=' + str(root / 'ros2_ws/src/bringup/inspection_bringup/config/d405_startup.yaml')]
    save(args.output / 'plan.json', dict(command=command, durations=args.durations,
         ros_domain_id=187, streams='pair', started_wall_ns=time.time_ns(),
         raw_image_recording=False))
    results = []
    for number, duration in enumerate(args.durations, 1):
        cycle = args.output / f'cycle_{number:02d}'
        cycle.mkdir()
        pre = snapshot('8086', '0b5b', True, 15)
        save(cycle / 'preflight.json', pre)
        if (not pre['usb_present'] or not pre['sdk_enumeration'].get('d405_found')
                or pre['process_evidence']['open_video_fds']):
            results.append(dict(cycle=number, status='PREFLIGHT_BLOCKED'))
            break
        events = []
        def event(name, **values):
            record = dict(event=name, wall_ns=time.time_ns(), monotonic_s=time.monotonic(), **values)
            events.append(record)
            save(cycle / 'events.json', events)
            print(json.dumps(record), flush=True)
        launch_log = (cycle / 'launch.log').open('w')
        proc = subprocess.Popen(command, stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
        event('LAUNCH', pid=proc.pid, duration=duration)
        observer = None
        forced = False
        try:
            deadline = time.monotonic() + 40
            while proc.poll() is None and time.monotonic() < deadline:
                if 'RealSense Node Is Up' in (cycle / 'launch.log').read_text(errors='replace'):
                    break
                time.sleep(.25)
            event('STARTUP_WAIT_ENDED', process_returncode=proc.poll())
            with (cycle / 'observer.log').open('w') as log:
                observer = subprocess.Popen([sys.executable, str(root / 'tools/system/diagnose_d405_stability.py'),
                    '--output', str(cycle / 'observation'), '--seconds', str(duration), '--streams', 'pair'],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                evidence = {}
                for key, cmd in {
                    'parameters': ['ros2', 'param', 'dump', '/d405/camera'],
                    'color_endpoint': ['ros2', 'topic', 'info', '/d405/camera/color/image_raw', '--verbose'],
                    'depth_endpoint': ['ros2', 'topic', 'info', '/d405/camera/depth/image_rect_raw', '--verbose'],
                    'color_info': ['ros2', 'topic', 'echo', '/d405/camera/color/camera_info', '--once', '--qos-reliability', 'best_effort'],
                    'depth_info': ['ros2', 'topic', 'echo', '/d405/camera/depth/camera_info', '--once', '--qos-reliability', 'best_effort'],
                    # Late joiners need reliable transient-local delivery of
                    # this one-shot calibration; CLI defaults to best effort.
                    'extrinsics': ['ros2', 'topic', 'echo', '/d405/camera/extrinsics/depth_to_color', '--once', '--qos-durability', 'transient_local', '--qos-reliability', 'reliable'],
                }.items():
                    evidence[key] = run_bounded(cmd, 8)
                save(cycle / 'interfaces.json', evidence)
                save(cycle / 'running_snapshot.json', snapshot('8086', '0b5b', False, 15))
                observer_rc = observer.wait(timeout=duration + 30)
                event('OBSERVATION_ENDED', returncode=observer_rc)
        finally:
            if observer is not None and observer.poll() is None:
                os.killpg(observer.pid, signal.SIGINT)
                observer.wait(timeout=15)
            if proc.poll() is None:
                event('SIGINT', pgid=proc.pid)
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=45)
                except subprocess.TimeoutExpired:
                    forced = True
                    event('SIGTERM', pgid=proc.pid)
                    os.killpg(proc.pid, signal.SIGTERM)
                    try:
                        proc.wait(timeout=15)
                    except subprocess.TimeoutExpired:
                        event('PROCESS_STILL_ALIVE', pid=proc.pid)
            launch_log.close()
        event('LAUNCH_EXIT', returncode=proc.poll())
        post = snapshot('8086', '0b5b', True, 15)
        save(cycle / 'post_stop.json', post)
        save(cycle / 'driver_events.json', analyze_logs([cycle / 'launch.log']))
        summary_file = cycle / 'observation/summary.json'
        obs = json.loads(summary_file.read_text()) if summary_file.exists() else {}
        shutdown = evaluate_shutdown((cycle / 'launch.log').read_text(errors='replace'), proc.poll(), forced)
        released = d405_released(proc.poll(), post['process_evidence'])
        item = dict(cycle=number, requested_seconds=duration, observation_passed=obs.get('passed', False),
                    stop_reason=obs.get('stop_reason', 'observer_failed'), released=released,
                    shutdown=shutdown, graceful=shutdown['graceful'], usb_present=post['usb_present'],
                    sdk_found=post['sdk_enumeration'].get('d405_found', False))
        results.append(item)
        save(args.output / 'results.json', results)
        event('CYCLE_RESULT', **item)
        if not released or not item['usb_present'] or not item['sdk_found']:
            break
    save(args.output / 'results.json', results)
    return 0 if len(results) == len(args.durations) and all(
        r.get('observation_passed') and r.get('released') and r.get('graceful')
        and r.get('usb_present') and r.get('sdk_found') for r in results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
