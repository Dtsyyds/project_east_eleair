"""Localhost DDS replay through the selected production D405 entry and installed tracker."""
import contextlib
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from unittest.mock import patch

import numpy as np
import pytest

from inspection_runtime.paths import project_root
from test_micro_obstacle import CAL, CONFIG, FIXTURE, plate

ROOT = project_root()
CHASSIS = Path(os.getenv('CHASSIS_WS', '/media/mcap_data/robot_chassis_ros2ctrl'))
REAL_BAG = Path('/media/mcap_data/runs/WS-20261105_222024-9a5155bf/bag/bag_0.mcap')
isolated = pytest.mark.skipif(os.getenv('ROS_DOMAIN_ID') != '188' or os.getenv('ROS_LOCALHOST_ONLY') != '1',
                              reason='requires localhost-only ROS domain 188')


def from_path(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@contextlib.contextmanager
def vision_process(directory, session, guard, scale=.001):
    from inspection_runtime.paths import load_system_config
    from inspection_runtime.vision import runtime_command
    from tools import robot_session
    args = robot_session.arguments(['--micro-obstacle-config', str(FIXTURE)] if guard else [])
    runtime = directory / (session + '.json')
    runtime.write_text(robot_session.camera_config(args))
    with patch.dict(os.environ, INSPECTION_SYSTEM_CONFIG=str(runtime)):
        cfg, cmd = runtime_command(load_system_config())
    if guard:
        cmd.append('--fixture-geometry')
    if scale is not None:
        cmd.extend(['--depth-scale-m', str(scale)])
    cmd += ['--config', str(cfg), '--stream', 'color',
            '--runtime-mode', 'candidate', '--session-id', session]
    with (directory / (session + '.log')).open('w') as stream:
        proc = subprocess.Popen(cmd, stdout=stream, stderr=subprocess.STDOUT)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(15)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    proc.wait(5)


@contextlib.contextmanager
def planned_shadow_tracker(directory):
    from tools import robot_session
    args = robot_session.arguments(['--micro-obstacle-config', str(FIXTURE)])
    plan = dict(robot_session.launch_plan(args, directory/'bridge.json'))
    assert 'start_tracking:=false' in plan['robot']
    cmd = plan['guarded_tracker'].copy()
    cmd.insert(cmd.index('--ros-args'), '--fixture-geometry')
    cmd += ['-p','command_topic:=/tracking_test/output','-p','preview_topic:=/tracking_test/preview']
    assert 'dry_run:=true' in cmd
    with (directory/'planned_tracker.log').open('w') as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(10)


def synthetic_messages(case, stamp):
    from sensor_msgs.msg import Image, CameraInfo
    depth = Image(width=CAL.width, height=CAL.height, encoding='16UC1', step=CAL.width*2)
    depth.header.frame_id = CAL.frame_id
    depth.header.stamp.sec, depth.header.stamp.nanosec = divmod(stamp, 10**9)
    depth.data = plate(case).astype('<u2').tobytes()
    info = CameraInfo(width=CAL.width, height=CAL.height, distortion_model='none')
    info.header = depth.header
    k = np.array(CAL.k).reshape(3,3)
    info.k = CAL.k
    info.r = np.eye(3).ravel().tolist()
    info.p = np.column_stack((k,np.zeros(3))).ravel().tolist()
    return depth, info


@isolated
def test_guarded_depth_to_motion_receiver(tmp_path, monkeypatch):
    import rclpy
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Bool, String
    from d405_seam_tracking.micro_obstacle import DEPTH_TOPIC, OBS_TOPIC
    from tools.vision.run_guarded_tracker import GuardedTracker

    # Reuse the chassis project's real actuator-topic subscriber and healthy feedback fixture.
    # Weld errors for this control test are provided by that same fixture.
    harness = from_path('chassis_harness', CHASSIS/'src/duct_robot_tracking/test/test_tracking_node.py')
    monkeypatch.setenv('XDG_CONFIG_HOME', str(tmp_path))
    rclpy.init(args=[])
    h = None
    rows = []
    session = 'micro-shadow-' + str(time.time_ns())
    try:
        with patch.object(harness, 'WeldTracker', lambda **kw: GuardedTracker(CONFIG, fixture=True, **kw)):
            h = harness.Harness(False)
        assert h.tracker.command_topic == '/tracking_test/output'
        depth_pub = h.client.create_publisher(Image, DEPTH_TOPIC, 10)
        info_pub = h.client.create_publisher(CameraInfo, '/d405/camera/depth/camera_info', 10)
        seen = []
        h.client.create_subscription(String, OBS_TOPIC, lambda m: seen.append(json.loads(m.data)), 20)
        with vision_process(tmp_path, session, True) as proc:
            h.wait(lambda: proc.poll() is not None or depth_pub.get_subscription_count() and
                   info_pub.get_subscription_count() and h.tracker.count_publishers(OBS_TOPIC), timeout=60)
            assert proc.poll() is None, (tmp_path/(session+'.log')).read_text()
            assert not h.set_enabled().success

            def send(name, case, stamp=None, calibration=True):
                stamp = time.time_ns() if stamp is None else stamp
                depth, info = synthetic_messages(case, stamp)
                start = len(seen)
                raw = serialize_message(depth)
                raw_path = tmp_path / (name+'.cdr')
                raw_path.write_bytes(raw)
                if calibration:
                    (tmp_path / (name+'_info.cdr')).write_bytes(serialize_message(info))
                    info_pub.publish(info)
                depth_pub.publish(depth)
                h.wait(lambda: len(seen) > start and seen[-1]['source']['stamp_ns'] == str(stamp), refresh=True)
                obs = seen[-1]
                if obs['reason'] != 'duplicate_or_late_depth':
                    h.wait(lambda: h.tracker.high_water >= stamp, refresh=True)
                h.wait(lambda: h.statuses and h.statuses[-1].enabled == h.tracker.core.enabled and
                       h.statuses[-1].reason == h.tracker.core.reason, refresh=True)
                if not h.tracker.core.enabled and h.commands:
                    h.wait(lambda: h.commands[-1].twist.linear.x == h.commands[-1].twist.angular.z == 0,
                           refresh=True)
                candidates = obs['candidates']
                row = dict(case=name, observation=obs['state'], reason=obs['reason'],
                    height_mm=candidates[0]['height_mm'] if candidates else None,
                    plate_height_mm=candidates[0]['plate_height_mm'] if candidates else None,
                    requested=obs['stop_requested'], enabled=h.statuses[-1].enabled,
                    arbitration=h.statuses[-1].reason, gate=h.tracker.safety_reason(time.monotonic()),
                    events=h.tracker.events, trigger=h.tracker.active_trigger, source=obs['source'],
                    config_sha256=obs['config_sha256'], valid_ratio=obs['valid_depth_ratio'],
                    candidates=candidates, observation_record=obs,
                    linear_mps=h.commands[-1].twist.linear.x if h.commands else None,
                    angular_radps=h.commands[-1].twist.angular.z if h.commands else None, raw=str(raw_path), cdr_sha256=hashlib.sha256(raw).hexdigest())
                rows.append(row)
                (tmp_path/'results.json').write_text(json.dumps(rows, indent=2))
                print('MICRO_RESULT', name, row['height_mm'], row['observation'], row['reason'],
                      row['requested'], row['enabled'], row['arbitration'], row['events'])
                return row

            def arm():
                send('clear_for_arm_'+str(len(rows)), 'flat')
                assert h.set_enabled().success
                h.wait(lambda: h.commands and h.commands[-1].twist.linear.x > 0, refresh=True)

            arm()
            for case in ('flat','seam','lap','outside','far','subpixel'):
                row = send(case, case)
                assert row['enabled'] and not row['requested']
                assert row['observation'] == ('obstacle' if case == 'far' else 'clear')
            for case, truth in [('h1',1),('h2',2),('h3',3),('on_seam',2)]:
                if not h.tracker.core.enabled:
                    arm()
                row = send(case,case)
                assert row['height_mm'] == pytest.approx(truth, abs=.05)
                assert row['requested'] and not row['enabled'] and row['arbitration'] == 'micro_obstacle'
                assert row['trigger'] == row['source']
                h.wait(lambda: h.commands[-1].twist.linear.x == h.commands[-1].twist.angular.z == 0,
                       refresh=True)
                if case == 'h1':
                    stamp = int(row['source']['stamp_ns'])
                    for name, scenario, ns in [('duplicate','h1',stamp),('late_clear','flat',stamp-1),
                                               ('missing_after_stop','missing',None)]:
                        held = send(name,scenario,ns)
                        assert held['events'] == row['events'] and held['trigger'] == row['source']
                        assert not held['enabled'] and not h.set_enabled().success
                    again = send('fresh_same_obstacle','h1')
                    assert again['events'] == row['events'] and again['trigger'] == row['source']
                    h.wait(lambda: time.time_ns()-int(again['source']['stamp_ns']) > 750_000_000,
                           refresh=True)
                    expired = send('expired_after_stop','flat',int(again['source']['stamp_ns'])+1)
                    assert expired['observation'] == 'unknown' and expired['trigger'] == row['source']
                    h.inhibit.publish(Bool(data=True))
                    h.wait(lambda: h.tracker.inhibited, refresh=True)
                    h.inhibit.publish(Bool(data=False))
                    h.wait(lambda: not h.tracker.inhibited, refresh=True)
                    assert not h.set_enabled().success
                    h.owner = 1
                    h.wait(lambda: h.tracker.authority.chassis_owner == 1, refresh=True)
                    assert h.tracker.safety_reason(time.monotonic()) == 'remote_control_active'
                    h.owner = 2
                    h.return_count += 1
                    h.wait(lambda: h.tracker.authority.chassis_owner == 2, refresh=True)
                    assert not h.set_enabled().success
                    clear = send('fresh_clear_after_stop','flat')
                    assert not clear['enabled'] and clear['trigger'] is None

            for case in ('hole','missing','tiny','broad','transverse_step','missing_info'):
                arm()
                row = send(case,case,calibration=case != 'missing_info')
                assert row['observation'] == 'unknown' and not row['requested']
                assert not row['enabled'] and row['arbitration'] == 'micro_observation_unknown'
            arm()
            # Time advances while fresh weld/driver input continues. Depth alone expires.
            h.wait(lambda: not h.tracker.core.enabled, timeout=2, refresh=True)
            row = send('expired','flat',h.tracker.high_water+1)
            assert row['observation'] == 'unknown' and not row['enabled'] and not row['requested']
            arm()
            biased = send('biased_patch','biased_patch')
            assert biased['requested'] and not biased['enabled']
            assert h.tracker.events == 5
        with vision_process(tmp_path, session+'-no-scale', True, scale=None) as missing_scale_process:
            h.wait(lambda: missing_scale_process.poll() is not None or depth_pub.get_subscription_count() and
                   info_pub.get_subscription_count(),timeout=60)
            assert missing_scale_process.poll() is None
            missing_scale = send('missing_scale','flat')
            assert missing_scale['reason'] == 'missing_depth_scale' and not missing_scale['enabled']
            assert missing_scale['trigger'] == biased['source']
        print('MICRO_TRACE', tmp_path/'results.json')
    finally:
        if h:
            h.close()
        rclpy.shutdown()


def read_bag_inputs(path, limit=12):
    import rosbag2_py as bag
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image, CameraInfo
    prefix = '/d405/camera/'
    topics = {prefix+'depth/image_rect_raw':Image, prefix+'depth/camera_info':CameraInfo,
              prefix+'color/image_raw':Image}
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path),storage_id='mcap'),bag.ConverterOptions('',''))
    reader.set_filter(bag.StorageFilter(topics=list(topics)))
    from d405_seam_tracking.dataset import stamp_ns
    infos, depths, color = {}, {}, None
    while reader.has_next() and (len(infos.keys() & depths.keys()) < limit or color is None):
        topic, raw, _ = reader.read_next()
        msg = deserialize_message(raw, topics[topic])
        if topic.endswith('camera_info'):
            infos[stamp_ns(msg)] = msg
        elif topic.endswith('image_rect_raw'):
            depths[stamp_ns(msg)] = msg
        elif color is None:
            color = msg
    return [(depths[k],infos[k]) for k in sorted(infos.keys() & depths.keys())[:limit]], color


@pytest.mark.skipif(not REAL_BAG.is_file(), reason='recorded D405 bag unavailable')
def test_unlabelled_recording():
    from d405_seam_tracking.dataset import image_array, stamp_ns
    from d405_seam_tracking.micro_obstacle import DEPTH_TOPIC, DepthObserver
    import yaml
    pairs, _ = read_bag_inputs(REAL_BAG)
    assert len(pairs) == 12
    frames = np.stack([image_array(d) for d, _ in pairs])
    valid = frames > 0
    delta = np.abs(np.diff(frames.astype(int),axis=0))[valid[1:] & valid[:-1]]
    detector = DepthObserver(yaml.safe_load((ROOT/'config/d405/micro_obstacle.yaml').read_text()))
    for d, info in pairs:
        stamp = stamp_ns(d)
        out = detector.record(str(REAL_BAG),DEPTH_TOPIC,d.header.frame_id,stamp)
        assert detector.observe(out,image_array(d),.001,None,stamp)['reason']=='probe_geometry_not_accepted'
    print('MICRO_BAG', REAL_BAG, 'pairs', len(pairs), 'first_stamp', stamp_ns(pairs[0][0]),
          'raw_valid_ratio_range', valid.mean(axis=(1,2)).min(), valid.mean(axis=(1,2)).max(),
          'frame_delta_p50_p95_mm', np.percentile(delta,[50,95]).tolist())


@isolated
@pytest.mark.skipif(not REAL_BAG.is_file(), reason='recorded RGB input unavailable')
def test_model_output_identical_with_guard_on_off(tmp_path):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from duct_robot_msgs.msg import WeldTrackingError
    from d405_seam_tracking.micro_obstacle import DEPTH_TOPIC, OBS_TOPIC
    from sensor_msgs.msg import CameraInfo
    _, color = read_bag_inputs(REAL_BAG,1)
    assert color is not None
    from d405_seam_tracking.dataset import read_sample
    captured = Path('/media/mcap_data/vision_experiments/VISION-20261127_111940-de67450e/samples/'
                    'event_00000001_1795749585768698975/raw.npz')
    images = [color]
    if captured.is_file():
        frame = read_sample(captured.parent, json.loads((captured.parent/'metadata.json').read_text())['sample'])
        rgb = Image(width=frame.image.shape[1], height=frame.image.shape[0], encoding='rgb8',
                    step=frame.image.shape[1]*3, data=frame.image.tobytes())
        rgb.header.frame_id = frame.source['image_frame_id']
        rgb.header.stamp.sec, rgb.header.stamp.nanosec = divmod(frame.image_stamp_ns, 10**9)
        images.append(rgb)
    outputs = []
    for guard in (False, True):
        rclpy.init(args=[])
        n = Node('obstacle_model_regression')
        try:
            pub = n.create_publisher(Image, '/d405/camera/color/image_raw', 1)
            dp = n.create_publisher(Image,DEPTH_TOPIC,1)
            ip = n.create_publisher(CameraInfo,'/d405/camera/depth/camera_info',1)
            diagnostics, errors, observations = [], [], []
            n.create_subscription(String,'/vision/d405_seam/diagnostics',
                lambda m:diagnostics.append(json.loads(m.data)),10)
            from rclpy.qos import qos_profile_sensor_data
            n.create_subscription(WeldTrackingError,'/weld_tracking/error',errors.append,qos_profile_sensor_data)
            n.create_subscription(String,OBS_TOPIC,lambda m:observations.append(json.loads(m.data)),10)
            def wait(condition, timeout=45):
                end = time.monotonic()+timeout
                while time.monotonic()<end:
                    rclpy.spin_once(n,timeout_sec=.05)
                    if condition():
                        return
                raise AssertionError('model replay timeout')
            from geometry_msgs.msg import TwistStamped
            from std_srvs.srv import SetBool
            gates, previews = [], []
            n.create_subscription(String,OBS_TOPIC+'/arbitration',lambda m:gates.append(json.loads(m.data)),10)
            n.create_subscription(TwistStamped,'/tracking_test/preview',previews.append,10)
            enable = n.create_client(SetBool,'/weld_tracking/set_enabled')
            tracker = planned_shadow_tracker(tmp_path) if guard else contextlib.nullcontext()
            with tracker, vision_process(tmp_path,'model-'+str(guard),guard):
                if guard:
                    wait(lambda: gates and enable.service_is_ready())
                wait(lambda: diagnostics and pub.get_subscription_count() and dp.get_subscription_count())
                assert diagnostics[-1]['micro_obstacle']['enabled'] is guard
                depth,info = synthetic_messages('h2',time.time_ns())
                ip.publish(info)
                dp.publish(depth)
                values = []
                for msg in images:
                    pub.publish(msg)
                    wait(lambda: errors and errors[-1].header.stamp == msg.header.stamp and
                         (not guard or observations), timeout=10)
                    e = errors[-1]
                    values.append((e.valid,e.confidence,e.lateral_error_norm,e.heading_error_rad,
                                   e.header.stamp.sec,e.header.stamp.nanosec,diagnostics[-1]['model_sha256']))
                outputs.append(values)
                if guard:
                    assert observations[-1]['stop_requested']
                    if captured.is_file():
                        # Current model's recorded positive frame drives the stock tracker.
                        depth, info = synthetic_messages('flat',time.time_ns())
                        ip.publish(info)
                        dp.publish(depth)
                        wait(lambda: gates[-1]['gate_reason'] == '',timeout=2)
                        future = enable.call_async(SetBool.Request(data=True))
                        wait(future.done,timeout=2)
                        assert future.result().success, future.result().message
                        wait(lambda: previews and previews[-1].twist.linear.x > 0,timeout=2)
                        depth, info = synthetic_messages('h2',time.time_ns())
                        ip.publish(info)
                        dp.publish(depth)
                        wait(lambda: gates[-1]['arbitration_reason']=='micro_obstacle' and
                             not gates[-1]['tracking_enabled'] and previews[-1].twist.linear.x == 0,timeout=2)
                        trigger = gates[-1]['active_stop_frame']
                        wait(lambda: (diagnostics[-1]['micro_obstacle'].get('arbitration') or
                                     {}).get('last_stop_frame') == trigger,timeout=3)
                        assert diagnostics[-1]['micro_obstacle']['arbitration_fresh']
                        print('MICRO_PLANNED_TRACKER', json.dumps(gates[-1]))
                else:
                    assert not observations
        finally:
            n.destroy_node()
            rclpy.shutdown()
    assert outputs[0] == outputs[1]
    if captured.is_file():
        assert any(item[0] for item in outputs[0])
    print('MICRO_MODEL',outputs)
