"""Real ROS/MCAP: optional sensors, total outage and publisher recreation.

Small synthetic images in isolated domain 187; never opens hardware devices.
"""
import json
import os
import threading
import time

import pytest
import yaml

from inspection_runtime.paths import project_root
from test_operations import request


@pytest.mark.skipif(os.environ.get('ROS_DOMAIN_ID') != '187' or os.environ.get('ROS_LOCALHOST_ONLY') != '1',
                    reason='explicit isolated ROS domain 187 required')
def test_same_mcap_recorder_survives_all_sources_lost_and_recreated(tmp_path):
    import rclpy
    import rosbag2_py
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    from eddy_driver.msg import EddyChannelMean
    from inspection_operations.operations_node import OperationsNode

    root = project_root()
    config = yaml.safe_load((root / 'config/communication/system.yaml').read_text())
    topics = ['/camera/front/image_raw', '/camera/fisheye/image_raw', '/d405/camera/infra1/image_rect_raw', '/eddy/channel_mean']
    config.update(data_root=str(tmp_path), minimum_free_bytes=1, record_topics=topics, required_topics=topics[:2] + topics[3:])
    config['hardware'].update(start_mindvision=False, start_d405=False)
    rclpy.init()
    fixture = Node('collection_outage_fixture')
    node = OperationsNode(config)
    assert topics[2] in [s.topic_name for s in node.subscriptions_owned]
    ops = node.operations
    ops.storage = lambda: {'mounted': True, 'free_bytes': 10**10}
    events = []; ops.emit = events.append
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node); executor.add_node(fixture)
    thread = threading.Thread(target=executor.spin, daemon=True); thread.start()
    publishers = {}
    sent = {t: [] for t in topics}
    def wait(predicate, timeout=20):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate(): return
            time.sleep(.05)
        raise AssertionError(json.dumps(ops.task, ensure_ascii=False))
    def action(name, ident, **parameters):
        ops.handle(request(name, ident, **parameters))
        def result():
            return [e['payload'] for e in events if e['payload'].get('request_id') == ident
                    and e['payload'].get('status') in ('completed', 'failed')]
        wait(result)
        assert result()[-1]['status'] == 'completed', result()[-1]
    def publish(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            for topic, pub in publishers.items():
                stamp = time.time_ns()
                msg = EddyChannelMean() if topic == '/eddy/channel_mean' else Image()
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
                msg.header.frame_id = 'synthetic'
                if isinstance(msg, Image):
                    msg.width = 16; msg.height = 16
                    msg.encoding = 'mono8'; msg.step = 16; msg.data = bytes([1]) * 256
                pub.publish(msg); sent[topic].append(stamp)
            time.sleep(.05)
    try:
        # Starting with zero devices must create a recorder that waits for discovery.
        action('collection.start', 'start', sensors=['mindvision', 'fisheye'])
        writer, run = ops.recorder, ops.run_dir
        wait(lambda: len(ops.task.get('missing_topics', [])) == 2)
        for t in topics: publishers[t] = fixture.create_publisher(EddyChannelMean if t == '/eddy/channel_mean' else Image, t, qos_profile_sensor_data)
        publish(3)
        wait(lambda: all(t in ops.live_topics() for t in topics))
        wait(lambda: not ops.task['missing_topics'])
        before = {t: set(stamps) for t, stamps in sent.items()}
        for pub in publishers.values(): fixture.destroy_publisher(pub)
        publishers.clear()
        wait(lambda: len(ops.task['missing_topics']) == 2)
        time.sleep(5.5)  # Exceeds the old guardian heartbeat exception.
        assert ops.task['status'] == 'recording' and ops.recorder is writer and writer.poll() is None
        for t in topics: publishers[t] = fixture.create_publisher(EddyChannelMean if t == '/eddy/channel_mean' else Image, t, qos_profile_sensor_data)
        publish(3)
        wait(lambda: not ops.task['missing_topics'])
        assert ops.run_dir == run and ops.recorder is writer
        action('collection.stop', 'stop', run_id=run.name)
        assert ops.task['writer_closed'] and ops.task['mcap_valid']
        assert ops.task['status'] == 'incomplete' and ops.task['data_continuity'] == 'gaps'
        assert set(ops.task['topic_counts']) == set(topics[:2])
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(run / 'bag'), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
        seen = {t: set() for t in topics[:2]}
        while reader.has_next():
            topic, data, _ = reader.read_next()
            assert topic in seen
            msg = deserialize_message(data, Image)
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            assert stamp in sent[topic]
            seen[topic].add(stamp)
        for topic, stamps in seen.items():
            assert stamps & before[topic] and stamps - before[topic]
        gaps = [json.loads(line) for line in (run / 'stream_interruptions.jsonl').read_text().splitlines()]
        assert len([g for g in gaps if g['event'] == 'recovered']) == 4
        assert all(g['topics'][0] in topics[:2] for g in gaps)
    finally:
        ops.close(); executor.shutdown(); thread.join(5)
        node.destroy_node(); fixture.destroy_node(); rclpy.shutdown()
