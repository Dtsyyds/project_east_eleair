"""Recording scope and persistent loss intervals, independent of device guardians."""
import json
from pathlib import Path
import time

import pytest
import yaml

from inspection_runtime.operations import MCAP_MAGIC
from test_operations import controller, request, wait_result


@pytest.mark.parametrize('selection', [[], ['bogus'], ['eddy', 'eddy'], 'eddy', [None], ['/camera/front/image_raw']])
def test_invalid_selection_cannot_start(controller, selection):
    ops, events, _ = controller
    ops.handle(request('collection.start', sensors=selection))
    assert wait_result(events, 'test')['status'] == 'failed'
    assert ops.recorder is None and ops.run_dir is None


def test_default_all_and_selected_scope_cannot_expand_config(controller):
    ops, _, _ = controller
    catalog = ops.snapshot()['capabilities']['collection']['sensors']
    selected, topics, required = ops.collection_selection({})
    assert selected == [s['id'] for s in catalog]
    assert topics == ops.configured_record_topics()
    selected, topics, required = ops.collection_selection({'sensors': ['fisheye', 'eddy']})
    assert required == ['/camera/fisheye/image_raw', '/eddy/data']
    assert '/camera/fisheye/camera_info' in topics and '/eddy/status' in topics
    assert not any(t.startswith(('/d405/', '/camera/front/', '/livox/', '/vision/')) for t in topics)
    ops.config['record_topics'] = ['/eddy/data']
    ops.config['required_topics'] = ['/eddy/data']
    with pytest.raises(ValueError):
        ops.collection_selection({'sensors': ['fisheye']})


@pytest.fixture
def fake_writer(controller, monkeypatch):
    ops, events, live = controller
    commands = []
    class Writer:
        returncode = 0
        def poll(self): return None
        def wait(self, timeout): return 0
        pid = 123456789
    def launch(command, **kwargs):
        commands.append(command)
        bag = Path(command[command.index('--output') + 1])
        bag.mkdir()
        (bag / 'fixture.mcap').write_bytes(MCAP_MAGIC + b'fixture' + MCAP_MAGIC)
        return Writer()
    monkeypatch.setattr('inspection_runtime.operations.subprocess.Popen', launch)
    monkeypatch.setattr('inspection_runtime.operations.os.killpg', lambda *args: None)
    yield ops, events, live, commands
    # Provide final metadata so fixture cleanup exercises the normal stop path.
    if ops.run_dir:
        (ops.run_dir / 'bag/metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
            'relative_file_paths': ['fixture.mcap'], 'topics_with_message_count': [
                {'topic_metadata': {'name': t}, 'message_count': 5} for t in ops.task['record_topics']]}}))


def test_only_selected_sensor_reaches_recorder_and_skips_camera_service(fake_writer):
    ops, events, live, commands = fake_writer
    ops.camera_operation = lambda *args: pytest.fail('unselected camera service must not be called')
    live.clear()
    ops.handle(request('collection.start', sensors=['eddy']))
    assert wait_result(events, 'test')['status'] == 'completed'
    assert '/eddy/data' in commands[0] and '/d405/camera/color/image_raw' not in commands[0]
    assert ops.task['sensors'] == ['eddy'] and ops.task['required_topics'] == ['/eddy/data']
    ops.tick()
    assert ops.task['status'] == 'recording'
    assert ops.task['missing_topics'] == ['/eddy/data']
    ops.handle(request('collection.start', 'change', sensors=['fisheye']))
    assert wait_result(events, 'change')['status'] == 'failed'
    assert len(commands) == 1 and ops.task['sensors'] == ['eddy']


def test_all_devices_disappear_then_recover_same_writer_with_persistent_gaps(fake_writer):
    ops, events, live, commands = fake_writer
    ops.handle(request('collection.start', sensors=['mindvision', 'fisheye', 'eddy']))
    assert wait_result(events, 'test')['status'] == 'completed'
    run, writer = ops.run_dir, ops.recorder
    live.clear()
    for _ in range(3): ops.tick()
    assert ops.task['status'] == 'recording' and ops.recorder is writer
    assert ops.task['interruption_count'] == 3  # Repeated checks do not duplicate gaps.
    assert not ops.failure_reason
    live.update({t: time.monotonic() for t in ops.task['required_topics']})
    ops.tick()
    assert not ops.task['missing_topics'] and not ops.task['active_interruptions']
    assert all(g['recovered'] for g in ops.task['stream_interruptions'])
    assert ops.recorder is writer and ops.run_dir == run and len(commands) == 1
    gaps = [json.loads(line) for line in (run / 'stream_interruptions.jsonl').read_text().splitlines()]
    assert [g['event'] for g in gaps].count('missing') == 3
    assert [g['event'] for g in gaps].count('recovered') == 3
    assert all(g['missing_frames'] is None for g in gaps)
    (run / 'bag/metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
        'relative_file_paths': ['fixture.mcap'], 'topics_with_message_count': [
            {'topic_metadata': {'name': t}, 'message_count': 5} for t in ops.task['record_topics']]}}))
    ops.handle(request('collection.stop', 'stop', run_id=run.name))
    assert wait_result(events, 'stop')['status'] == 'completed'
    assert ops.recorder is None and ops.task['mcap_valid'] is True
    assert ops.task['data_continuity'] == 'gaps' and ops.task['complete'] is False
    assert ops.task['status'] == 'incomplete'  # Successful close must not hide lost data.


def test_many_interruptions_keep_bounded_status_and_full_journal(fake_writer):
    ops, events, live, _ = fake_writer
    ops.handle(request('collection.start', sensors=['eddy']))
    assert wait_result(events, 'test')['status'] == 'completed'
    for _ in range(105):
        live.clear(); ops.tick()
        live['/eddy/data'] = time.monotonic(); ops.tick()
    assert ops.task['status'] == 'recording' and ops.task['interruption_count'] == 105
    assert len(ops.task['stream_interruptions']) == 100
    assert len((ops.run_dir / 'stream_interruptions.jsonl').read_text().splitlines()) == 210
