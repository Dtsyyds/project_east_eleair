import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

from inspection_runtime.d405_guardian import StreamHealth, image_stamp, lock_guardian, serial_keys, stop_child


@pytest.mark.parametrize('frame_id', ['', 'camera', 'abcd'])
@pytest.mark.parametrize('encoding,size', [('rgb8', 3), ('16UC1', 2)])
def test_image_metadata_matches_real_ros_serialization(frame_id, encoding, size):
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Image
    msg = Image()
    msg.header.stamp.sec = 100
    msg.header.stamp.nanosec = 123
    msg.header.frame_id = frame_id
    msg.width, msg.height, msg.encoding, msg.step = 2, 3, encoding, 2*size
    msg.data = [0] * (6*size)
    raw = serialize_message(msg)
    assert image_stamp(raw) == 100_000_000_123
    with pytest.raises(ValueError):
        image_stamp(raw[:-1])
    msg.data = []
    with pytest.raises(ValueError):
        image_stamp(serialize_message(msg))


def frames(health, now, keys=('color', 'depth'), count=15):
    for i in range(count):
        for key in keys:
            assert health.receive(key, 1_000_000_000_000+i+int(now*1e9), now, 1_000_000_000_000+int(now*1e9))


def test_both_streams_must_be_confirmed_and_either_can_stall():
    health = StreamHealth()
    health.reset(10.)
    frames(health, 11., ('color',))
    assert health.evaluate(11.) is None and not health.verified
    frames(health, 11., ('depth',))
    assert health.evaluate(11.) is None and health.verified
    frames(health, 13., ('color',))
    assert health.evaluate(14.1) == 'stream_stalled'


def test_never_started_camera_has_bounded_startup_grace():
    health = StreamHealth(startup=30.)
    health.reset(50.)
    assert health.evaluate(79.9) is None
    assert health.evaluate(80.) == 'startup_stream_missing'


def test_duplicate_or_ancient_messages_do_not_keep_camera_healthy():
    health = StreamHealth()
    health.reset(0.)
    frames(health, 1.)
    stamp = health.rows['color']['stamp']
    assert not health.receive('color', stamp, 3.9, stamp)
    assert not health.receive('depth', stamp-1, 3.9, stamp)
    assert not health.receive('color', stamp+1, 3.9, stamp+10_000_000_000)
    assert health.evaluate(4.1) == 'stream_stalled'


def test_new_generation_does_not_inherit_previous_healthy_streams():
    health = StreamHealth()
    frames(health, 1.)
    health.evaluate(1.)
    health.reset(100.)
    assert not health.verified
    assert health.rows['color']['count'] == 0
    assert health.evaluate(131.) == 'startup_stream_missing'


def test_guardian_serial_lock_excludes_overlapping_allowed_serials():
    key = 'test-guardian-' + str(os.getpid())
    locks = lock_guardian([key])
    try:
        with pytest.raises(BlockingIOError):
            lock_guardian([key])
    finally:
        for lock in locks:
            lock.close()
        Path('/tmp/d405_guardian_' + key + '.lock').unlink(missing_ok=True)


def test_serial_parser_rejects_unscoped_or_path_serials():
    assert serial_keys('352122271190,260322276866,352122271190') == ['260322276866', '352122271190']
    for value in ('', '../other', 'abc,', 'a b'):
        with pytest.raises(ValueError):
            serial_keys(value)


def test_shutdown_escalates_only_our_child_when_it_ignores_int_and_term(tmp_path):
    ready = tmp_path/'ready'
    code = ('import signal,time,pathlib; '
            'signal.signal(signal.SIGINT,signal.SIG_IGN); '
            'signal.signal(signal.SIGTERM,signal.SIG_IGN); '
            'pathlib.Path(__import__("sys").argv[1]).touch(); time.sleep(60)')
    process = subprocess.Popen([sys.executable, '-c', code, str(ready)])
    try:
        end = time.monotonic()+3
        while not ready.exists() and process.poll() is None and time.monotonic()<end:
            time.sleep(.01)
        assert ready.exists()
        stop_child(process, deadlines=(.1, .1, 1.))
        assert process.returncode == -signal.SIGKILL
    finally:
        if process.poll() is None:
            process.kill()
        process.wait()


def test_dead_parent_does_not_start_driver(tmp_path):
    marker = tmp_path/'should-not-exist'
    result = subprocess.run([sys.executable, '-m', 'inspection_runtime.d405_guardian',
                             '--child-parent', '1', '--', sys.executable, '-c',
                             'import pathlib,sys;pathlib.Path(sys.argv[1]).touch()', str(marker)],
                            capture_output=True, timeout=3)
    assert result.returncode != 0 and not marker.exists()
