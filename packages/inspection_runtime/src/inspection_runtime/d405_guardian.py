"""Own one D405 driver process and recover when either required image stream stops.

This process never opens USB itself. A replacement starts only after the previous
driver has exited. The driver's serial locks also exclude independent owners.
"""
import argparse
import ctypes
import fcntl
import json
import os
from pathlib import Path
import re
import signal
import struct
import subprocess
import sys
import time


def image_stamp(raw):
    """Validate CDR Image metadata without copying its multi-megabyte pixel array."""
    if raw[:2] not in (b'\0\0', b'\0\1'):
        raise ValueError('unsupported Image serialization')
    endian = '<' if raw[1] else '>'
    sec, ns = struct.unpack_from(endian+'iI', raw, 4)
    if sec <= 0 or ns >= 1_000_000_000:
        raise ValueError('invalid image stamp')
    pos = 12

    def string():
        nonlocal pos
        size = struct.unpack_from(endian+'I', raw, pos)[0]
        pos += 4
        if not size or pos+size > len(raw) or raw[pos+size-1] != 0:
            raise ValueError('invalid CDR string')
        start = pos
        pos += size
        return start, size-1

    string()  # frame_id
    pos = (pos+3) & ~3
    height, width = struct.unpack_from(endian+'II', raw, pos)
    pos += 8
    begin, size = string()
    if size > 32:
        raise ValueError('invalid image encoding')
    encoding = bytes(raw[begin:begin+size]).decode('ascii')
    pixel_bytes = {'rgb8': 3, 'bgr8': 3, 'mono8': 1, '8UC1': 1,
                   '16UC1': 2, 'mono16': 2}.get(encoding)
    if raw[pos] not in (0, 1):
        raise ValueError('invalid image endianness')
    pos = (pos+1+3) & ~3
    step, length = struct.unpack_from(endian+'II', raw, pos)
    pos += 8
    if (not pixel_bytes or not width or not height or step < width*pixel_bytes
            or length != step*height or length > len(raw)-pos):
        raise ValueError('invalid image layout')
    return sec*1_000_000_000+ns


class StreamHealth:
    def __init__(self, startup=30., stale=3., confirm=15):
        self.startup, self.stale, self.confirm = startup, stale, confirm
        self.reset(0.)

    def reset(self, now):
        self.started = now
        self.rows = {k: {'count': 0, 'last': None, 'stamp': None}
                     for k in ('color', 'depth')}
        self.verified = False

    def receive(self, key, stamp, now, wall_ns):
        row = self.rows[key]
        if stamp <= 0 or abs(wall_ns - stamp) > 5_000_000_000:
            return False
        if row['stamp'] is not None and stamp <= row['stamp']:
            return False
        row.update(count=row['count'] + 1, last=now, stamp=stamp)
        return True

    def evaluate(self, now):
        complete = all(r['count'] >= self.confirm and r['last'] is not None
                       and now-r['last'] < self.stale for r in self.rows.values())
        if complete:
            self.verified = True
        if any(r['last'] is not None and now-r['last'] >= self.stale
               for r in self.rows.values()):
            return 'stream_stalled'
        if now-self.started >= self.startup and not complete:
            return 'startup_stream_missing'
        return None

def stop_child(process, spin=lambda: None, deadlines=(5., 2., 2.)):
    """Bounded teardown of our exact child, never kill another device owner."""
    if process is None:
        return
    for sig, delay in zip((signal.SIGINT, signal.SIGTERM, signal.SIGKILL), deadlines):
        if process.poll() is not None:
            return
        try:
            process.send_signal(sig)
        except ProcessLookupError:
            pass
        end = time.monotonic() + delay
        while process.poll() is None and time.monotonic() < end:
            spin()
            time.sleep(.02)
    if process.poll() is None:
        raise RuntimeError('old D405 driver has not exited; refusing a second owner')

def child_exec(parent, command):
    # Set this in a fresh, single-threaded interpreter, not a preexec_fn in the
    # multithreaded DDS process. SIGKILL also releases SDK/file-lock ownership.
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.prctl(1, signal.SIGKILL, 0, 0, 0) != 0:  # PR_SET_PDEATHSIG
        raise OSError(ctypes.get_errno(), 'cannot set parent-death signal')
    if os.getppid() != parent:
        raise RuntimeError('guardian exited before child initialization')
    os.execvpe(command[0], command, os.environ)

def serial_keys(value):
    keys = sorted(set(value.split(',')))
    if not keys or any(not re.fullmatch(r'[A-Za-z0-9_-]+', k) for k in keys):
        raise ValueError('explicit nonempty D405 serials required')
    return keys

def lock_guardian(keys):
    locks = []
    try:
        for key in keys:
            stream = open('/tmp/d405_guardian_' + key + '.lock', 'a+')
            locks.append(stream)
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return locks
    except Exception:
        for stream in locks:
            stream.close()
        raise

def driver_busy(keys):
    # This is only a preflight. The C++ driver's atomic locks close the race
    # between this probe and its startup, before any USB/reset operation.
    for key in keys:
        with open('/tmp/realsense2_camera_' + key + '.lock', 'a+') as stream:
            try:
                fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return True
    return False

def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--child-parent', type=int)
    parser.add_argument('--serials')
    parser.add_argument('--stale-seconds', type=float, default=3.)
    parser.add_argument('--startup-seconds', type=float, default=30.)
    parser.add_argument('--confirm-frames', type=int, default=15)
    parser.add_argument('--reset-on-recovery', action='store_true')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command:
        parser.error('driver command required after --')
    if args.child_parent is not None:
        child_exec(args.child_parent, command)
        return 0
    if Path(command[0]).name != 'realsense2_camera_node':
        parser.error('guardian may own only realsense2_camera_node')
    if not 1 <= args.stale_seconds <= 30 or not 10 <= args.startup_seconds <= 120 or args.confirm_frames < 2:
        parser.error('invalid stream watchdog limits')
    keys = serial_keys(args.serials or '')
    locks = lock_guardian(keys)
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('d405_recovery_guardian')
    publisher = node.create_publisher(String, '/d405/recovery/status', 1)
    health = StreamHealth(args.startup_seconds, args.stale_seconds, args.confirm_frames)
    stopping = False
    process = None
    generation = 0
    failures = 0
    state, reason = 'starting', ''
    last_status = 0.
    recovered_at = None
    runtime = Path(os.environ.get('TANK_RUNTIME_ROOT', '/tmp')) / 'd405_recovery'
    runtime.mkdir(parents=True, exist_ok=True)
    events = (runtime / 'events.jsonl').open('a', buffering=1)

    def request_stop(*_):
        nonlocal stopping
        stopping = True
    old_handlers = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}

    def publish(force=False):
        nonlocal last_status
        now = time.monotonic()
        if not force and now-last_status < .5:
            return
        last_status = now
        value = dict(schema='d405_recovery_v1', state=state, reason=reason,
                     guardian_pid=os.getpid(), driver_pid=process.pid if process else None,
                     generation=generation, recovery_attempts=max(0, generation-1),
                     serials=keys, wall_time_ns=time.time_ns(),
                     streams={k: dict(r, age_s=None if r['last'] is None else now-r['last'])
                              for k, r in health.rows.items()})
        text = json.dumps(value)
        publisher.publish(String(data=text))
        temp = runtime / ('status.' + str(os.getpid()) + '.tmp')
        temp.write_text(text + '\n')
        temp.replace(runtime / 'status.json')
        if force:
            events.write(text + '\n')
            print('[D405 recovery] ' + text, flush=True)

    def spin():
        rclpy.spin_once(node, timeout_sec=.02)
        publish()

    def receive(raw, key):
        if state not in ('starting', 'verifying', 'running'):
            return
        try:
            stamp = image_stamp(raw)
            health.receive(key, stamp, time.monotonic(), node.get_clock().now().nanoseconds)
        except (ValueError, IndexError, struct.error):
            return

    subscriptions = []
    for key, topic in [('color', '/d405/camera/color/image_raw'), ('depth', '/d405/camera/depth/image_rect_raw')]:
        subscriptions.append(node.create_subscription(
            Image, topic, lambda raw, key=key: receive(raw, key),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True))
    try:
        while not stopping:
            if driver_busy(keys):
                state, reason = 'owner_busy', 'another_driver_owns_serial'
                publish(True)
                until = time.monotonic() + 5
                while not stopping and time.monotonic() < until:
                    spin()
                continue
            generation += 1
            health.reset(time.monotonic())
            state, reason = 'starting', 'initial_start' if generation == 1 else 'recovering_stream'
            child_command = list(command)
            if generation > 1 and args.reset_on_recovery:
                child_command += ['--ros-args', '-p', 'initial_reset:=true']
            process = subprocess.Popen([sys.executable, '-m', 'inspection_runtime.d405_guardian', '--child-parent',
                                        str(os.getpid()), '--', *child_command])
            publish(True)
            recovered_at = None
            while not stopping:
                spin()
                now = time.monotonic()
                if process.poll() is not None:
                    reason = 'driver_exited:' + str(process.returncode)
                    break
                fault = health.evaluate(now)
                if fault:
                    reason = fault
                    break
                if health.verified and state != 'running':
                    state, reason, recovered_at = 'running', 'both_streams_verified', now
                    publish(True)
                elif not health.verified:
                    state = 'verifying'
                if recovered_at is not None and now-recovered_at >= 60:
                    failures = 0
            state = 'stopping' if stopping else 'recovering'
            publish(True)
            try:
                stop_child(process, spin)
            except RuntimeError:
                # USB descriptor reads can block in the kernel beyond SIGKILL.
                # Keep ownership and wait for this exact child before retrying.
                state, reason = 'recovering', 'waiting_for_driver_exit'
                publish(True)
                while process.poll() is None and not stopping:
                    spin()
                if stopping:
                    break
            process = None
            if stopping:
                break
            failures += 1
            state = 'backoff'
            publish(True)
            until = time.monotonic() + min(30., 2. ** min(failures, 5))
            while not stopping and time.monotonic() < until:
                spin()
    finally:
        state, reason = 'stopping', 'guardian_shutdown'
        publish(True)
        try:
            stop_child(process, spin)
        finally:
            state = 'stopped'
            process = None
            publish(True)
            events.close()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            for sig, handler in old_handlers.items():
                signal.signal(sig, handler)
            for stream in locks:
                stream.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
