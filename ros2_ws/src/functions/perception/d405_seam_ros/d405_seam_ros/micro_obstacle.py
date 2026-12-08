"""Depth and CameraInfo from the existing D405 subscriptions, matched by source header."""
import json
import time
from collections import OrderedDict
from pathlib import Path

import numpy as np
import yaml
from std_msgs.msg import String

from d405_seam_tracking.contracts import Calibration
from d405_seam_tracking.dataset import image_array, stamp_ns
from d405_seam_tracking.micro_obstacle import DepthObserver, OBS_TOPIC


class ObstacleInput:
    def __init__(self, node, args, *, fixture=False):
        self.node = node
        self.observer = DepthObserver(yaml.safe_load(Path(args.micro_obstacle_config).read_text()),
                                      fixture=fixture)
        self.topic = args.camera_prefix.rstrip('/') + '/depth/image_rect_raw'
        self.session, self.scale = args.session_id, args.depth_scale_m
        self.publisher = node.create_publisher(String, OBS_TOPIC, 10)
        self.arbitration = self.last_arbitration_time = None
        self.arbitration_sub = node.create_subscription(String, OBS_TOPIC + '/arbitration', self.on_arbitration, 1)
        self.pending, self.info = OrderedDict(), OrderedDict()
        self.latest = None
        self.watermark = 0
        self.limit_ms = (self.observer.config['max_age_ms'] if self.observer.geometry else 500)
        self.calibration_key = self.calibration = None

    def add(self, kind, message):
        key = stamp_ns(message), message.header.frame_id
        if kind == 'depth':
            self.pending.setdefault(key, (message, time.monotonic()))
        else:
            self.info[key] = message
            if len(self.info) > 6:
                self.info.popitem(last=False)
        if key in self.pending and key in self.info:
            self.emit(self.pending.pop(key)[0], self.info.pop(key))
        self.expire()

    def expire(self):
        while self.pending:
            key = next(iter(self.pending))
            depth, received = self.pending[key]
            if len(self.pending) <= 4 and time.monotonic()-received < min(.1, self.limit_ms/2000):
                break
            self.pending.pop(key)
            self.emit(depth, None)

    def rectified(self, info):
        if info is None:
            return None
        p = np.asarray(info.p).reshape(3, 4)
        if (not np.isfinite(p).all() or np.any(p[:, 3]) or info.binning_x > 1 or info.binning_y > 1 or
                info.roi.x_offset or info.roi.y_offset or info.roi.width or info.roi.height or
                not np.allclose(np.array(info.r).reshape(3, 3), np.eye(3))):
            raise ValueError('unsupported_rectified_depth_profile')
        key = info.width, info.height, tuple(info.p), info.header.frame_id
        if key != self.calibration_key:
            self.calibration = Calibration(info.width, info.height, p[:, :3].ravel().tolist(),
                [], 'none', info.header.frame_id, 'rectified_depth_camera_info.P').validate()
            self.calibration_key = key
        return self.calibration

    def emit(self, depth, info):
        stamp = stamp_ns(depth)
        out = self.observer.record(self.session, self.topic, depth.header.frame_id, stamp)
        out['camera_info_stamp_ns'] = str(stamp_ns(info)) if info else None
        now = self.node.get_clock().now().nanoseconds
        try:
            if stamp <= self.watermark:
                raise ValueError('duplicate_or_late_depth')
            if stamp <= now:
                self.watermark = stamp
            if depth.encoding.lower() != '16uc1':
                raise ValueError('raw_16uc1_depth_required')
            self.observer.observe(out, image_array(depth), self.scale, self.rectified(info), now)
            if self.node.get_clock().now().nanoseconds - stamp > self.limit_ms*1e6:
                out.update(state='unknown', reason='source_time_invalid_or_expired', stop_requested=False)
        except ValueError as exc:
            out.update(reason=str(exc))
        self.latest = out
        self.publisher.publish(String(data=json.dumps(out, allow_nan=False)))

    def on_arbitration(self, message):
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict) or value.get('config_sha256') != self.observer.digest:
                return
            self.arbitration = {key: value[key] for key in ('tracking_enabled', 'arbitration_reason',
                'gate_reason', 'active_stop_frame', 'last_stop_frame', 'stop_events')}
            self.last_arbitration_time = time.monotonic()
        except (KeyError, ValueError, TypeError):
            return

    def status(self):
        reason = 'awaiting_depth' if self.latest is None else None
        if self.latest and self.node.get_clock().now().nanoseconds - int(self.latest['source']['stamp_ns']) > self.limit_ms*1e6:
            reason = 'source_expired'
        return dict(enabled=True, latest=self.latest, arbitration=self.arbitration,
                    arbitration_fresh=(self.last_arbitration_time is not None and
                                       time.monotonic()-self.last_arbitration_time < 1.),
                    state='unknown' if reason else self.latest['state'],
                    reason=reason or self.latest['reason'])
