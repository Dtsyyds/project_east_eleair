#!/usr/bin/env python3
"""Add one independent safety input to the installed weld tracker.

The parent owns the enable/stop services, manual authority, control cycle and
all command publishers. No second tracker is launched in the guarded plan.
"""
import argparse
import json
import math
import os
import signal
import time
from pathlib import Path

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
import yaml

from duct_robot_tracking.node import WeldTracker
from d405_seam_tracking.micro_obstacle import DEPTH_TOPIC, OBS_TOPIC, DepthObserver


class GuardedTracker(WeldTracker):
    def __init__(self, config, *, fixture=False, review_state=None, **kwargs):
        super().__init__(**kwargs)
        if fixture and (os.getenv('ROS_LOCALHOST_ONLY') != '1' or
                        os.getenv('ROS_DOMAIN_ID') != '188' or self.command_topic != '/tracking_test/output'):
            raise ValueError('fixture_requires_isolated_simulated_receiver')
        settings = DepthObserver(config, fixture=fixture)
        self.config_digest = settings.digest
        self.geometry = settings.geometry
        self.obstacle = None
        self.high_water = 0
        self.last_receive = None
        self.active_trigger = None
        self.last_trigger = None
        self.events = 0
        self.review = None
        if review_state is not None:
            from tools.vision.obstacle_review import ObstacleReview
            self.review = ObstacleReview(self, Path(review_state))
        self.obs_sub = self.create_subscription(String, OBS_TOPIC, self.on_obstacle, 10)
        self.guard_pub = self.create_publisher(String, OBS_TOPIC + '/arbitration', 10)
        self.create_timer(.25, self.publish_guard_status)
        self.get_logger().info('Micro obstacle guard enabled, config_sha256=' + self.config_digest)

    def observation_reason(self, mono):
        if not self.geometry:
            return 'invalid_probe_geometry'
        if not self.obstacle:
            return 'awaiting_depth'
        age_ns = self.get_clock().now().nanoseconds - self.high_water
        limit = self.geometry.config['max_age_ms']
        if not 0 <= age_ns <= limit*1e6 or (mono-self.last_receive)*1000 > limit:
            return 'source_expired'
        if self.obstacle['state'] == 'unknown':
            return self.obstacle['reason']
        return ''

    def safety_reason(self, mono):
        reason = super().safety_reason(mono)
        if reason:
            return reason
        if self.review and self.review.pending:
            if self.active_trigger and self.obstacle and self.obstacle['stop_requested']:
                return 'micro_obstacle'
            return 'obstacle_review_pending'
        if self.active_trigger is not None:
            return 'micro_obstacle'
        if self.observation_reason(mono):
            return 'micro_observation_unknown'
        return ''

    def on_enable(self, request, response):
        if self.review and request.data:
            response.success, response.message = False, 'event_bound_start_required'
            return response
        return super().on_enable(request, response)

    def reviewed_enable(self, request, response):
        return super().on_enable(request, response)

    def on_authority(self, message):
        previous = self.authority
        super().on_authority(message)
        if self.review and self.authority is message and message.version == 1:
            self.review.authority_changed(message, previous)

    def on_obstacle(self, message):
        try:
            obs = json.loads(message.data)
            source = obs['source']
            stamp = int(source['stamp_ns'])
            if (self.geometry is None or obs['config_sha256'] != self.config_digest or
                    source['topic'] != DEPTH_TOPIC or source['frame_id'] != self.geometry.config['depth_frame'] or
                    not source['session'] or obs['state'] not in ('unknown', 'clear', 'obstacle') or
                    type(obs['stop_requested']) is not bool or not isinstance(obs['reason'], str)):
                raise ValueError('invalid_observation_contract')
            # An inconsistent positive/clear packet must never release an existing latch.
            if obs['state'] != 'unknown':
                candidates = obs['candidates']
                if not isinstance(candidates, list) or bool(candidates) != (obs['state'] == 'obstacle'):
                    raise ValueError('inconsistent_candidate_state')
                distances = [p['nearest_forward_mm'] for p in candidates]
                if not all(type(d) in (float, int) and math.isfinite(d)
                           and self.geometry.forward[0] <= d <= self.geometry.forward[1] for d in distances):
                    raise ValueError('invalid_candidate_distance')
                if obs['stop_requested'] != any(d <= self.geometry.config['stop_distance_mm'] for d in distances):
                    raise ValueError('inconsistent_stop_distance')
            age = self.get_clock().now().nanoseconds - stamp
            if stamp <= self.high_water or age < 0:
                return
            previous = self.obstacle
            gap = self.observation_reason(time.monotonic())
            self.high_water = stamp
            self.last_receive = time.monotonic()
            if age > self.geometry.config['max_age_ms']*1e6:
                obs.update(state='unknown', reason='expired_at_arbitration', stop_requested=False)
            self.obstacle = obs
            if self.review:
                self.review.observe(obs, previous, gap)
            elif obs['state'] == 'obstacle' and obs['stop_requested']:
                if self.active_trigger is None:
                    self.active_trigger = self.last_trigger = dict(source)
                    self.events += 1
                    self.get_logger().info('micro_obstacle stop frame=' + json.dumps(source) +
                                           ' config_sha256=' + self.config_digest)
            elif obs['state'] in ('clear', 'obstacle') and not obs['stop_requested']:
                self.active_trigger = None
        except (TypeError, KeyError, ValueError) as exc:
            self.get_logger().warning('Invalid micro obstacle observation: ' + str(exc))
            return
        self.check_hardware_now()
        self.publish_guard_status()

    def publish_guard_status(self):
        obs_reason = self.observation_reason(time.monotonic())
        self.guard_pub.publish(String(data=json.dumps(dict(
            enabled=True, review=self.review.status() if self.review else None,
            config_sha256=self.config_digest, last_observation=self.obstacle, observation_unknown=obs_reason or None,
            active_stop_frame=self.active_trigger, last_stop_frame=self.last_trigger,
            stop_events=self.events, tracking_enabled=self.core.enabled,
            arbitration_reason=self.core.reason, gate_reason=self.safety_reason(time.monotonic()),
        ), allow_nan=False)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    parser.add_argument('--fixture-geometry', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--review-state', type=Path, help='Enable operator disposition with a durable event record')
    args = parser.parse_args(remove_ros_args()[1:])
    config = yaml.safe_load(Path(args.config).read_text())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = False
    def stop(signum, frame):
        nonlocal stopping
        stopping = True
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    tracker = None
    try:
        tracker = GuardedTracker(config, fixture=args.fixture_geometry, review_state=args.review_state)
        while rclpy.ok() and not stopping:
            rclpy.spin_once(tracker, timeout_sec=.05)
    finally:
        if tracker is not None:
            if rclpy.ok():
                tracker.core.stop('node_shutdown')
                tracker.on_timer()
            tracker.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
