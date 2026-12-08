"""Event-scoped operator disposition. The weld tracker remains the sole motion owner."""
import json
import os
import time
from pathlib import Path
from uuid import uuid4

from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import SetParametersAtomically
from std_srvs.srv import SetBool

PENDING = ('recovery_check', 'pending', 'held', 'manual')
SERVICE = '/weld_tracking/review_event'


class ObstacleReview:
    def __init__(self, tracker, path):
        self.node, self.path = tracker, Path(path)
        self.clear_count = 0
        self.write_error = False
        self.instance = uuid4().hex
        self.zero_stamp = None
        self.start_ns = tracker.get_clock().now().nanoseconds
        self.record = self.new_record('recovery_check', 'startup_state_unconfirmed')
        try:
            old = json.loads(self.path.read_text())
            if (old['schema'] != 1 or old['phase'] not in (*PENDING, 'awaiting_enable', 'closed')
                    or not isinstance(old['event_id'], str) or not isinstance(old['count'], int)):
                raise ValueError('invalid_review_record')
            if (not old['event_id'] or int(old['opened_ns']) <= 0 or not isinstance(old['reason'], str)
                    or old['count'] < 0 or (old['remote_count'] is not None and
                    (type(old['remote_count']) is not int or not 0 <= old['remote_count'] < 2**32))):
                raise ValueError('invalid_review_evidence')
            first = old['first']
            if first is not None:
                source = first['source']
                if (first['state'] != 'obstacle' or first['stop_requested'] is not True
                        or not all(isinstance(source[k], str) and source[k] for k in
                                   ('session', 'topic', 'frame_id','stamp_ns'))
                        or int(source['stamp_ns']) <= 0):
                    raise ValueError('invalid_first_frame')
            self.record['count'] = old['count']
            self.record['remote_count'] = old['remote_count']
            if old['phase'] != 'closed':
                self.record = old
                self.record['phase'] = 'pending' if old['first'] else 'recovery_check'
        except FileNotFoundError:
            pass
        except (KeyError, TypeError, ValueError, OSError) as exc:
            tracker.get_logger().warning('Review state unavailable: ' + str(exc))
            self.record = self.new_record('recovery_check', 'restart_state_unconfirmed')
        first = self.record['first']
        tracker.active_trigger = tracker.last_trigger = first['source'] if first else None
        tracker.events = self.record['count']
        self.save()
        self.service = tracker.create_service(SetParametersAtomically, SERVICE, self.command)
        self.output_sub = tracker.create_subscription(TwistStamped, tracker.preview_pub.topic_name, self.output, 10)

    def new_record(self, phase, reason, obs=None):
        return dict(schema=1, event_id=uuid4().hex, phase=phase, reason=reason, first=obs,
                    opened_ns=str(self.node.get_clock().now().nanoseconds), count=0, remote_count=None)

    @property
    def pending(self):
        return self.write_error or self.record['phase'] in PENDING

    def save(self):
        # Change the compare-and-set token on every transition, including process restart.
        self.ticket = self.instance + '.' + uuid4().hex
        tmp = self.path.with_suffix('.tmp')
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with tmp.open('w') as f:
                json.dump(self.record, f, allow_nan=False)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, self.path)
            fd = os.open(self.path.parent, os.O_DIRECTORY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)
        except OSError as exc:
            self.write_error = True
            self.node.get_logger().error('Review state unavailable: ' + str(exc))
        self.node.get_logger().info('obstacle_review ' + json.dumps(self.record, ensure_ascii=False))

    def authority_changed(self, authority, previous):
        count = self.record['remote_count']
        if authority.chassis_owner == 1 and count != authority.chassis_return_count:
            self.record['remote_count'] = authority.chassis_return_count
            self.save()
        elif count is not None and authority.chassis_owner in (0,2) and (
                0 < (authority.chassis_return_count-count) % (2**32) < 2**31):
            self.record['remote_count'] = None
            self.save()
        elif (previous is not None and previous.version == 1 and
              0 < (authority.chassis_return_count-previous.chassis_return_count) % (2**32) < 2**31):
            # A brief takeover can occur entirely between two received authority samples.
            self.save()

    def observe(self, obs, previous, gap):
        node = self.node
        rebooted = previous and previous['source']['session'] != obs['source']['session']
        if rebooted:
            self.clear_count = 0
            if self.record['phase'] == 'closed':
                count, remote = self.record['count'], self.record['remote_count']
                self.record = self.new_record('recovery_check', 'vision_source_restarted')
                self.record.update(count=count, remote_count=remote)
                self.zero_stamp = None
                node.check_hardware_now()
            elif self.record['phase'] == 'awaiting_enable':
                self.record['phase'] = 'pending' if self.record['first'] else 'recovery_check'
                node.active_trigger = self.record['first']['source'] if self.record['first'] else None
            self.save()
        if int(obs['source']['stamp_ns']) < self.start_ns:
            self.clear_count = 0
            return
        if obs['state'] == 'clear':
            self.clear_count = min(2, (0 if gap or rebooted else self.clear_count) + 1)
            return
        self.clear_count = 0
        if not obs['stop_requested'] or obs['state'] != 'obstacle':
            return
        if self.record['first'] is None or self.record['phase'] not in PENDING:
            count, remote = self.record['count'], self.record['remote_count']
            self.record = self.new_record('pending', 'micro_obstacle', obs)
            self.record.update(count=count+1, remote_count=remote)
            node.active_trigger = node.last_trigger = dict(obs['source'])
            node.events = count+1
            self.zero_stamp = None
            node.check_hardware_now()  # Queue the zero before filesystem I/O.
            self.save()

    def output(self, msg):
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if stamp >= int(self.record['opened_ns']) and msg.twist.linear.x == msg.twist.angular.z == 0:
            self.zero_stamp = str(stamp)

    def recovery_reason(self):
        n = self.node
        if self.write_error:
            return 'review_storage_unavailable'
        mono, now = n.now_pair()
        if n.authority is None or mono-n.authority_received > n.driver_timeout:
            return 'control_authority_timed_out'
        if n.authority.chassis_owner == 1 or self.record['remote_count'] is not None:
            return 'remote_return_required'
        unknown = n.observation_reason(mono)
        if unknown:
            return unknown
        if n.obstacle['state'] != 'clear':
            return 'obstacle_still_present'
        if self.clear_count < 2:
            return 'awaiting_two_fresh_clear_frames'
        return (n.drive_safety_reason(mono, require_feedback=True) or n.core.observation_reason(mono, now)
                or ('vision_invalid' if n.core.invalid_frame_count else ''))

    def status(self):
        n = self.node
        driver_valid = (n.driver_received is not None and time.monotonic()-n.driver_received <= n.driver_timeout
                        and n.driver.connected and n.driver.capabilities_valid)
        return dict(**self.record, ticket=self.ticket, recovery_block=self.recovery_reason(),
                    controller_zero_stamp_ns=self.zero_stamp,
                    hardware_estop=bool(n.driver.robot_flags & 2) if driver_valid else None,
                    physical_standstill=None)

    def command(self, request, response):
        # Dedicated service with a fixed envelope; nothing is written to node parameters.
        params = {p.name:p.value.string_value for p in request.parameters
                  if p.value.type == ParameterType.PARAMETER_STRING}
        reason = 'invalid_review_request'
        ok = False
        if len(request.parameters) == 4 and set(params) == {'event_id','ticket','decision','expires_ns'}:
            if (params['event_id'],params['ticket']) != (self.record['event_id'],self.ticket):
                reason = 'stale_obstacle_event'
            elif len(params['expires_ns']) > 20 or not params['expires_ns'].isascii() or not params['expires_ns'].isdigit() or not (
                    0 < int(params['expires_ns'])-self.node.get_clock().now().nanoseconds <= 2_000_000_000):
                reason = 'review_request_expired'
            else:
                ok, reason = self.apply(params['decision'])
        response.result.successful, response.result.reason = ok, reason
        self.node.publish_guard_status()
        return response

    def apply(self, decision):
        n = self.node
        if self.write_error:
            return False, 'review_storage_unavailable'
        mono = time.monotonic()
        if n.authority is None or mono-n.authority_received > n.driver_timeout or n.authority.version != 1:
            return False, 'control_authority_unconfirmed'
        if n.authority.chassis_owner not in (0,2) or self.record['remote_count'] is not None:
            return False, 'remote_return_required'
        if decision == 'start':
            if self.pending:
                return False, 'obstacle_review_pending'
            block = self.recovery_reason() or n.safety_reason(mono)
            if block:
                return False, block
            previous_phase = self.record['phase']
            self.record['phase'] = 'closed'
            self.save()
            if self.write_error:
                self.record['phase'] = previous_phase
                return False, 'review_storage_unavailable'
            # Saving may take time. Sample all review gates again before enabling motion.
            block = self.recovery_reason()
            if block:
                ok, reason = False, block
            else:
                reply = n.reviewed_enable(SetBool.Request(data=True), SetBool.Response())
                ok, reason = reply.success, reply.message
            if not ok:
                self.record['phase'] = previous_phase
                self.save()
            return ok, reason
        if not self.pending:
            return False, 'review_already_finished'
        if decision == 'finish':
            block = self.recovery_reason()
            if block:
                return False, block
            self.record['phase'] = 'awaiting_enable'
            n.active_trigger = None
        elif decision in ('hold','manual'):
            self.record['phase'] = 'held' if decision == 'hold' else 'manual'
        else:
            return False, 'invalid_review_decision'
        self.save()
        return (False,'review_storage_unavailable') if self.write_error else (True,self.record['phase'])
