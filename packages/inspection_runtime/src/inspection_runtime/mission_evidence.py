"""Read-only adapters for observed existing interfaces, never control readiness.

These dictionaries are ROS message_to_ordereddict / Operations payload shapes.
The offline importer accepts recorded or explicit test evidence, not a claim of
live transport. No subscriptions, publishers, TF conversions or quality guesses.
"""
import copy
import math


INTERFACES = {
    'authority': ('/duct_robot/driver/control_authority', 'duct_robot_msgs/msg/ControlAuthorityState'),
    'chassis': ('/duct_robot/telemetry/chassis', 'duct_robot_msgs/msg/ChassisTelemetry'),
    'pose': ('/aft_mapped_in_map', 'nav_msgs/msg/Odometry'),
    'lio_tracking': ('/fast_livo2/tracking_valid', 'std_msgs/msg/Bool'),
    'tracking': ('/weld_tracking/status', 'duct_robot_msgs/msg/WeldTrackingStatus'),
    'probe': ('/duct_robot/telemetry/probe', 'duct_robot_msgs/msg/ProbeTelemetry'),
    'recording': ('Operations.payload.task', 'existing_operations_task'),
}


def check(condition, reason):
    if not condition:
        raise ValueError(reason)


def adapt(parameters, previous, now, attempt, generation):
    channel = parameters.get('channel')
    check(channel in INTERFACES, 'unknown_interface')
    topic, message_type = INTERFACES[channel]
    check(parameters.get('topic') == topic and parameters.get('message_type') == message_type,
          'interface_topic_or_type_mismatch')
    check(parameters.get('source_kind') in ('historical_replay', 'test_injection'),
          'live_transport_not_connected')
    check(isinstance(parameters.get('session_id'), str) and parameters['session_id'], 'source_session_required')
    stamp = parameters.get('source_stamp_ns')
    check(type(stamp) is int and stamp > 0, 'source_stamp_required')
    m = copy.deepcopy(parameters['message'])
    check(isinstance(m, dict), 'message_dictionary_required')
    if parameters['source_kind'] == 'historical_replay' and channel not in ('recording', 'lio_tracking'):
        header_stamp = m.get('header', {}).get('stamp', {})
        sec, ns = header_stamp.get('sec'), header_stamp.get('nanosec')
        check(type(sec) is int and type(ns) is int and 0 <= ns < 1000000000 and
              sec*1000000000+ns == stamp, 'message_source_stamp_mismatch')
    if previous and previous['session_id'] == parameters['session_id']:
        check(stamp > previous['source_stamp_ns'], 'duplicate_or_old_interface_evidence')
        if channel == 'authority':
            delta = (m['stm32_tick_ms'] - previous['message']['stm32_tick_ms']) & 0xffffffff
            check(0 < delta < 0x80000000, 'authority_source_tick_not_forward')
    if channel == 'authority':
        check(m.get('version') == 1 and m.get('chassis_owner') in (0, 1, 2), 'authority_version_or_owner')
        for key in ('stm32_tick_ms', 'chassis_return_count'):
            check(type(m.get(key)) is int and 0 <= m[key] <= 0xffffffff, 'authority_counter_invalid')
        facts = dict(ros_owner_observed=m['chassis_owner'] == 2,
                     manual_takeover_observed=m['chassis_owner'] == 1,
                     remote_rearm_required=m.get('remote_rearm_required'),
                     chassis_return_count=m['chassis_return_count'])
    elif channel == 'chassis':
        facts = {k: m.get(k) for k in ('connected', 'chassis_feedback_valid', 'command_stop',
                                     'command_enable', 'feedback_valid_mask', 'active_motor_mask')}
        facts['physical_stop_confirmed'] = None  # command_stop is a request, not measured stop.
    elif channel == 'pose':
        frame = m.get('header', {}).get('frame_id')
        pos = m.get('pose', {}).get('pose', {}).get('position', {})
        xyz = [pos.get(k) for k in ('x', 'y', 'z')]
        check(frame and all(type(x) in (int, float) and math.isfinite(x) for x in xyz), 'invalid_pose_frame_or_coordinates')
        facts = dict(frame_id=frame, xyz=xyz, surface_pose_available=False,
                     body_pose_verified=False, reason='map_to_tank_and_imu_to_body_unverified')
    elif channel == 'lio_tracking':
        check(type(m.get('data')) is bool, 'tracking_bool_required')
        facts = dict(lio_tracking_observed=m['data'], surface_pose_available=False)
    elif channel == 'tracking':
        facts = {k: m.get(k) for k in ('enabled', 'dry_run', 'reason', 'frame_seq', 'observation_valid',
                                     'image_age_s', 'receive_age_s', 'command_linear_mps', 'command_angular_radps')}
        facts.update(target_identity_confirmed=False, along_weld_progress_m=None)
    elif channel == 'probe':
        facts = {k: m.get(k) for k in ('connected', 'feedback_valid', 'owner', 'command_age_ms', 'applied_duty')}
        facts.update(contact_confirmed=None, clearance_confirmed=None, coupling_quality=None)
    else:
        facts = {k: m.get(k) for k in ('status', 'run_id', 'session_id')}
        facts['acquisition_quality_valid'] = None
    return dict(channel=channel, topic=topic, message_type=message_type, message=m, facts=facts,
                source_kind=parameters['source_kind'], session_id=parameters['session_id'],
                source_stamp_ns=stamp, received_monotonic_s=now, attempt_id=attempt,
                generation=generation, evidence_ref=copy.deepcopy(parameters['evidence_ref']),
                automatic_execution_ready=False)


def view(state, now, freshness_s):
    result = {}
    for name, (topic, message_type) in INTERFACES.items():
        e = state.get('interface_evidence', {}).get(name)
        if e is None:
            result[name] = dict(status='unconnected', topic=topic, message_type=message_type,
                                automatic_execution_ready=False)
            continue
        e = copy.deepcopy(e)
        e.pop('message')
        e['age_s'] = max(0., now-e['received_monotonic_s'])
        e['current_attempt'] = e['attempt_id'] == state['attempt_id'] and e['generation'] == state['generation']
        e['fresh'] = e['current_attempt'] and e['age_s'] <= freshness_s
        e['status'] = 'observed_offline' if e['fresh'] else 'stale_evidence'
        result[name] = e
    binding = copy.deepcopy(state.get('target_binding'))
    if binding:
        binding['current_attempt'] = binding['attempt_id'] == state['attempt_id'] and binding['generation'] == state['generation']
        binding['fresh'] = binding['current_attempt'] and now-binding['observed_monotonic_s'] <= freshness_s
    result['target_binding'] = binding
    result['quality'] = dict(status='unconnected', automatic_execution_ready=False)
    result['surface_progress'] = dict(status='unconnected', automatic_execution_ready=False)
    return result


def metric_position(p, geometry, previous, binding, now, attempt, generation):
    """Offline local straight-weld projection; never quality or control readiness.

    Geometry is expressed in the input pose frame (not a tank surface TF).
    An explicitly evidenced rigid lever arm converts the pose reference point.
    Invalid samples break interpolation. Source timestamps, not arrival intervals,
    bound displacement. Evidence acceptance is an auditable assertion, not truth.
    """
    g = geometry
    check(g.get('schema_version') == 'single_weld_metric_v1', 'metric_geometry_schema')
    for key in ('weld_id', 'geometry_version', 'frame_id', 'source_ref', 'session_id', 'input_reference', 'output_reference'):
        check(isinstance(g.get(key), str) and g[key], 'metric_geometry_missing_'+key)
    check(g['input_reference'] in ('imu','body','probe') and g['output_reference'] in ('body','probe'), 'metric_physical_reference')
    check(g.get('unit') == 'm', 'metric_unit_required')
    check(g.get('origin') in ('synthetic_fixture', 'measured_local'), 'metric_geometry_origin')
    check(p.get('source_kind') in ('test_injection', 'historical_replay'), 'metric_offline_source_required')
    check(g['origin'] != 'synthetic_fixture' or p['source_kind'] == 'test_injection', 'synthetic_geometry_not_real_evidence')
    def vector(v):
        check(isinstance(v, list) and len(v) == 3 and all(type(x) in (int,float) and math.isfinite(x) for x in v), 'metric_vector_invalid')
        return v
    a, b = vector(g.get('start_m')), vector(g.get('end_m'))
    delta = [y-x for x,y in zip(a,b)]; length = math.sqrt(sum(x*x for x in delta))
    check(length > 0, 'metric_zero_length')
    limits = g.get('limits', {})
    for k in ('lateral_m', 'max_gap_s', 'max_speed_mps', 'jump_allowance_m', 'freshness_s'):
        check(type(limits.get(k)) in (int,float) and math.isfinite(limits[k]) and limits[k] > 0, 'metric_limit_'+k)
    check(bool(g.get('limit_basis')), 'metric_limit_basis_required')
    for iv in g.get('ambiguous_intervals_m', []):
        check(isinstance(iv,list) and len(iv)==2 and all(type(x) in (int,float) and math.isfinite(x) for x in iv) and 0 <= iv[0] <= iv[1] <= length, 'metric_ambiguity_interval')
    stamp = p.get('source_stamp_ns')
    check(type(stamp) is int and stamp > 0, 'metric_source_stamp')
    result = dict(weld_id=g['weld_id'], geometry_version=g['geometry_version'], frame_id=g['frame_id'],
                  geometry_ref=copy.deepcopy(p['geometry_ref']), source_kind=p['source_kind'],
                  source_ref=g['source_ref'], session_id=p.get('session_id'), source_stamp_ns=stamp,
                  reference_point=g['output_reference'], unit='m', position_m=None, direction='unknown',
                  valid=False, reason=None, interval_m=None, received_monotonic_s=now,
                  attempt_id=attempt, generation=generation, evidence_ref=copy.deepcopy(p['evidence_ref']),
                  automatic_execution_ready=False, inspection_quality='unknown', accuracy_accepted=False,
                  binding_stamp=binding.get('observed_monotonic_s') if binding else None,
                  freshness_s=limits['freshness_s'])
    def invalid(reason):
        result['reason'] = reason
        return result
    if not binding or not binding.get('fresh') or binding['weld_id'] != g['weld_id']:
        return invalid('target_not_currently_bound')
    if p.get('session_id') != g['session_id'] or binding['session_id'] != g['session_id']:
        return invalid('session_mismatch')
    if p.get('weld_id') != g['weld_id'] or p.get('association_unambiguous') is not True:
        return invalid('wrong_or_ambiguous_target')
    if p.get('frame_id') != g['frame_id'] or p.get('input_reference') != g['input_reference']:
        return invalid('coordinate_or_reference_mismatch')
    if p.get('pose_valid') is not True or p.get('validity_evidence') is None:
        return invalid('pose_validity_evidence_missing')
    # Historical source time is explicitly mapped by the replay driver, never wall time.
    cursor = p.get('replay_cursor_ns')
    if type(cursor) is not int or not 0 <= cursor-stamp <= limits['freshness_s']*1e9:
        return invalid('source_expired_or_future')
    relation = g.get('reference_relation', {})
    if relation.get('verified') is not True or not relation.get('evidence_ref'):
        return invalid('reference_transform_unverified')
    xyz = vector(p.get('position_xyz_m'))
    offset = vector(relation.get('offset_in_input_m'))
    if g['input_reference'] == g['output_reference']:
        if any(offset): return invalid('same_reference_nonzero_offset')
    else:
        q = p.get('orientation_xyzw')
        if not isinstance(q,list) or len(q)!=4 or not all(type(x) in (int,float) and math.isfinite(x) for x in q):
            return invalid('orientation_required_for_lever_arm')
        if abs(sum(x*x for x in q)-1)>1e-6: return invalid('orientation_not_unit')
        x,y,z,w=q; ox,oy,oz=offset
        offset=[(1-2*y*y-2*z*z)*ox+(2*x*y-2*z*w)*oy+(2*x*z+2*y*w)*oz,
                (2*x*y+2*z*w)*ox+(1-2*x*x-2*z*z)*oy+(2*y*z-2*x*w)*oz,
                (2*x*z-2*y*w)*ox+(2*y*z+2*x*w)*oy+(1-2*x*x-2*y*y)*oz]
    xyz=[x+o for x,o in zip(xyz,offset)]
    u=[x/length for x in delta]; rel=[x-y for x,y in zip(xyz,a)]
    s=sum(x*y for x,y in zip(rel,u)); lateral=math.sqrt(sum((x-s*y)**2 for x,y in zip(rel,u)))
    result.update(position_m=s, lateral_m=lateral)
    if lateral > limits['lateral_m']: return invalid('lateral_deviation')
    if not 0 <= s <= length: return invalid('outside_weld_segment')
    for lo,hi in g.get('ambiguous_intervals_m', []):
        if lo <= s <= hi: return invalid('crossing_association_ambiguous')
    same = previous and all(previous.get(k)==result[k] for k in ('attempt_id','generation','session_id','weld_id','geometry_ref','binding_stamp'))
    if previous and previous.get('session_id')==result['session_id'] and stamp <= previous['source_stamp_ns']:
        return invalid('duplicate_or_old_source')
    if same and previous['valid']:
        dt=(stamp-previous['source_stamp_ns'])/1e9
        if dt>limits['max_gap_s'] or now-previous['received_monotonic_s']>limits['freshness_s']:
            return invalid('time_gap')
        ds=s-previous['position_m']
        if abs(ds)>limits['max_speed_mps']*dt+limits['jump_allowance_m']: return invalid('pose_jump')
        lo,hi=sorted([s,previous['position_m']])
        if any(lo<=y and hi>=x for x,y in g.get('ambiguous_intervals_m', [])):
            return invalid('crossing_association_ambiguous')
        result['direction']='forward' if ds>0 else 'reverse' if ds<0 else 'stationary'
        if hi>lo: result['interval_m']=[lo,hi]
    result.update(valid=True, reason='offline_position_only_quality_unknown')
    return result
