"""Versioned, ROS-free regional weld planning and evidence ledger.

Surface coordinates are a parameter domain, never a rigid map TF. This module
has no actuator, network or sensor API. Transit output always needs a human.
Only explicit directed corridors are searched; a point return grants no access.
"""
from __future__ import annotations

import copy
import hashlib
import heapq
import json
import math
from pathlib import Path

MAP_SCHEMA = 'tank_region_map_v1'
CONFIG_SCHEMA = 'tank_mission_config_v1'
PLAN_SCHEMA = 'tank_mission_plan_v1'
LEDGER_SCHEMA = 'tank_mission_progress_v1'
SUPPORTED_TASKS = ['weld_scan']
RESERVED_TASKS = ['thickness_point', 'surface_coverage']
EPS = 1e-7


class ContractError(ValueError):
    pass


def require(ok, reason):
    if not ok:
        raise ContractError(reason)


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                    allow_nan=False, ensure_ascii=False).encode()).hexdigest()


def load(path):
    def duplicate(pairs):
        result = {}
        for key, value in pairs:
            require(key not in result, 'duplicate_json_key:' + key)
            result[key] = value
        return result
    return json.loads(Path(path).read_text(), object_pairs_hook=duplicate,
                      parse_constant=lambda s: require(False, 'nonfinite_json:' + s))


def save_new(path, value):
    """Exclusive artifact creation; callers choose a fresh run, never overwrite."""
    with Path(path).open('x') as stream:
        stream.write(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + '\n')


def numbers(value, size):
    return (isinstance(value, list) and len(value) == size and
            all(type(v) in (int, float) and math.isfinite(v) for v in value))


def positive(value):
    return type(value) in (int, float) and math.isfinite(value) and value > 0


def label(value):
    return isinstance(value, str) and 0 < len(value) <= 256 and value != 'unknown'


def box(value):
    return numbers(value, 4) and value[0] < value[2] and value[1] < value[3]


def angle_delta(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def same_pose(a, b):
    return math.dist(a[:2], b[:2]) < EPS and abs(angle_delta(a[2], b[2])) < EPS


def inside(p, radius, bounds):
    return (bounds[0] + radius <= p[0] <= bounds[2] - radius and
            bounds[1] + radius <= p[1] <= bounds[3] - radius)


def touches(p, radius, bounds):
    dx = max(bounds[0] - p[0], 0, p[0] - bounds[2])
    dz = max(bounds[1] - p[1], 0, p[1] - bounds[3])
    return math.hypot(dx, dz) <= radius


def accepted(evidence, origin):
    return (isinstance(evidence, dict) and label(evidence.get('source_ref')) and
            (evidence.get('status') == 'verified' or
             origin == 'synthetic_fixture' and evidence.get('status') == 'synthetic'))


def validate_contract(m, c):
    """Validate the bounded v1 subset of the existing inspection_cylinder_v1 asset."""
    require(m.get('schema_version') == MAP_SCHEMA, 'incompatible_map_schema')
    require(c.get('schema_version') == CONFIG_SCHEMA, 'incompatible_config_schema')
    for key in ('map_version', 'tank_id', 'source_ref', 'origin'):
        require(label(m.get(key)), 'map_identity_missing:' + key)
    require(m['origin'] in ('synthetic_fixture', 'real_recording'), 'unsupported_origin')
    require(c.get('map_version') == m['map_version'], 'incompatible_map_version')
    require(label(c.get('configuration_version')), 'configuration_version_missing')
    require(type(c.get('enabled')) is bool, 'explicit_feature_flag_required')
    a = m['asset']
    require(a.get('schema_version') == 'inspection_cylinder_v1', 'incompatible_asset_schema')
    for key in ('asset_id', 'frame_id', 'session_id', 'origin', 'parameter_source', 'configuration_version'):
        require(label(a.get(key)), 'coordinate_source_missing:' + key)
    require(a['asset_id'] == m['tank_id'] and a['origin'] == m['origin'], 'asset_identity_mismatch')
    require(a.get('unit') == 'm' and m.get('coordinate_system') == 'surface_s_z', 'metres_surface_s_z_required')
    require(numbers(a.get('origin_m'), 3) and numbers(a.get('axis'), 3) and
            numbers(a.get('circumferential_reference'), 3), 'coordinate_basis_missing')
    axis, ref = a['axis'], a['circumferential_reference']
    require(abs(sum(x*x for x in axis)-1) < EPS and abs(sum(x*x for x in ref)-1) < EPS and
            abs(sum(x*y for x, y in zip(axis, ref))) < EPS, 'invalid_coordinate_basis')
    require(positive(a.get('radius_m')) and numbers(a.get('height_range_m'), 2) and
            a['height_range_m'][0] < a['height_range_m'][1] and
            type(a.get('positive_direction')) is int and a['positive_direction'] in (-1, 1) and
            numbers([a.get('angle_zero_rad'), a.get('surface_tolerance_m')], 2) and
            a['surface_tolerance_m'] >= 0, 'geometry_missing_or_invalid')
    require(accepted(m.get('geometry_evidence'), m['origin']), 'geometry_unverified')
    for relation in ('map_to_tank', 'imu_to_body', 'body_to_probe'):
        evidence = m['relationships'].get(relation)
        require(isinstance(evidence, dict) and evidence.get('status') in ('unverified', 'verified') and
                label(evidence.get('source_ref')), 'relationship_status_missing:' + relation)
    require(isinstance(m.get('cut'), dict) and m['cut'].get('geometric_adjacency') == [0, 'circumference'] and
            m['cut'].get('automatic_crossing') is False and isinstance(m['cut'].get('portals'), list),
            'explicit_cut_policy_required')
    # No modulo operation is ever applied to route coordinates. v1 has no cut-crossing primitive.
    circumference = 2 * math.pi * a['radius_m']
    plates = {}
    for plate in a.get('plates', []):
        span = plate.get('range_m')
        require(label(plate.get('id')) and plate['id'] not in plates and numbers(span, 2) and
                0 <= span[0] < span[1] <= circumference, 'invalid_plate_partition')
        require(not any(max(span[0], old[0]) < min(span[1], old[1]) for old in plates.values()),
                'overlapping_plate_partitions')
        plates[plate['id']] = span
    require(plates, 'plate_partition_missing')
    require(1 <= len(m['regions']) <= 32 and 1 <= len(m['nodes']) <= 200 and
            len(m['connections']) <= 200 and len(m['tasks']) <= 32, 'map_size_limit')
    regions = {}
    for r in m['regions']:
        require(label(r.get('region_id')) and r['region_id'] not in regions and box(r.get('bounds_sz_m')),
                'invalid_region')
        b = r['bounds_sz_m']
        require(0 <= b[0] < b[2] <= circumference and
                a['height_range_m'][0] <= b[1] < b[3] <= a['height_range_m'][1], 'region_outside_chart')
        require(isinstance(r.get('zones'), list) and len(r['zones']) <= 100, 'zones_required')
        seen = set()
        for z in r['zones']:
            require(label(z.get('zone_id')) and z['zone_id'] not in seen and box(z.get('bounds_sz_m')) and
                    z.get('state') in ('traversable', 'forbidden', 'unknown') and label(z.get('source_ref')),
                    'invalid_zone')
            require(inside(z['bounds_sz_m'][:2], 0, b) and inside(z['bounds_sz_m'][2:], 0, b),
                    'zone_outside_region')
            seen.add(z['zone_id'])
        regions[r['region_id']] = r
    for node_id, node in m['nodes'].items():
        require(label(node_id) and numbers(node.get('pose_sz_yaw'), 3) and node.get('region_id') in regions,
                'invalid_node_pose')
    for r in m['regions']:
        require(r['entry_node'] in m['nodes'] and isinstance(r['exit_nodes'], list) and r['exit_nodes'],
                'entry_or_exit_missing')
        for node_id in [r['entry_node'], *r['exit_nodes']]:
            require(node_id in m['nodes'] and m['nodes'][node_id]['region_id'] == r['region_id'],
                    'entry_exit_partition_mismatch')
    ids = set()
    for e in m['connections']:
        require(label(e.get('edge_id')) and e['edge_id'] not in ids and
                e.get('from') in m['nodes'] and e.get('to') in m['nodes'], 'invalid_connection_identity')
        ids.add(e['edge_id'])
        require(type(e.get('permitted')) is bool and label(e.get('source_ref')) and
                isinstance(e.get('corridor_ids'), list) and e['corridor_ids'], 'connection_permission_missing')
    ids = set()
    for t in m['tasks']:
        for key in ('task_id', 'weld_id', 'plate_id', 'region_id', 'type', 'source_ref'):
            require(label(t.get(key)), 'task_identity_missing:' + key)
        require(t['task_id'] not in ids and t['region_id'] in regions, 'invalid_task_identity')
        require(t['plate_id'] in plates, 'unknown_task_plate')
        ids.add(t['task_id'])
        if t['type'] != 'weld_scan':
            continue  # Preserved and explicitly blocked in the plan, never advertised as supported.
        require(t.get('from') in m['nodes'] and t.get('to') in m['nodes'] and
                t.get('allowed_directions') and set(t['allowed_directions']) <= {'forward', 'reverse'},
                'invalid_scan_direction')
        require(positive(t.get('length_m')) and numbers(t.get('scan_interval_m'), 2) and
                0 <= t['scan_interval_m'][0] < t['scan_interval_m'][1] <= t['length_m'], 'invalid_scan_interval')
        require(t['kind'] in ('longitudinal', 'circumferential'), 'invalid_weld_kind')
        require(t.get('path') and len(t['path']) == 1 and t['path'][0].get('kind') == 'line',
                'v1_scan_requires_straight_surface_segment')
        lo, hi = plates[t['plate_id']]
        require(all(numbers(t['path'][0].get(key), 2) and lo <= t['path'][0][key][0] <= hi
                    for key in ('start', 'end')), 'scan_outside_declared_plate')
    robot = c['robot']
    require(accepted(robot.get('geometry_evidence'), m['origin']), 'footprint_geometry_unverified')
    for key in ('body', 'probe'):
        f = robot[key]
        require(numbers(f.get('size_m'), 2) and all(x > 0 for x in f['size_m']) and
                numbers(f.get('offset_sz_m'), 2), 'invalid_footprint:' + key)
    motion = c['motion']
    require(positive(motion.get('min_turn_radius_m')) and positive(motion.get('sample_step_m')) and
            .005 <= motion['sample_step_m'] <= .1, 'invalid_motion_resolution')
    require(positive(c.get('transit_speed_mps')) and positive(c.get('scan_speed_mps')) and
            positive(c.get('probe_action_s')), 'invalid_cost_time_assumptions')
    require(label(c.get('cost_basis')) and set(c['weights']) == {'distance_m', 'time_s', 'turn_rad', 'probe_actions'} and
            all(type(x) in (int, float) and math.isfinite(x) and x >= 0 for x in c['weights'].values()) and
            any(c['weights'].values()), 'invalid_cost_weights')
    require(type(c.get('search_limit')) is int and 1 <= c['search_limit'] <= 10000, 'invalid_search_limit')
    require(isinstance(c.get('actions'), dict), 'explicit_action_evidence_required')
    return regions


def footprint_radius(config):
    # Orientation-independent enclosing disk includes the offset probe, even while turning.
    return max(math.hypot(abs(f['offset_sz_m'][0]) + f['size_m'][0]/2,
                          abs(f['offset_sz_m'][1]) + f['size_m'][1]/2)
               for f in (config['robot']['body'], config['robot']['probe']))


def primitive(p, step, min_radius):
    """Exact pose/tangent evaluator; swept disks use an arc-length upper bound."""
    if p.get('kind') == 'line':
        require(numbers(p.get('start'), 2) and numbers(p.get('end'), 2), 'invalid_line')
        a, b = p['start'], p['end']
        length = math.dist(a, b)
        require(length > EPS, 'zero_length_or_spin_not_supported')
        heading = math.atan2(b[1]-a[1], b[0]-a[0])
        def at(t):
            return [a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]), heading]
        turn = 0.
    elif p.get('kind') == 'arc':
        require(numbers(p.get('center'), 2) and positive(p.get('radius_m')) and
                numbers([p.get('start_angle_rad'), p.get('sweep_rad')], 2), 'invalid_arc')
        radius, sweep = p['radius_m'], p['sweep_rad']
        require(radius >= min_radius and EPS < abs(sweep) <= math.pi, 'turn_radius_or_sweep_invalid')
        length, turn = radius * abs(sweep), abs(sweep)
        def at(t):
            theta = p['start_angle_rad'] + t*sweep
            return [p['center'][0]+radius*math.cos(theta), p['center'][1]+radius*math.sin(theta),
                    theta + math.copysign(math.pi/2, sweep)]
    else:
        raise ContractError('unsupported_motion_primitive:' + str(p.get('kind')))
    count = math.ceil(length / step)
    require(count <= 5000, 'path_sampling_limit')
    return at, length, turn, count


def point_segment_distance(p, a, b):
    delta = [b[i]-a[i] for i in range(2)]
    den = sum(x*x for x in delta)
    u = max(0., min(1., sum((p[i]-a[i])*delta[i] for i in range(2))/den)) if den else 0.
    return math.dist(p[:2], [a[i]+u*delta[i] for i in range(2)])


def check_path(m, c, region, edge, scan=False):
    require(edge.get('permitted', scan) is True, 'connection_not_permitted')
    require(not edge.get('crosses_cut', False), 'cut_crossing_requires_manual_replan')
    start, end = (m['nodes'][edge[key]] for key in ('from', 'to'))
    require(start['region_id'] == end['region_id'] == region['region_id'], 'partition_boundary_not_permitted')
    zones = region['zones']
    allowed = [z for z in zones if z['state'] == 'traversable' and
               accepted(z.get('evidence'), m['origin']) and
               (scan or z['zone_id'] in edge['corridor_ids'])]
    radius = footprint_radius(c)
    def safe(p, r):
        require(inside(p, r, region['bounds_sz_m']), 'footprint_outside_region_or_cut')
        require(any(inside(p, r, z['bounds_sz_m']) for z in allowed), 'unknown_or_unconfirmed_corridor')
        for z in zones:
            if z['state'] != 'traversable':
                require(not touches(p, r, z['bounds_sz_m']), 'footprint_intersects_' + z['state'] + ':' + z['zone_id'])
    safe(start['pose_sz_yaw'], radius)
    safe(end['pose_sz_yaw'], radius)
    previous = start['pose_sz_yaw']
    path, length, turn, manual = [], 0., 0., []
    require(isinstance(edge.get('path'), list) and 1 <= len(edge['path']) <= 32, 'explicit_path_required')
    for p in edge['path']:
        at, distance, turning, count = primitive(p, c['motion']['sample_step_m'], c['motion']['min_turn_radius_m'])
        require(same_pose(previous, at(0)), 'alignment_or_sharp_corner')
        if turning and not accepted(c['actions'].get('arc_forward'), m['origin']):
            manual.append('arc_forward_unverified')
        for i in range(count):
            mid = at((i+.5)/count)
            # All curve points of this interval lie within half its arc length.
            # This conservative continuous cover cannot tunnel through thin obstacles.
            safe(mid, radius + distance/(2*count))
            if not scan:
                for t in m['tasks']:
                    if t['type'] != 'weld_scan' or t['region_id'] != region['region_id']:
                        continue
                    a, b = t['path'][0]['start'], t['path'][0]['end']
                    docking = [m['nodes'][node]['pose_sz_yaw'] for node in (edge['from'], edge['to'])
                               if node in (t['from'], t['to'])]
                    if any(math.dist(mid[:2], dock[:2]) <= radius + distance/(2*count) for dock in docking):
                        continue  # Only the local docking envelope; later crossings still need evidence.
                    if point_segment_distance(mid, a, b) <= radius + distance/(2*count):
                        if not accepted(c['actions'].get('cross_weld'), m['origin']):
                            manual.append('cross_weld_unverified:' + t['weld_id'])
            if i % max(1, math.ceil(count/60)) == 0:
                path.append(at(i/count))
        previous = at(1)
        path.append(previous)
        length += distance
        turn += turning
    require(same_pose(previous, end['pose_sz_yaw']), 'exit_alignment_mismatch')
    if not accepted(c['actions'].get('cable_management'), m['origin']):
        manual.append('cable_management_unverified')
    return dict(path_sz_yaw=path, length_m=length, turn_rad=turn, manual_reasons=sorted(set(manual)),
                footprint_radius_m=radius, validation='continuous_conservative_disk_cover')


def merge(intervals):
    result = []
    for lo, hi in sorted(intervals):
        if result and lo <= result[-1][1]:
            result[-1][1] = max(hi, result[-1][1])
        else:
            result.append([lo, hi])
    return result


def subtract(intervals, removed):
    result = [list(x) for x in intervals]
    for lo, hi in removed:
        out = []
        for a, b in result:
            if hi <= a or lo >= b:
                out.append([a, b])
            else:
                if a < lo:
                    out.append([a, lo])
                if hi < b:
                    out.append([hi, b])
        result = out
    return result


def new_ledger(m, c, mission_id):
    require(label(mission_id), 'mission_id_required')
    return dict(schema_version=LEDGER_SCHEMA, mission_id=mission_id, map_sha256=digest(m),
                config_sha256=digest(c), origin=m['origin'], events=[])


def append_event(ledger, event):
    """Pure idempotent append; validate with progress() before persisting."""
    require(label(event.get('event_id')), 'event_id_required')
    for old in ledger['events']:
        if old['event_id'] == event['event_id']:
            require(old == event, 'event_id_payload_conflict')
            return copy.deepcopy(ledger)
    result = copy.deepcopy(ledger)
    result['events'].append(copy.deepcopy(event))
    return result


def progress(m, c, ledger=None):
    states = {t['task_id']: dict(valid_intervals_m=[], rescan_intervals_m=[], records=[])
              for t in m['tasks'] if t['type'] == 'weld_scan'}
    tasks = {t['task_id']: t for t in m['tasks']}
    state = 'ready'
    if ledger is not None:
        require(ledger.get('schema_version') == LEDGER_SCHEMA and label(ledger.get('mission_id')),
                'incompatible_progress_schema')
        require(ledger['map_sha256'] == digest(m) and ledger['config_sha256'] == digest(c) and
                ledger['origin'] == m['origin'], 'progress_binding_mismatch')
        require(isinstance(ledger['events'], list) and len(ledger['events']) <= 10000, 'progress_event_limit')
        seen = set()
        for e in ledger['events']:
            require(label(e.get('event_id')) and e['event_id'] not in seen, 'duplicate_progress_event')
            seen.add(e['event_id'])
            kind = e['kind']
            if kind in ('pause', 'resume'):
                state = 'paused' if kind == 'pause' else 'ready'
                continue
            require(kind in ('valid_scan', 'rescan_required'), 'unsupported_progress_event')
            require(e.get('task_id') in states, 'progress_task_not_supported')
            t = tasks[e['task_id']]
            lo, hi = t['scan_interval_m']
            iv = e.get('interval_m')
            require(numbers(iv, 2) and lo <= iv[0] < iv[1] <= hi, 'progress_interval_outside_scan')
            require(label(e.get('reason')), 'progress_reason_required')
            if kind == 'valid_scan':
                q = e.get('quality', {})
                require(all(q.get(k) is True for k in ('target_confirmed', 'pose_valid', 'probe_contact_confirmed',
                        'acquisition_valid', 'review_approved')), 'scan_quality_not_confirmed')
                require(label(q.get('predicate_ref')), 'quality_predicate_required')
                refs = e.get('record_refs')
                require(isinstance(refs, list) and refs, 'raw_record_reference_required')
                for r in refs:
                    require(all(label(r.get(k)) for k in ('run_id', 'session_id', 'source_ref')) and
                            r.get('origin') == m['origin'] and isinstance(r.get('sha256'), str) and
                            len(r['sha256']) == 64 and all(x in '0123456789abcdef' for x in r['sha256']) and
                            type(r.get('source_start_ns')) is int and type(r.get('source_end_ns')) is int and
                            0 < r['source_start_ns'] < r['source_end_ns'], 'invalid_raw_record_reference')
                # These are asserted/reviewed input references; no file-content or live-quality claim.
                states[t['task_id']]['records'].append(copy.deepcopy(e))
            s = states[t['task_id']]
            target, other = ('valid_intervals_m', 'rescan_intervals_m') if kind == 'valid_scan' else ('rescan_intervals_m', 'valid_intervals_m')
            s[target] = merge(s[target] + [iv])
            s[other] = subtract(s[other], [iv])
    for task_id, s in states.items():
        s['remaining_intervals_m'] = subtract([tasks[task_id]['scan_interval_m']], s['valid_intervals_m'])
        s['status'] = ('valid' if not s['remaining_intervals_m'] else 'rescan' if s['rescan_intervals_m']
                       else 'partial_valid' if s['valid_intervals_m'] else 'uninspected')
    return states, state


def cost(metrics, c):
    return sum(metrics[k] * c['weights'][k] for k in c['weights'])


def segment(edge, checked, c, task=None, direction='forward', remaining=None):
    scan = task is not None
    metrics = dict(distance_m=checked['length_m'], time_s=checked['length_m']/c['scan_speed_mps' if scan else 'transit_speed_mps'],
                   turn_rad=checked['turn_rad'], probe_actions=2 if scan else 0)
    metrics['time_s'] += metrics['probe_actions'] * c['probe_action_s']
    return dict(segment_id=edge.get('edge_id', task and task['task_id']), from_node=edge['from'], to_node=edge['to'],
                kind='detection' if scan else 'connection', mode='weld_scan_preview' if scan else 'manual_transfer',
                direction=direction, source_ref=edge['source_ref'], primitives=copy.deepcopy(edge['path']),
                **checked, metrics=metrics, weighted_cost=cost(metrics, c), task_id=task['task_id'] if scan else None,
                scan_interval_m=task['scan_interval_m'] if scan else None,
                required_intervals_m=remaining if scan else None,
                completion_condition=('quality-reviewed valid intervals + raw record references, never distance traveled' if scan
                                      else 'human transfer; ownership handoff, probe clearance, cable review and target pose confirmation; no automatic dispatch'),
                execution_authorized=False)


def plan(m, c, region_id, task_ids=None, strategy='feasible', ledger=None, start_node=None):
    """Deterministic bounded search over explicit corridors, preserving every requested task."""
    if not isinstance(m, dict) or not isinstance(c, dict):
        return dict(schema_version=PLAN_SCHEMA, status='blocked', complete=False, executable=False,
                    execution_authorized=False, blockers=['map_and_config_must_be_objects'], tasks=[], segments=[])
    result = dict(schema_version=PLAN_SCHEMA, origin=m.get('origin'), map_version=m.get('map_version'),
                  configuration_version=c.get('configuration_version'), region_id=region_id, strategy=strategy,
                  supported_task_types=SUPPORTED_TASKS, reserved_unsupported_task_types=RESERVED_TASKS,
                  status='blocked', complete=False, executable=False, execution_authorized=False,
                  segments=[], task_sequence=[], tasks=[], blockers=[], edge_validation=[],
                  physical_calibration_accepted=False, localization_accuracy_accepted=False,
                  coordinates='surface_s_z metres; parameterization, NOT a rigid TF or controller path')
    try:
        regions = validate_contract(m, c)
        require(c['enabled'], 'feature_disabled')
        require(region_id in regions, 'unknown_region')
        require(strategy in ('fixed', 'feasible'), 'unsupported_strategy')
        region = regions[region_id]
        available = {t['task_id']: t for t in m['tasks']}
        ids = list(task_ids) if task_ids is not None else [t['task_id'] for t in m['tasks'] if t['region_id'] == region_id]
        require(ids and len(ids) == len(set(ids)) and len(ids) <= 8, 'task_set_empty_duplicate_or_limit')
        require(all(t in available and available[t]['region_id'] == region_id for t in ids), 'task_set_region_mismatch')
        states, mission_state = progress(m, c, ledger)
        require(start_node is not None or not ledger or not ledger['events'], 'resume_requires_confirmed_start_node')
        start_node = start_node or region['entry_node']
        require(start_node in m['nodes'] and m['nodes'][start_node]['region_id'] == region_id, 'invalid_start_node')
        result.update(map_sha256=digest(m), config_sha256=digest(c), progress_sha256=digest(ledger),
                      requested_task_ids=ids, start_node=start_node, mission_state=mission_state)
        result['task_graph'] = dict(
            nodes=copy.deepcopy(m['nodes']),
            connection_edges=[dict(edge_id=e['edge_id'], from_node=e['from'], to_node=e['to'],
                                   permitted=e['permitted'], source_ref=e['source_ref']) for e in m['connections']],
            detection_edges=[dict(task_id=available[i]['task_id'], type=available[i]['type'],
                                 allowed_directions=available[i].get('allowed_directions', []),
                                 from_node=available[i].get('from'), to_node=available[i].get('to')) for i in ids])
        result['plan_id'] = 'tm-' + digest(dict(map=m, config=c, region=region_id, tasks=ids, strategy=strategy,
                                                ledger=ledger, start_node=start_node))[:24]
        # Nodes without any outgoing edge still need footprint validation, including an entry that is an exit.
        r = footprint_radius(c)
        node_pose = m['nodes'][start_node]['pose_sz_yaw']
        require(inside(node_pose, r, region['bounds_sz_m']) and any(
            z['state'] == 'traversable' and accepted(z.get('evidence'), m['origin']) and inside(node_pose, r, z['bounds_sz_m'])
            for z in region['zones']) and not any(z['state'] != 'traversable' and touches(node_pose, r, z['bounds_sz_m'])
            for z in region['zones']), 'start_footprint_invalid')
        adjacency = {}
        for e in sorted(m['connections'], key=lambda e: e['edge_id']):
            try:
                checked = check_path(m, c, region, e)
                s = segment(e, checked, c)
                adjacency.setdefault(e['from'], []).append(s)
                result['edge_validation'].append(dict(edge_id=e['edge_id'], valid=True, manual_reasons=s['manual_reasons']))
            except (ContractError, KeyError, TypeError) as error:
                result['edge_validation'].append(dict(edge_id=e['edge_id'], valid=False, reason=str(error)))
        variants, task_reasons = {}, {}
        for ident in ids:
            t = available[ident]
            if t['type'] != 'weld_scan':
                task_reasons[ident] = ['unsupported_task_type:' + t['type']]
                continue
            if not states[ident]['remaining_intervals_m']:
                continue
            variants[ident] = []
            task_reasons[ident] = []
            for direction in sorted(t['allowed_directions']):
                try:
                    e = copy.deepcopy(t)
                    if direction == 'reverse':
                        require(accepted(c['actions'].get('reverse_scan'), m['origin']), 'reverse_scan_not_verified')
                        # A reverse scan is forward vehicle travel in the opposite weld direction;
                        # explicit docking nodes are mandatory, never silently rotate at a node.
                        e['from'], e['to'] = t['reverse_from'], t['reverse_to']
                        p = e['path'][0]
                        p['start'], p['end'] = p['end'], p['start']
                    require(accepted(c['actions'].get('forward_scan'), m['origin']), 'forward_scan_not_verified')
                    checked = check_path(m, c, region, e, scan=True)
                    require(abs(checked['length_m'] - t['length_m']) < EPS, 'scan_length_mismatch')
                    p = t['path'][0]
                    axis = 0 if t['kind'] == 'longitudinal' else 1
                    require(abs(p['start'][axis]-p['end'][axis]) < EPS, 'weld_kind_geometry_mismatch')
                    variants[ident].append(segment(e, checked, c, t, direction, states[ident]['remaining_intervals_m']))
                except (ContractError, KeyError, TypeError) as error:
                    task_reasons[ident].append(str(error))
        def shortest(source, targets):
            heap = [(0., (), source, [])]
            seen = set()
            while heap:
                weight, tie, node, path = heapq.heappop(heap)
                if node in seen:
                    continue
                seen.add(node)
                if node in targets:
                    return path
                for edge in adjacency.get(node, []):
                    if edge['to_node'] not in seen:
                        heapq.heappush(heap, (weight+edge['weighted_cost'], tie+(edge['segment_id'],), edge['to_node'], path+[edge]))
            return None
        pending = [i for i in ids if i in variants or i in task_reasons]
        best, visited, exhausted = None, 0, False
        def search(node, todo, route, order):
            nonlocal best, visited, exhausted
            if visited >= c['search_limit']:
                exhausted = True
                return
            visited += 1
            escape = shortest(node, set(region['exit_nodes']))
            if escape is not None:
                total = route + [dict(s, purpose='safe_exit') for s in escape]
                rank = (-len(order), sum(s['weighted_cost'] for s in total), tuple(order), tuple(s['segment_id'] for s in total))
                if best is None or rank < best[0]:
                    best = (rank, total, order, node if not escape else escape[-1]['to_node'])
            for ident in (todo[:1] if strategy == 'fixed' else sorted(todo)):
                for scan in variants.get(ident, []):
                    connection = shortest(node, {scan['from_node']})
                    if connection is not None:
                        search(scan['to_node'], [x for x in todo if x != ident], route+connection+[scan], order+[ident])
        search(start_node, pending, [], [])
        result.update(search_states=visited, search_exhausted=exhausted,
                      optimality_claim='none; bounded task-order search with deterministic shortest explicit corridors',
                      exit_node=None, exit_path_exists=best is not None)
        if best:
            _, result['segments'], result['task_sequence'], result['exit_node'] = best
        for ident in ids:
            t = available[ident]
            s = copy.deepcopy(states.get(ident, dict(status='blocked', remaining_intervals_m=None)))
            reasons = []
            if ident in pending and ident not in result['task_sequence']:
                reasons = task_reasons.get(ident) or ['no_feasible_connection_scan_and_safe_exit_in_search']
                s['status'] = 'blocked'
            result['tasks'].append(dict(task_id=ident, weld_id=t['weld_id'], plate_id=t['plate_id'],
                                        type=t['type'], **s, blocking_reasons=reasons))
        result['complete'] = best is not None and all(i in result['task_sequence'] or
            i in states and not states[i]['remaining_intervals_m'] for i in ids)
        result['status'] = ('paused' if mission_state == 'paused' else 'planned_requires_manual_transfer' if result['complete']
                            else 'partial' if result['task_sequence'] else 'blocked')
        result['blockers'] = (['search_limit_reached'] if exhausted else []) + ([] if best else ['no_safe_exit_path'])
        result['execution_gates'] = ['offline_only_no_controller_adapter', 'manual_transit_and_target_confirmation_required',
                                     'probe_contact_and_scan_quality_require_evidence']
        result['execution_gates'] += [k + '_unverified' for k, v in m['relationships'].items() if v['status'] != 'verified']
        result['metrics'] = {k: sum(s['metrics'][k] for s in result['segments']) for k in c['weights']}
        result['metrics_by_kind'] = {kind: {k: sum(s['metrics'][k] for s in result['segments'] if s['kind'] == kind)
                                           for k in c['weights']} for kind in ('detection', 'connection')}
        result['weighted_cost'] = cost(result['metrics'], c)
        result['inspection_complete'] = all(i in states and not states[i]['remaining_intervals_m'] for i in ids)
    except (ContractError, KeyError, TypeError, ValueError, AttributeError, IndexError) as error:
        result['blockers'] = [str(error)]
        raw_tasks = m.get('tasks')
        result['tasks'] = [dict(task_id=t.get('task_id'), type=t.get('type'), status='blocked',
                               remaining_intervals_m=[t['scan_interval_m']] if 'scan_interval_m' in t else None,
                               blocking_reasons=[str(error)]) for t in (raw_tasks if isinstance(raw_tasks, list) else [])
                           if isinstance(t, dict)]
        result['requested_task_ids'] = copy.deepcopy(task_ids)
    return result
