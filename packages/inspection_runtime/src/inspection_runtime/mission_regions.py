"""Shadow sequencing of B previews, including verified whole-plan exports.

All mutations belong to MissionExecutor's existing atomic request transaction.
There is one active single-region plan and one original interval ledger.
"""
import copy
import math

from . import tank_mission as contract


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def validate(bundles):
    require(isinstance(bundles, list) and 2 <= len(bundles) <= 8, 'region_sequence_size')
    first = bundles[0]
    regions = []
    for bundle in bundles:
        require(bundle.get('schema_version') == 'tank_mission_preview_v1', 'B_preview_schema_required')
        m, c, p = bundle['map'], bundle['config'], bundle['plan']
        require(m['origin'] == 'synthetic_fixture', 'server_export_contract_required_for_nonfixture_sequence')
        require(m == first['map'] and c == first['config'] and
                bundle.get('progress') == first.get('progress'), 'region_map_config_or_progress_mismatch')
        actual = contract.plan(m, c, p['region_id'], p['requested_task_ids'], p['strategy'],
                               bundle.get('progress'), p['start_node'])
        require(actual == p, 'plan_content_or_id_mismatch')
        require(p.get('plan_id') and not p.get('search_exhausted'), 'region_plan_identity_or_search_limit')
        require(p['region_id'] not in regions, 'duplicate_region')
        region = next(r for r in m['regions'] if r['region_id'] == p['region_id'])
        require(p['start_node'] == region['entry_node'], 'region_entry_mismatch')
        require(p['executable'] is False and p['execution_authorized'] is False, 'unexpected_physical_authorization')
        regions.append(p['region_id'])
    require(first['plan']['complete'] and first['plan']['exit_path_exists'], 'first_region_not_executable_in_shadow')
    return 'local-synthetic-' + contract.digest(bundles)[:24]


def admission_for(executor, index):
    admission = copy.deepcopy(executor.state['sequence_admission'])
    admission['preview_sha256'] = contract.digest(executor.state['region_bundles'][index])
    return admission


def revalidate(executor):
    s = executor.state
    bundles = s['region_bundles']
    identity = validate(bundles)
    if 'whole_export' in s:
        from .mission_whole import revalidate as revalidate_export
        export = s['whole_export']
        require(contract.digest(export) == s['sequence_admission']['whole_export_sha256'], 'whole_admission_binding')
        revalidate_export(export, bundles)
        identity = export['plan']['plan_id']
    require(identity == s['region_sequence']['sequence_id'], 'region_order_or_plan_changed')
    require(s['sequence_admission']['region_preview_sha256'] == [contract.digest(b) for b in bundles],
            'region_admission_binding')
    for i, b in enumerate(bundles):
        executor._admit(b, admission_for(executor, i), allow_incomplete=True)


def event(executor, kind, identity, **fields):
    s = executor.state
    events = s['ledger'].setdefault('execution_events', [])
    key = s['region_sequence']['sequence_id'] + ':' + identity
    if any(e['event_id'] == key for e in events):
        return
    require(len(events) < 10000, 'execution_event_limit')
    events.append(dict(event_id=key, kind=kind, sequence_id=s['region_sequence']['sequence_id'],
                       attempt_id=s['attempt_id'], generation=s['generation'],
                       mission_id=s['mission_id'], physical_execution=False,
                       origin='synthetic_fixture', wall_time=executor.wall(), **fields))


def activate(executor, index):
    s = executor.state
    bundle = s['region_bundles'][index]
    s.update(bundle=copy.deepcopy(bundle), admission=admission_for(executor, index),
             execution_plan=copy.deepcopy(bundle['plan']), segment_index=0, confirmed_node=None)
    s['region_sequence'].update(active_index=index, pending_transfer=None)
    for key in ('interface_evidence', 'target_binding', 'metric_progress', 'tracking_shadow'):
        s.pop(key, None)
    if not bundle['plan']['complete'] or not bundle['plan']['exit_path_exists']:
        executor._invalidate('region_blocked', 'exported_region_path_remains_blocked')
        event(executor, 'region_blocked', f'blocked:{index}', region_id=bundle['plan']['region_id'])
        return
    executor._invalidate('waiting_ready', 'fresh_synthetic_readiness_required')
    event(executor, 'region_started', f'start:{index}', region_id=bundle['plan']['region_id'],
          plan_id=bundle['plan']['plan_id'])


def advance(executor):
    """Called by the original single-region _advance only at its plan exit."""
    s = executor.state
    seq = s['region_sequence']
    index = seq['active_index']
    p = s['execution_plan']
    require(s.get('confirmed_node') == p['exit_node'], 'exit_not_confirmed')
    event(executor, 'region_exited', f'exit:{index}', region_id=p['region_id'], node=p['exit_node'])
    s['inspection_complete'] = False
    if index + 1 == len(s['region_bundles']):
        executor._invalidate('shadow_completed', 'shadow_route_finished_no_valid_inspection_added')
        return
    target = s['region_bundles'][index + 1]['plan']
    seq['pending_transfer'] = dict(from_region=p['region_id'], to_region=target['region_id'],
                                  from_node=p['exit_node'], target_entry=target['start_node'],
                                  from_plan_id=p['plan_id'], target_plan_id=target['plan_id'])
    if 'whole_export' in s:
        seq['pending_transfer']['exported_transfer'] = copy.deepcopy(s['whole_export']['plan']['manual_transfers'][index])
    executor._invalidate('waiting_region_transfer', 'human_region_transfer_required')


def binding(executor, p):
    s = executor.state
    require(p.get('attempt_id') == s['attempt_id'] and p.get('generation') == s['generation'],
            'stale_attempt_callback')
    require(p.get('sequence_id') == s['region_sequence']['sequence_id'] and
            p.get('plan_id') == s['execution_plan']['plan_id'], 'sequence_or_plan_confirmation_mismatch')


def dispatch(executor, action, p):
    """Return true only for sequence operations handled in the existing transaction."""
    s = executor.state
    if 'region_sequence' not in s:
        return False
    seq = s['region_sequence']
    status = s['status']
    if action == 'mission.load':
        require(not p, 'load_uses_locally_configured_files_only')
        require(contract.load(executor.run_dir/'region_previews.json') == s['region_bundles'] and
                contract.load(executor.run_dir/'preview.json') == s['region_bundles'][0] and
                contract.load(executor.run_dir/'admission.json') == s['sequence_admission'],
                'reimport_content_changed_new_run_required')
        revalidate(executor)
        if 'whole_export' in s:
            require(contract.load(executor.run_dir/'whole_export.json') == s['whole_export'],
                    'reimport_content_changed_new_run_required')
        return True  # A repeated import never resets progress or starts a region.
    if action in ('mission.start', 'mission.resume'):
        require(status in (('loaded',) if action == 'mission.start' else ('paused', 'stopped')),
                'invalid_start_resume_state')
        revalidate(executor)
        if action == 'mission.start':
            activate(executor, 0)
        elif seq['pending_transfer']:
            require(p.get('confirmed_start_node') == seq['pending_transfer']['from_node'],
                    'resume_requires_confirmed_source_exit')
            executor._invalidate('waiting_region_transfer', 'human_region_transfer_required')
        else:
            segment = executor._segment()
            expected = segment['from_node'] if segment else s['execution_plan']['exit_node']
            require(p.get('confirmed_start_node') == expected, 'resume_requires_confirmed_start_node')
            require(s['execution_plan']['complete'], 'exported_region_path_remains_blocked')
            seq['resume_node'] = expected
            executor._invalidate('waiting_ready', 'fresh_synthetic_readiness_required')
        return True
    if action == 'mission.confirm_transfer':
        binding(executor, p)
        require(status == 'waiting_region_transfer' and seq['pending_transfer'], 'not_waiting_for_region_transfer')
        revalidate(executor)
        pending = seq['pending_transfer']
        require(p.get('node') == pending['target_entry'] and p.get('target_region') == pending['to_region'] and
                p.get('target_plan_id') == pending['target_plan_id'], 'wrong_region_entry_or_subplan')
        require(p.get('human_confirmed') is True and p.get('cable_clear') is True and
                p.get('probe_clear') is True and contract.label(p.get('operator_id')),
                'transfer_confirmation_incomplete')
        ref = executor._evidence_ref(p.get('evidence_ref'))
        event(executor, 'region_transfer_accepted', f'transfer:{seq["active_index"]}',
              **pending, operator_id=p['operator_id'], evidence_ref=ref)
        activate(executor, seq['active_index'] + 1)
        return True
    if action != 'mission.shadow_step':
        return False
    require(executor.policy.get('synthetic_walkthrough') is True and executor.policy['mode'] == 'shadow',
            'synthetic_shadow_only')
    binding(executor, p)
    require(status in ('waiting_ready', 'manual_transfer', 'returning_exit', 'confirm_target'),
            'shadow_step_not_ready')
    revalidate(executor)
    ref = executor._evidence_ref(p.get('evidence_ref'))
    evidence = contract.load(executor.run_dir/'records'/ref['source_ref'])
    require(evidence.get('origin') == 'synthetic_fixture' and evidence.get('source_kind') == 'test_injection' and
            evidence.get('attempt_id') == s['attempt_id'] and evidence.get('generation') == s['generation'],
            'synthetic_readiness_binding')
    stamp = evidence.get('observed_wall_time')
    require(isinstance(stamp, (int, float)) and math.isfinite(stamp) and
            0 <= executor.wall()-stamp <= executor.policy['freshness_s'], 'shadow_readiness_expired')
    require(evidence.get('ready') is True, 'shadow_readiness_unavailable')
    segment = executor._segment()
    if status == 'waiting_ready':
        node = seq.get('resume_node', s['execution_plan']['start_node'])
        require(p.get('node') == node and evidence.get('node') == node, 'shadow_ready_entry_mismatch')
        s['confirmed_node'] = node
        seq.pop('resume_node', None)
        event(executor, 'shadow_readiness_checked', f'ready:{s["attempt_id"]}:{s["generation"]}', evidence_ref=ref)
    else:
        require(segment and p.get('segment_id') == segment['segment_id'] and
                p.get('node') == segment['to_node'] and evidence.get('node') == segment['to_node'],
                'shadow_segment_or_exit_mismatch')
        event(executor, 'shadow_segment_completed', f'segment:{seq["active_index"]}:{s["segment_index"]}',
              region_id=s['execution_plan']['region_id'], segment_id=segment['segment_id'], evidence_ref=ref)
        if segment['kind'] == 'detection':
            for i, interval in enumerate(segment['required_intervals_m']):
                s['ledger'].setdefault('pending_reviews', []).append(dict(
                    event_id=f'shadow:{seq["active_index"]}:{s["segment_index"]}:{i}',
                    kind='pending_scan', task_id=segment['task_id'], interval_m=interval,
                    origin='synthetic_fixture', source_kind='test_injection', evidence_ref=ref,
                    attempt_id=s['attempt_id'], generation=s['generation']))
        s['confirmed_node'] = segment['to_node']
        s['segment_index'] += 1
    executor._advance()
    return True


def snapshot(executor):
    s = executor.state
    seq = copy.deepcopy(s['region_sequence'])
    rows = []
    for bundle in s['region_bundles']:
        p = bundle['plan']
        region_edges = {e['edge_id'] for e in bundle['map']['connections']
                        if bundle['map']['nodes'][e['from']]['region_id'] == p['region_id']}
        total = sum(b-a for t in p['tasks'] for a, b in (t.get('remaining_intervals_m') or []))
        planned = sum(b-a for seg in p['segments'] if seg['kind'] == 'detection'
                      for a, b in seg['required_intervals_m'])
        rows.append(dict(region_id=p['region_id'], plan_id=p['plan_id'], map_version=p['map_version'],
                         entry_node=p['start_node'], exit_node=p.get('exit_node'),
                         planned_m=planned, requested_m=total, complete=p['complete'],
                         blocked_edges=[e for e in p['edge_validation'] if not e['valid'] and e['edge_id'] in region_edges],
                         blocked_tasks=[dict(task_id=t['task_id'], remaining_intervals_m=t['remaining_intervals_m'],
                                             reasons=t['blocking_reasons']) for t in p['tasks'] if t['blocking_reasons']]))
    seq.update(regions=rows, planned_m=sum(r['planned_m'] for r in rows),
               requested_m=sum(r['requested_m'] for r in rows),
               whole_plan_id=None, formal_export_verified=False, origin='synthetic_fixture',
               execution_events=copy.deepcopy(s['ledger'].get('execution_events', [])),
               real_valid_detection_added_m=0.0)
    if 'whole_export' in s:
        export = s['whole_export']
        seq.update(whole_plan_id=export['plan']['plan_id'], formal_export_verified=True,
                   input_provenance=copy.deepcopy(export['provenance']),
                   blocked_m=export['plan']['coverage']['blocked_length_m'])
    return seq
