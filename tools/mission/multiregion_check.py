#!/usr/bin/env python3
"""Process/restart acceptance of explicit server originals in isolated shadow mode.

Local generated fixtures require --local-fixtures; they never claim delivery acceptance.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid

from execute import ROOT, contract, prepare, send, file_sha, atomic_json, runtime_dir


def fixture(out, closed=False):
    out.mkdir(parents=True, exist_ok=False)
    m = contract.load(ROOT/'config/mission/mission_synthetic.json')
    c = contract.load(ROOT/'config/mission/mission_planner.json')
    c['enabled'] = True
    m.update(map_version='synthetic-two-regions-' + ('closed' if closed else 'open'),
             source_ref='synthetic:local-sequence-test-not-server-delivery',
             regions=[], nodes={}, tasks=[], connections=[])
    c['map_version'] = m['map_version']
    for name, x, length, bounds in [('A', 2., 1.8, [0., 0., 6., 10.]),
                                     ('B', 8., 1.2, [6., 0., 12., 10.])]:
        region = 'R-SYN-' + name
        floor = name + '-floor'
        m['regions'].append(dict(region_id=region, bounds_sz_m=bounds, entry_node=name+'-entry',
            exit_nodes=[name+'-exit', name+'-entry'], zones=[dict(zone_id=floor, state='traversable',
            bounds_sz_m=bounds, source_ref='synthetic:permission',
            evidence=dict(status='synthetic', source_ref='synthetic:fixture'))]))
        for node, y in [('entry', 1.), ('scan-in', 2.), ('scan-out', 2.+length), ('exit', 3.+length)]:
            m['nodes'][name+'-'+node] = dict(region_id=region, pose_sz_yaw=[x,y,math.pi/2])
        def line(a, b):
            return [dict(kind='line', start=m['nodes'][a]['pose_sz_yaw'][:2],
                         end=m['nodes'][b]['pose_sz_yaw'][:2])]
        m['tasks'].append(dict(task_id=name+'-weld', weld_id=name+'-weld', plate_id='P-SYN-1',
            region_id=region, type='weld_scan', kind='longitudinal', **{'from':name+'-scan-in','to':name+'-scan-out'},
            path=line(name+'-scan-in',name+'-scan-out'), length_m=length, scan_interval_m=[0.,length],
            allowed_directions=['forward'], source_ref='synthetic:designed-weld'))
        for edge, a, b in [('approach','entry','scan-in'),('exit-path','scan-out','exit')]:
            m['connections'].append(dict(edge_id=name+'-'+edge, **{'from':name+'-'+a,'to':name+'-'+b},
                path=line(name+'-'+a,name+'-'+b), permitted=not(closed and name=='B' and edge=='approach'),
                corridor_ids=[floor], crosses_cut=False, source_ref='synthetic:explicit-corridor'))
    paths=[]
    for region in ('R-SYN-A', 'R-SYN-B'):
        p=contract.plan(m,c,region)
        bundle=dict(schema_version='tank_mission_preview_v1', map=m, config=c, progress=None, plan=p)
        path=out/(region+'.json');contract.save_new(path,bundle);paths.append(path)
    return paths


def run_case(root, closed=False, whole_plan=None):
    root.mkdir(parents=True, exist_ok=False)
    run=root/'executor'
    if whole_plan:
        prepare(run,None,'shadow',3600,whole_plan=whole_plan)
    else:
        previews=fixture(root/'inputs',closed)
        prepare(run,previews[0],'shadow',3600,previews[1:])
    process=None;logs=[];trace=[];owned=[];failures=[]

    def launch():
        log=(root/f'runner-{len(logs)}.log').open('w');logs.append(log)
        p=subprocess.Popen([sys.executable,str(ROOT/'tools/mission/execute.py'),'serve','--enable','--run',str(run)],
                           stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
        owned.append(p.pid)
        return p

    def command(action, params=None, ident=None, error=None):
        result=send(run,action,params,ident)['payload']
        trace.append(dict(action=action,parameters=params or {},request_id=result.get('request_id'),
                          status=result['status'],error=result.get('error')))
        if error:
            assert result['status']=='failed' and error in result['error'], result
            failures.append(result['error']);return result
        assert result['status']=='completed',result
        return result['mission']

    def bound(state):
        return dict(sequence_id=state['region_sequence']['sequence_id'],plan_id=state['plan_id'],
                    attempt_id=state['attempt_id'],generation=state['generation'])

    def step(state, ready=True, stale=False):
        seq=state['region_sequence'];seg=state['current_segment']
        node=(seq.get('resume_node') or seq['regions'][seq['active_index']]['entry_node']) if state['status']=='waiting_ready' else seg['to_node']
        p=bound(state);p['node']=node
        if state['status']!='waiting_ready':p['segment_id']=seg['segment_id']
        evidence=dict(origin='synthetic_fixture', source_kind='test_injection', ready=ready, node=node,
                      observed_wall_time=time.time()-(10 if stale else 0),
                      attempt_id=state['attempt_id'],generation=state['generation'])
        path=run/'records'/('readiness-'+uuid.uuid4().hex+'.json');atomic_json(path,evidence)
        p['evidence_ref']=dict(source_ref=path.name,sha256=file_sha(path))
        return command('shadow_step',p,error='shadow_readiness_expired' if stale else 'shadow_readiness_unavailable' if not ready else None)

    def confirmation(state):
        pending=state['region_sequence']['pending_transfer']
        p=bound(state)
        p.update(node=pending['target_entry'],target_region=pending['to_region'],target_plan_id=pending['target_plan_id'],
                 human_confirmed=True,cable_clear=True,probe_clear=True,operator_id='synthetic-vector-operator')
        path=run/'records'/('transfer-'+uuid.uuid4().hex+'.json')
        atomic_json(path,dict(origin='synthetic_fixture',scope='synthetic human transfer confirmation',**p))
        p['evidence_ref']=dict(source_ref=path.name,sha256=file_sha(path))
        return p

    def count(state,kind):
        return sum(e['kind']==kind for e in state['region_sequence']['execution_events'])

    def snapshot(stage, state):
        atomic_json(root/(stage+'-status.json'),dict(payload=dict(mission=state)))
        atomic_json(root/(stage+'-checkpoint.json'),contract.load(run/'execution.json'))

    try:
        process=launch();state=command('load');state=command('start')
        for _ in range(15):
            if state['status']=='waiting_region_transfer':break
            state=step(state)
        assert state['status']=='waiting_region_transfer'
        first=contract.load(run/'region_previews.json')[0]['plan']
        for task in first['tasks']:
            assert state['progress'][task['task_id']]['pending_intervals_m']==task['remaining_intervals_m']
        assert all(not v['valid_intervals_m'] for v in state['progress'].values())
        snapshot('before-confirm',state)
        original=copy.deepcopy(state);old_confirm=confirmation(state)
        command('confirm_transfer',dict(old_confirm,node='wrong-entry'),error='wrong_region_entry')
        command('confirm_transfer',dict(old_confirm,plan_id='wrong-plan'),error='sequence_or_plan')
        command('confirm_transfer',dict(old_confirm,sequence_id='wrong-sequence'),error='sequence_or_plan')
        command('confirm_transfer',dict(old_confirm,target_plan_id='wrong-child'),error='wrong_region_entry')
        command('confirm_transfer',dict(old_confirm,attempt_id='old'),error='stale_attempt')
        command('confirm_transfer',dict(old_confirm,generation='old'),error='stale_attempt')
        process.kill();assert process.wait(timeout=10)==-9
        process=launch();state=command('status')
        assert state['status']=='waiting_region_transfer'
        assert state['progress']==original['progress'] and state['attempt_id']!=original['attempt_id']
        assert count(state,'region_started')==1
        snapshot('restart-before-confirm',state)
        assert contract.load(root/'before-confirm-checkpoint.json')['ledger']==contract.load(run/'execution.json')['ledger']
        command('confirm_transfer',old_confirm,error='stale_attempt')
        p=confirmation(state);atomic_json(root/'accepted-confirmation.json',p)
        state=command('confirm_transfer',p,ident='accept-region-transfer')
        assert count(state,'region_transfer_accepted')==1
        assert state['status']==('region_blocked' if closed else 'waiting_ready')
        state=command('confirm_transfer',p,ident='accept-region-transfer')
        assert state['duplicate'] and count(state,'region_transfer_accepted')==1
        command('confirm_transfer',dict(p,node='wrong'),ident='accept-region-transfer',error='request_id_payload_conflict')
        command('confirm_transfer',p,error='stale_attempt')
        accepted=copy.deepcopy(state)
        snapshot('after-confirm',state)
        process.kill();assert process.wait(timeout=10)==-9
        process=launch();state=command('status')
        assert state['status']==('region_blocked' if closed else 'paused')
        assert state['progress']==accepted['progress']
        assert count(state,'region_started')==(1 if closed else 2)
        assert count(state,'region_transfer_accepted')==1
        snapshot('restart-after-confirm',state)
        assert contract.load(root/'after-confirm-checkpoint.json')['ledger']==contract.load(run/'execution.json')['ledger']
        command('confirm_transfer',p,error='stale_attempt')
        command('confirm_transfer',dict(bound(state),node='wrong-entry'),error='not_waiting_for_region_transfer')
        state=command('confirm_transfer',p,ident='accept-region-transfer')
        assert state['duplicate'] and count(state,'region_started')==(1 if closed else 2)
        state=command('load',ident='reimport-new-id')
        assert state['progress']==accepted['progress']
        if closed:
            command('shadow_step',dict(bound(state),node='B-entry'),error='shadow_step_not_ready')
            assert state['region_sequence']['regions'][1]['blocked_tasks']
            if whole_plan:
                row=state['progress']['B-L']
                assert row['blocked_intervals_m']==[[0,1.2]]
                assert row['blocking_reasons']==['no_feasible_connection_scan_and_safe_exit_in_search']
                assert contract.load(run/'execution.json')['ledger']['plan_blockers']['B-L']['blocked_intervals_m']==[[0,1.2]]
        else:
            state=command('resume',dict(confirmed_start_node='B-entry'))
            step(state,ready=False);step(state,stale=True)
            assert command('status')['status']=='waiting_ready'
            for _ in range(15):
                if state['status']=='shadow_completed':break
                state=step(state)
            assert state['status']=='shadow_completed' and not state['inspection_complete']
        final=command('status')
        assert all(not r['valid_intervals_m'] for r in final['progress'].values())
        assert abs(final['region_sequence']['planned_m']-(1.8 if closed else 3.0))<1e-7
        assert final['region_sequence']['requested_m']==3.0
        assert count(final,'region_started')==(1 if closed else 2)
        assert count(final,'region_transfer_accepted')==1
        starts={r['region_id']:sum(e['kind']=='region_started' and e.get('region_id')==r['region_id']
                for e in final['region_sequence']['execution_events']) for r in final['region_sequence']['regions']}
        assert list(starts.values())==[1,0 if closed else 1]
        snapshot('final',final)
        command('stop');assert process.wait(timeout=10)==0
        isolation=[contract.load(p) for p in run.glob('isolation-*.json')]
        assert len(isolation)==3 and all(i['hardware_publishers']==0 and i['network']=='seccomp_denied' for i in isolation)
        result=dict(passed=True,origin='synthetic_fixture',formal_export_verified=bool(whole_plan),
                    scenario='closed' if closed else 'open',planned_m=final['region_sequence']['planned_m'],requested_m=3.0,
                    real_valid_detection_added_m=0.0,transfer_events=1,region_start_events=count(final,'region_started'),
                    restart_before_confirmation=True,restart_after_confirmation=True,owned_pids=owned,
                    owned_processes_stopped=True,expected_rejections=failures,regions=final['region_sequence']['regions'])
        result.update(region_starts=starts,whole_plan_id=final['region_sequence']['whole_plan_id'],
                      input_provenance=final['region_sequence'].get('input_provenance'),
                      blocked_m=final['region_sequence'].get('blocked_m'),
                      restart_snapshots=[str(root/(stage+'-status.json')) for stage in
                          ('before-confirm','restart-before-confirm','after-confirm','restart-after-confirm')])
        atomic_json(root/'result.json',result);atomic_json(root/'commands.json',trace)
        return result
    finally:
        if process and process.poll() is None:
            process.terminate()
            try:process.wait(timeout=10)
            except subprocess.TimeoutExpired:process.kill();process.wait(timeout=5)
        for log in logs:log.close()
        atomic_json(root/'commands.json',trace)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=runtime_dir,required=True)
    parser.add_argument('--open-plan',type=Path)
    parser.add_argument('--closed-plan',type=Path)
    parser.add_argument('--local-fixtures',action='store_true')
    args=parser.parse_args()
    if args.local_fixtures:
        if args.open_plan or args.closed_plan: parser.error('local fixtures and delivered plans are exclusive')
    elif not args.open_plan or not args.closed_plan:
        parser.error('both --open-plan and --closed-plan required; fixture generation is never implicit')
    args.run.mkdir(parents=True,exist_ok=False)
    results=[run_case(args.run/name,closed,plan) for name,closed,plan in
             [('open',False,args.open_plan),('closed',True,args.closed_plan)]]
    atomic_json(args.run/'summary.json',dict(results=results,formal_server_plans='verified' if not args.local_fixtures else 'not_used'))
    print(json.dumps(results,ensure_ascii=False))


if __name__=='__main__':main()
