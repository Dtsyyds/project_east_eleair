"""Formal B contracts and formal C executor; synthetic evidence only."""
import copy
import json
from pathlib import Path
import sys
import time

import pytest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'packages/inspection_runtime/src'))
from inspection_runtime import tank_mission as b
from inspection_runtime.mission_execution import MissionExecutor, file_sha


def make_run(path, mode='mock'):
    m=b.load(ROOT/'config/mission/mission_synthetic.json');c=b.load(ROOT/'config/mission/mission_planner.json');c['enabled']=True
    p=b.plan(m,c,'R-SYN-1')
    bundle=dict(schema_version='tank_mission_preview_v1',map=m,config=c,progress=None,plan=p)
    path.mkdir(exist_ok=True);(path/'records').mkdir(exist_ok=True)
    raw=path/'records'/'synthetic.json';raw.write_text('{"origin":"synthetic_fixture","acquisition":"mock"}')
    policy=b.load(ROOT/'config/mission/execution_offline.json');policy.update(enabled=True,mode=mode)
    admission=dict(schema_version='tank_mission_admission_v1',mission_id='test-mission',preview_sha256=b.digest(bundle),
        issued_at=1,expires_at=10000,mode=mode,physical_execution=False,relationships=m['relationships'],
        dependencies=dict(transit='manual',probe='mock' if mode=='mock' else 'unconnected',quality='synthetic_review' if mode=='mock' else 'unconnected'),
        runtime_files=[dict(path=str(ROOT/'config/d405/round1_a.yaml'),sha256=file_sha(ROOT/'config/d405/round1_a.yaml'))]*2)
    for name,value in [('preview.json',bundle),('admission.json',admission),('policy.json',policy)]:
        (path/name).write_text(json.dumps(value))
    return policy


class Harness:
    def __init__(self,path,mode='mock'):
        self.path=path; self.policy=make_run(path,mode);self.mono=10.;self.wall=100.;self.seq=0;self.rid=0
        self.e=MissionExecutor(path,self.policy,clock=lambda:self.mono,wall=lambda:self.wall)
    def command(self,action,**params):
        self.rid+=1
        if action not in ('load','start','resume','pause','cancel','stop','status'):
            params.setdefault('generation',self.e.state['generation'])
        return self.e.handle(dict(action='mission.'+action,request_id='r'+str(self.rid),client_id='test',parameters=params))
    def observe(self,node=None,**updates):
        self.seq+=1;seg=self.e._segment();p=self.e.state['execution_plan']
        node=node or (seg['from_node'] if seg else p['exit_node'])
        task=self.e._task(seg) if seg and seg['kind']=='detection' else None
        o=dict(origin=self.policy['mode'],sequence=self.seq,source_stamp_ns=1000000000+self.seq,session_id='mock-session',
               pose_sz_yaw=self.e.state['bundle']['map']['nodes'][node]['pose_sz_yaw'],authority_valid=True,pose_valid=True,
               acquisition_ready=True,manual_takeover=False,probe_feedback='mock',probe_clear=True,probe_contact_confirmed=True,
               quality_valid=True,line_valid=True,predicted_only=False,weld_id=task['weld_id'] if task else None,selection_id='mock-selection')
        o.update(updates);return self.command('observe',observation=o)
    def scan(self):
        self.command('load');self.command('start');self.observe(self.e.state['execution_plan']['start_node'])
        while self.e.state['status']=='manual_transfer':
            s=self.e._segment();self.observe(s['to_node'])
            self.command('confirm_transfer',node=s['to_node'],human_confirmed=True,cable_clear=True)
        self.observe();self.command('confirm_target',selection_id='mock-selection',human_confirmed=True)
    def quality(self,span=None,ident=None,kind='valid_scan'):
        seg=self.e._segment()
        event=dict(event_id=ident or 'quality-'+str(self.rid),kind=kind,task_id=seg['task_id'],
            interval_m=span or seg['scan_interval_m'],reason='synthetic reviewed acquisition',
            quality=dict(target_confirmed=True,pose_valid=True,probe_contact_confirmed=True,acquisition_valid=True,
                         review_approved=True,predicate_ref='synthetic:quality-v1'),
            record_refs=[dict(run_id='synthetic',session_id='mock-session',source_ref='synthetic.json',sha256=file_sha(self.path/'records/synthetic.json'),
                             origin='synthetic_fixture',source_start_ns=1,source_end_ns=2)])
        return self.command('quality',event=event)


@pytest.fixture
def h(tmp_path):
    h=Harness(tmp_path);yield h;h.e.close()


def test_complete_three_welds_manual_target_scan_quality_exit(h):
    h.command('load');h.command('start');h.observe(h.e.state['execution_plan']['start_node'])
    scans=[]
    while h.e.state['status']!='completed':
        seg=h.e._segment();status=h.e.state['status']
        if status in ('manual_transfer','returning_exit'):
            h.observe(seg['to_node']);h.command('confirm_transfer',node=seg['to_node'],human_confirmed=True,cable_clear=True)
        elif status=='confirm_target':
            h.observe();h.command('confirm_target',selection_id='mock-selection',human_confirmed=True)
        elif status=='scanning':
            scans.append(seg['task_id']);h.quality();h.observe(seg['to_node']);h.command('finish_segment')
        else: pytest.fail(status)
    assert scans==['W-L1','W-L2','W-R1']
    assert h.e.snapshot()['inspection_complete'] and not h.e.snapshot()['physical_execution']
    assert h.e.state['confirmed_node']=='exit'
    assert all(not i['dispatched'] for i in h.e.state['intents'])
    assert [t['status'] for t in h.e.state['transitions']].count('verify_segment')==3


@pytest.mark.parametrize('fault,reason',[
    ({'line_valid':False},'line_lost_or_predicted'),({'predicted_only':True},'line_lost_or_predicted'),
    ({'pose_valid':False},'pose_valid_unavailable'),({'authority_valid':False},'authority_valid_unavailable'),
    ({'manual_takeover':True},'manual_takeover'),({'quality_valid':False},'acquisition_quality_insufficient'),
    ({'probe_feedback':'unconnected'},'probe_feedback_unconnected'),({'probe_contact_confirmed':False},'probe_contact_unconfirmed'),
    ({'weld_id':'another-weld'},'target_identity_lost'),({'pose_sz_yaw':[9,9,0]},'target_position_mismatch')])
def test_fault_stops_immediately_and_invalidates_callbacks(h,fault,reason):
    h.scan();generation=h.e.state['generation'];h.observe(**fault)
    assert h.e.state['status']=='paused' and h.e.state['reason']==reason
    assert h.e.state['generation']!=generation and h.e.state['intents'][-1]['action']=='stop_inhibit'
    with pytest.raises(ValueError,match='stale_attempt_callback'):
        h.command('finish_segment',generation=generation)
    assert not h.e.snapshot()['inspection_complete']


def test_monotonic_watchdog_not_historical_wall_time(h):
    h.scan();h.mono+=.51;h.e.tick()
    assert h.e.state['reason']=='observation_timeout'


def test_expiry_while_scanning_inhibits(h):
    h.scan();h.wall=10001;h.e.tick()
    assert h.e.state['status']=='paused' and h.e.state['reason']=='plan_expired'


def test_quality_reference_hash_and_traversal_are_rejected(h):
    h.scan()
    event=dict(event_id='bad',kind='valid_scan',task_id=h.e._segment()['task_id'],record_refs=[
        dict(source_ref='../admission.json',sha256='0'*64,session_id='mock-session')])
    with pytest.raises(ValueError,match='raw_record_path_invalid'):h.command('quality',event=event)
    event['record_refs'][0]['source_ref']='synthetic.json'
    with pytest.raises(ValueError,match='raw_record_hash'):h.command('quality',event=event)
    assert not h.e.state['ledger']['events']


def test_pause_resume_overlap_keeps_holes_and_revalidates(h):
    h.scan();h.quality([0,1]);h.quality([2,3]);ledger=copy.deepcopy(h.e.state['ledger'])
    node=h.e._segment()['from_node'];old=h.e.state['generation'];h.command('pause')
    with pytest.raises(ValueError,match='resume_requires_confirmed_start_node'):h.command('resume')
    h.command('resume',confirmed_start_node=node)
    assert h.e.state['status']=='waiting_ready' and h.e.state['ledger']==ledger
    assert h.e._segment()['resume_intervals_m']==[[.91,2]]
    with pytest.raises(ValueError,match='stale_attempt_callback'):h.command('confirm_target',generation=old)
    h.observe(node);assert h.e.state['status']=='confirm_target'


def test_restart_retains_progress_and_requires_fresh_confirmation(h):
    h.scan();h.quality([0,1]);old=h.e.state['generation'];saved=copy.deepcopy(h.e.state['ledger']);h.e.close()
    h.e=MissionExecutor(h.path,h.policy,clock=lambda:h.mono,wall=lambda:h.wall)
    assert h.e.state['status']=='paused' and h.e.state['ledger']==saved and h.e.state['generation']!=old
    assert h.e.latest is None


def test_single_owner_and_cancel_terminal(h):
    with pytest.raises(ValueError,match='mission_owner_already_running'):MissionExecutor(h.path,h.policy)
    h.scan();h.command('cancel');h.command('stop')
    assert h.e.state['status']=='cancelled'
    with pytest.raises(ValueError):h.command('resume',confirmed_start_node='entry')


def test_duplicate_request_payload_conflict_and_foreign_owner(h):
    r=dict(action='mission.load',request_id='id',client_id='test',parameters={})
    h.e.handle(r);assert h.e.handle(r)['duplicate']
    with pytest.raises(ValueError,match='request_id_payload_conflict'):h.e.handle(dict(r,action='mission.start'))
    with pytest.raises(ValueError,match='different_owner'):h.e.handle(dict(r,request_id='other',client_id='other'))


def test_duplicate_quality_id_not_counted_twice(h):
    h.scan();h.quality([0,1],ident='once');h.mono+=.1;h.quality([0,1],ident='once')
    assert len(h.e.state['ledger']['events'])==1
    with pytest.raises(ValueError,match='event_id_payload_conflict'):h.quality([0,2],ident='once')


def test_no_quality_never_marks_travel_complete(h):
    h.scan();h.observe(h.e._segment()['to_node']);h.command('finish_segment')
    assert h.e.state['status']=='paused' and h.e.state['reason']=='scan_quality_intervals_incomplete'
    assert not h.e.snapshot()['inspection_complete']


def test_wrong_target_and_direction_rejected(h):
    h.command('load');h.command('start');h.observe('entry')
    while h.e.state['status']=='manual_transfer':
        seg=h.e._segment();h.observe(seg['to_node']);h.command('confirm_transfer',node=seg['to_node'],human_confirmed=True,cable_clear=True)
    h.observe(weld_id='any-centerline')
    with pytest.raises(ValueError,match='expected_weld_not_confirmed'):h.command('confirm_target',selection_id='mock-selection',human_confirmed=True)
    h.observe(pose_sz_yaw=[2,2,0])
    with pytest.raises(ValueError,match='pose_or_direction'):h.command('confirm_target',selection_id='mock-selection',human_confirmed=True)


def test_rescan_deducts_valid_intervals(h):
    h.scan();h.quality([0,2]);h.quality([1,2],kind='rescan_required')
    row=h.e.snapshot()['progress']['W-L1']
    assert row['valid_intervals_m']==[[0,1]] and row['rescan_intervals_m']==[[1,2]]
    assert h.e.state['status']=='paused'


@pytest.mark.parametrize('change,reason',[
    (lambda b:b['plan'].update(plan_id='wrong'),'plan_content_or_id_mismatch'),
    (lambda b:b['map'].update(map_version='wrong'),'plan_content_or_id_mismatch'),
    (lambda b:b['map'].update(coordinate_system='XY'),'plan_content_or_id_mismatch'),
    (lambda b:b['plan'].update(schema_version='v9'),'plan_schema_incompatible'),
    (lambda b:b['map']['tasks'][0].update(type='thickness_point'),'plan_content_or_id_mismatch')])
def test_tampered_B_plan_cannot_be_loaded(h,change,reason):
    p=h.path/'preview.json';value=b.load(p);change(value);p.write_text(json.dumps(value))
    with pytest.raises(ValueError,match=reason):h.command('load')
    assert h.e.state['status']=='idle'


def test_expired_and_wrong_runtime_hash_rejected(h):
    p=h.path/'admission.json';a=b.load(p);a['expires_at']=1;p.write_text(json.dumps(a))
    with pytest.raises(ValueError,match='expired'):h.command('load')
    a['expires_at']=10000;a['runtime_files'][0]['sha256']='0'*64;p.write_text(json.dumps(a))
    with pytest.raises(ValueError,match='runtime_model_or_configuration_changed'):h.command('load')


def test_shadow_stays_blocked_without_real_calibration_and_probe(tmp_path):
    h=Harness(tmp_path,'shadow')
    try:
        h.command('load');h.command('start');h.observe('entry')
        assert h.e.state['reason']=='calibration_unverified'
        assert not any(i['action']=='tracking_enable' for i in h.e.state['intents'])
    finally:h.e.close()


def test_passive_tracking_bounded_and_does_not_modify_scan_progress(tmp_path):
    h=Harness(tmp_path,'shadow')
    try:
        h.command('load');disk=(tmp_path/'execution.json').read_bytes()
        for i in range(150):
            value=dict(source=dict(image_stamp_ns=str(i+1),source=dict(session='saved-session')),
                       valid_2d=True,predicted_only=False,metric_valid=False,state='VISION_2D')
            before=copy.deepcopy(value)
            h.command('tracking',result=value)
            assert value==before
        assert len(h.e.telemetry_requests)==128
        assert (tmp_path/'execution.json').read_bytes()==disk
        state=h.e.snapshot()
        assert state['tracking_shadow']['line_measured']
        assert not state['tracking_shadow']['target_identity_confirmed'] and not state['inspection_complete']
        assert all(not p['valid_intervals_m'] for p in state['progress'].values())
    finally:h.e.close()


def test_operations_default_off_and_opt_in_dispatch(h):
    import yaml
    from inspection_runtime.operations import Operations
    config=yaml.safe_load((ROOT/'config/communication/system.yaml').read_text());config['data_root']=str(h.path)
    events=[];ops=Operations(config,events.append,lambda:{})
    try:
        assert not any(x.startswith('mission.') for x in ops.snapshot()['capabilities']['operations'])
        ops.handle(dict(action='mission.load',request_id='r',client_id='test'))
        assert events[-1]['payload']['status']=='failed'
    finally:ops.close()
    config['mission_execution']={'enabled':True}
    ops=Operations(config,events.append,lambda:{},mission_executor=h.e)
    try:
        ops.handle(dict(action='mission.load',request_id='load',client_id='test'))
        assert events[-1]['payload']['mission']['status']=='loaded'
        assert 'mission.status' in ops.snapshot()['capabilities']['operations']
        assert ops.snapshot()['task']['status']=='idle'
    finally:ops.close()
