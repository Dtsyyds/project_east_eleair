"""Read-only real field shapes and deliberately labelled synthetic injections."""
import copy
import pytest
from test_mission_execution import Harness
from inspection_runtime.mission_execution import MissionExecutor, file_sha
from inspection_runtime.mission_evidence import INTERFACES


@pytest.fixture
def h(tmp_path):
    h = Harness(tmp_path, 'shadow'); h.command('load')
    yield h
    h.e.close()


def reference(h):
    return dict(source_ref='synthetic.json', sha256=file_sha(h.path/'records/synthetic.json'))


def evidence(h, channel='authority', stamp=1, **message):
    topic, message_type = INTERFACES[channel]
    m = dict(version=1, chassis_owner=2, stm32_tick_ms=stamp, chassis_return_count=0, remote_rearm_required=False)
    m.update(message)
    return dict(channel=channel, topic=topic, message_type=message_type, message=m,
                source_kind='test_injection', session_id='test-session', source_stamp_ns=stamp,
                evidence_ref=reference(h))


def review(h, **updates):
    p = dict(task_id='W-L1', reason='synthetic quality needs review', session_id='test-session',
             evidence_ref=reference(h), source_kind='test_injection', kind='pending_scan',
             interval_m=[0., 1.], event_id='review1')
    p.update(updates);return p


def test_real_fields_never_imply_pose_quality_or_stop(h):
    h.command('interface', **evidence(h))
    h.command('interface', **evidence(h, 'probe', applied_duty=[100,100], connected=True, feedback_valid=True))
    h.command('interface', **evidence(h, 'chassis', command_stop=True, chassis_feedback_valid=True))
    h.command('interface', **evidence(h, 'recording', status='recording', run_id='source-session'))
    h.command('interface', **evidence(h, 'tracking', observation_valid=True, enabled=True))
    h.command('interface', **evidence(h, 'pose', header={'frame_id':'map'}, pose={'pose':{'position':dict(x=1,y=2,z=3)}}))
    s=h.command('status')['interfaces']
    assert s['authority']['facts']['ros_owner_observed']
    assert all(not s[k]['automatic_execution_ready'] for k in INTERFACES)
    assert s['probe']['facts']['contact_confirmed'] is None
    assert s['recording']['facts']['acquisition_quality_valid'] is None
    assert s['chassis']['facts']['physical_stop_confirmed'] is None
    assert not s['pose']['facts']['surface_pose_available']
    assert not s['tracking']['facts']['target_identity_confirmed']
    assert not h.e.state['inspection_complete']


def test_duplicate_stamps_do_not_refresh_freshness_and_no_live_claim(h):
    p=evidence(h);h.command('interface', **p);h.mono+=1
    with pytest.raises(ValueError, match='duplicate_or_old'):h.command('interface', **p)
    assert not h.command('status')['interfaces']['authority']['fresh']
    p=evidence(h, stamp=2);p['source_kind']='real_time'
    with pytest.raises(ValueError, match='live_transport_not_connected'):h.command('interface', **p)
    p=evidence(h, stamp=2);p['message']['stm32_tick_ms']=1
    with pytest.raises(ValueError, match='source_tick_not_forward'):h.command('interface', **p)


def test_manual_binding_expires_on_pause_takeover_restart(h):
    p=review(h, source_kind='manual', operator_id='operator-test', weld_id='W-L1', selection_id='frame-selection')
    h.command('bind_target', **p)
    assert h.command('status')['interfaces']['target_binding']['fresh']
    generation=h.e.state['generation']
    h.command('interface', **evidence(h,chassis_owner=1))
    assert h.e.state['status']=='paused'
    assert not h.command('status')['interfaces']['target_binding']['current_attempt']
    with pytest.raises(ValueError,match='stale_attempt'):h.command('bind_target',generation=generation,**p)
    h.command('bind_target', **p);h.command('pause')
    assert not h.command('status')['interfaces']['target_binding']['fresh']
    h.command('bind_target', **p);h.e.close()
    h.e=MissionExecutor(h.path,h.policy,clock=lambda:h.mono,wall=lambda:h.wall)
    assert not h.command('status')['interfaces']['target_binding']['current_attempt']


def test_pending_rescan_remain_distinct_and_durable(h):
    p=review(h);h.command('review_interval',**p)
    h.command('review_interval',**p)  # event identity, independent request identity
    h.command('review_interval',**review(h,kind='rescan_required',event_id='rescan1',interval_m=[.4,.6]))
    row=h.command('status')['progress']['W-L1']
    assert row['pending_intervals_m']==[[0.,.4],[.6,1.]]
    assert row['rescan_intervals_m']==[[.4,.6]] and not row['valid_intervals_m']
    assert row['pending_review_count']==1
    with pytest.raises(ValueError,match='cannot_approve'):h.command('review_interval',**review(h,kind='valid_scan'))
    ledger=copy.deepcopy(h.e.state['ledger']);h.e.close()
    h.e=MissionExecutor(h.path,h.policy,clock=lambda:h.mono,wall=lambda:h.wall)
    assert h.e.state['ledger']==ledger and h.command('status')['progress']['W-L1']==row


@pytest.mark.parametrize('change,reason',[
    ({'topic':'/wrong'},'topic_or_type'), ({'evidence_ref':{'source_ref':'../../missing'}},'path_invalid'),
    ({'evidence_ref':{'source_ref':'synthetic.json','sha256':'0'*64}},'hash_mismatch')])
def test_provenance_fail_closed(h,change,reason):
    p=evidence(h);p.update(change)
    with pytest.raises(ValueError,match=reason):h.command('interface',**p)
    assert h.command('status')['interfaces']['authority']['status']=='unconnected'


def test_historical_header_must_match_preserved_source_time(h):
    p=evidence(h);p['source_kind']='historical_replay'
    p['message']['header']={'stamp':{'sec':0,'nanosec':2}}
    with pytest.raises(ValueError,match='source_stamp_mismatch'):h.command('interface',**p)
    p['message']['header']['stamp']['nanosec']=1
    s=h.command('interface',**p)
    assert s['interfaces']['authority']['source_kind']=='historical_replay'
    assert not s['interfaces']['authority']['automatic_execution_ready']


def test_pending_valid_and_rescan_fragments_share_one_ledger(tmp_path):
    h=Harness(tmp_path)
    try:
        h.scan();h.command('review_interval',**review(h));h.quality([0,.4])
        h.command('review_interval',**review(h,kind='rescan_required',event_id='rescan1',interval_m=[.6,.8]))
        row=h.command('status')['progress']['W-L1']
        assert row['valid_intervals_m']==[[0,.4]]
        assert row['pending_intervals_m']==[[.4,.6],[.8,1.]]
        assert row['rescan_intervals_m']==[[.6,.8]]
        assert row['remaining_intervals_m']==[[.4,3.]]
    finally:h.e.close()
