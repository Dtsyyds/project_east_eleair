"""Deterministic local body positions; no real calibration or quality claims."""
import copy
import json
import pytest
from test_mission_execution import Harness
from test_mission_evidence import reference, review
from inspection_runtime.mission_execution import file_sha, MissionExecutor


@pytest.fixture
def h(tmp_path):
    h=Harness(tmp_path,'shadow');h.command('load');h.command('start')
    ref=reference(h)
    g=dict(schema_version='single_weld_metric_v1', weld_id='W-L1',geometry_version='synthetic-v1',frame_id='local-test',
           source_ref='synthetic measured geometry fixture',session_id='test-session',input_reference='body',output_reference='body',
           unit='m',origin='synthetic_fixture',start_m=[0,0,0],end_m=[3,0,0],
           reference_relation=dict(verified=True,evidence_ref=ref,offset_in_input_m=[0,0,0]),
           limits=dict(lateral_m=.1,max_gap_s=.4,max_speed_mps=1.,jump_allowance_m=.01,freshness_s=.5),
           limit_basis='Synthetic 10Hz 0.1m steps, max speed 1m/s; not measured sensor accuracy',ambiguous_intervals_m=[])
    (h.path/'records/geometry.json').write_text(json.dumps(g));h.geometry=g
    h.geo=dict(source_ref='geometry.json',sha256=file_sha(h.path/'records/geometry.json'))
    bind(h);h.stamp=1000000000
    yield h
    h.e.close()


def bind(h):
    h.command('bind_target',**review(h,source_kind='manual',operator_id='synthetic-operator',weld_id='W-L1',selection_id='test-selection',geometry_ref=h.geo))


def sample(h,x,**updates):
    h.stamp+=100000000;h.mono+=.1
    p=dict(reason='synthetic position',session_id='test-session',evidence_ref=reference(h),geometry_ref=h.geo,
           source_kind='test_injection',source_stamp_ns=h.stamp,replay_cursor_ns=h.stamp,weld_id='W-L1',
           frame_id='local-test',input_reference='body',pose_valid=True,validity_evidence=reference(h),
           association_unambiguous=True,position_xyz_m=[x,0,0])
    p.update(updates)
    return h.command('metric_progress',**p)


def test_forward_reverse_quality_unknown_and_restart(h):
    sample(h,0);sample(h,.1);s=sample(h,0)
    assert s['metric_progress']['direction']=='reverse' and s['metric_progress']['position_m']==0
    assert s['progress']['W-L1']['traversed_intervals_m']==[[0,.1]]
    assert not s['progress']['W-L1']['valid_intervals_m'] and not s['inspection_complete']
    old=h.e.state['generation'];h.command('pause')
    assert not h.command('status')['metric_progress']['valid']
    with pytest.raises(ValueError,match='stale_attempt'):sample(h,.1,generation=old)
    h.command('resume',confirmed_start_node='w1-in');bind(h)
    assert sample(h,.2)['metric_progress']['interval_m'] is None
    ledger=copy.deepcopy(h.e.state['ledger']);h.e.close()
    h.e=MissionExecutor(h.path,h.policy,clock=lambda:h.mono,wall=lambda:h.wall)
    assert h.e.state['ledger']==ledger and not h.command('status')['metric_progress']['valid']


@pytest.mark.parametrize('updates,reason',[
 ({'position_xyz_m':[.1,.2,0]},'lateral_deviation'),
 ({'pose_valid':False},'pose_validity_evidence_missing'),
 ({'association_unambiguous':False},'wrong_or_ambiguous_target'),
 ({'weld_id':'W-L2'},'wrong_or_ambiguous_target'),
 ({'frame_id':'map'},'coordinate_or_reference_mismatch'),
 ({'replay_cursor_ns':9000000000},'source_expired_or_future'),
 ({'session_id':'another'},'session_mismatch'),
 ({'source_stamp_ns':1},'source_expired_or_future'),
])
def test_invalid_breaks_coverage(h,updates,reason):
    sample(h,0);s=sample(h,.1,**updates);assert s['metric_progress']['reason']==reason
    s=sample(h,.2);assert s['metric_progress']['interval_m'] is None
    assert not s['progress']['W-L1']['traversed_intervals_m']


def update_geometry(h,**updates):
    h.geometry.update(updates);(h.path/'records/geometry.json').write_text(json.dumps(h.geometry))
    h.geo['sha256']=file_sha(h.path/'records/geometry.json')


def test_jump_gap_old_source_and_timeout(h):
    sample(h,0);assert sample(h,2)['metric_progress']['reason']=='pose_jump'
    assert sample(h,.2)['metric_progress']['interval_m'] is None
    h.stamp+=500000000;assert sample(h,.3)['metric_progress']['reason']=='time_gap'
    bind(h);sample(h,.4)
    assert sample(h,.4,source_stamp_ns=h.stamp,replay_cursor_ns=h.stamp)['metric_progress']['reason']=='duplicate_or_old_source'
    h.mono+=1;assert not h.command('status')['metric_progress']['valid']


def test_crossing_geometry_change_and_transform(h):
    sample(h,0);update_geometry(h,geometry_version='v2',ambiguous_intervals_m=[[.04,.06]])
    assert not sample(h,.1)['metric_progress']['valid']
    assert not sample(h,.1)['metric_progress']['valid']
    bind(h);sample(h,0)
    assert sample(h,.1)['metric_progress']['reason']=='crossing_association_ambiguous'
    update_geometry(h,reference_relation=dict(verified=False));bind(h)
    assert sample(h,.1)['metric_progress']['reason']=='reference_transform_unverified'


def test_imu_lever_arm_rotation(h):
    update_geometry(h,input_reference='imu',reference_relation=dict(verified=True,evidence_ref=reference(h),offset_in_input_m=[.2,0,0]))
    bind(h)
    s=sample(h,.5,input_reference='imu',orientation_xyzw=[0,0,1,0])
    assert s['metric_progress']['position_m']==pytest.approx(.3)
    assert s['metric_progress']['reference_point']=='body'
    assert not sample(h,.5,input_reference='imu')['metric_progress']['valid']


def test_cancel_rejects_late_progress(h):
    sample(h,0);g=h.e.state['generation'];h.command('cancel')
    with pytest.raises(ValueError,match='stale_attempt'):sample(h,.1,generation=g)


def test_geometry_intervals_never_merge_and_rebind_breaks(h):
    sample(h,0);sample(h,.1)
    update_geometry(h,geometry_version='v-new');bind(h)
    sample(h,.2);s=sample(h,.3)
    assert s['progress']['W-L1']['traversed_intervals_m']==[[.2,.3]]
    assert len(s['progress']['W-L1']['traversed_by_geometry'])==2
    h.mono+=.01;bind(h)
    assert sample(h,.4)['metric_progress']['interval_m'] is None


def test_unsupported_geometry_and_units(h):
    update_geometry(h,unit='mm');bind(h)
    with pytest.raises(ValueError,match='unit_required'):sample(h,0)
    update_geometry(h,unit='m',schema_version='future');bind(h)
    with pytest.raises(ValueError,match='geometry_schema'):sample(h,0)


def test_takeover_invalidates_current_metric(h):
    from test_mission_evidence import evidence
    sample(h,0);g=h.e.state['generation']
    h.command('interface',**evidence(h,chassis_owner=1))
    assert not h.command('status')['metric_progress']['valid']
    with pytest.raises(ValueError,match='stale_attempt'):sample(h,.1,generation=g)
