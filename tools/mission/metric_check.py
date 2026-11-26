#!/usr/bin/env python3
"""Synthetic single-weld metric vector over the existing guarded Operations CLI."""
import argparse
import subprocess
import sys
import time
from execute import ROOT, prepare, send, contract, file_sha, runtime_dir


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',type=runtime_dir,required=True)
    p.add_argument('--preview',required=True);a=p.parse_args()
    prepare(a.run,a.preview,'shadow',3600)
    raw=a.run/'records/synthetic.json';contract.save_new(raw,dict(origin='synthetic_fixture',physical_evidence=False))
    ref=dict(source_ref=raw.name,sha256=file_sha(raw))
    g=dict(schema_version='single_weld_metric_v1',weld_id='W-L1',geometry_version='synthetic-d2-v1',
           frame_id='local-test',source_ref='synthetic fixture',session_id='synthetic-d2',input_reference='body',output_reference='body',
           unit='m',origin='synthetic_fixture',start_m=[0,0,0],end_m=[3,0,0],
           reference_relation=dict(verified=True,evidence_ref=ref,offset_in_input_m=[0,0,0]),
           limits=dict(lateral_m=.1,max_gap_s=.4,max_speed_mps=1.,jump_allowance_m=.01,freshness_s=.5),
           limit_basis='Fixed before run: synthetic 10Hz, 0.1m steps; not sensor accuracy acceptance',ambiguous_intervals_m=[])
    gp=a.run/'records/geometry.json';contract.save_new(gp,g);gr=dict(source_ref=gp.name,sha256=file_sha(gp))
    process=None;measurements=[];states=[]
    def command(action,**params):
        t=time.monotonic();payload=send(a.run,action,params)['payload'];measurements.append((time.monotonic()-t)*1000)
        assert payload['status']=='completed',payload
        return payload['mission']
    with (a.run/'runner.log').open('w') as log:
        try:
            process=subprocess.Popen([sys.executable,str(ROOT/'tools/mission/execute.py'),'serve','--enable','--run',str(a.run)],stdout=log,stderr=subprocess.STDOUT)
            command('load');s=command('start')
            base=dict(generation=s['generation'],reason='synthetic D2 check',session_id='synthetic-d2',evidence_ref=ref)
            s=command('bind_target',**base,task_id='W-L1',weld_id='W-L1',selection_id='synthetic-selection',source_kind='manual',operator_id='test-operator',geometry_ref=gr)
            for i,xyz in enumerate(([0,0,0],[.1,0,0],[0,0,0],[.1,.2,0],[.2,0,0],[.3,0,0])):
                stamp=1000000000+i*100000000
                s=command('metric_progress',**base,geometry_ref=gr,source_kind='test_injection',source_stamp_ns=stamp,replay_cursor_ns=stamp,
                          weld_id='W-L1',frame_id='local-test',input_reference='body',pose_valid=True,validity_evidence=ref,
                          association_unambiguous=True,position_xyz_m=xyz)
                states.append(s['metric_progress'])
            assert states[2]['direction']=='reverse' and states[3]['reason']=='lateral_deviation'
            assert states[4]['interval_m'] is None
            assert s['progress']['W-L1']['traversed_intervals_m']==[[0,.1],[.2,.3]]
            assert not s['inspection_complete'] and not s['progress']['W-L1']['valid_intervals_m']
            command('pause');stale=send(a.run,'metric_progress',base)['payload'];assert stale['error']=='stale_attempt_callback'
            command('cancel');s=command('stop');assert process.wait(timeout=10)==0
            contract.save_new(a.run/'metric-result.json',dict(passed=True,source='synthetic_fixture',physical_execution=False,states=states,
                final=s,mailbox_roundtrip_ms=measurements,performance_acceptance=False,owned_process_stopped=True))
            print('D2 synthetic metric Operations vector passed')
        finally:
            if process and process.poll() is None:
                process.terminate()
                try:process.wait(timeout=10)
                except subprocess.TimeoutExpired:process.kill();process.wait(timeout=5)

if __name__=='__main__':main()
