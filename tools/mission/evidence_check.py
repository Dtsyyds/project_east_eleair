#!/usr/bin/env python3
"""Explicit injected evidence vector through the guarded Operations mailbox."""
import argparse
from pathlib import Path
import subprocess
import sys

from execute import ROOT,prepare,send,contract,file_sha,runtime_dir
from inspection_runtime.mission_evidence import INTERFACES


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',type=runtime_dir,required=True)
    p.add_argument('--preview',type=Path,required=True);a=p.parse_args()
    prepare(a.run,a.preview,'shadow',3600)
    raw=a.run/'records/test-injection.json'
    contract.save_new(raw,dict(origin='test_injection',physical_evidence=False,description='D1 offline interface fixture'))
    ref=dict(source_ref=raw.name,sha256=file_sha(raw));process=None;logs=[];steps=[]
    def launch():
        stream=(a.run/f'runner-{len(logs)}.log').open('w');logs.append(stream)
        return subprocess.Popen([sys.executable,str(ROOT/'tools/mission/execute.py'),'serve','--enable','--run',str(a.run)],
                                stdout=stream,stderr=subprocess.STDOUT)
    def command(action,**params):
        payload=send(a.run,action,params)['payload'];assert payload['status']=='completed',payload
        s=payload['mission'];steps.append(dict(action=action,status=s['status'],generation=s['generation']))
        return s
    try:
        process=launch();s=command('load');s=command('start')
        params=dict(generation=s['generation'],task_id='W-L1',weld_id='W-L1',selection_id='test-image-candidate',
                    source_kind='manual',operator_id='offline-test-operator',reason='explicit synthetic operator assertion',
                    session_id='fixture-not-a-real-recording',evidence_ref=ref)
        s=command('bind_target',**params)
        assert s['interfaces']['target_binding']['source_kind']=='manual'
        pending=dict(generation=s['generation'],task_id='W-L1',source_kind='test_injection',session_id=params['session_id'],
                     evidence_ref=ref,event_id='pending1',kind='pending_scan',interval_m=[0,1],reason='quality unavailable')
        s=command('review_interval',**pending)
        old_generation=s['generation'];old_attempt=s['attempt_id'];progress=s['progress']
        process.kill();assert process.wait(timeout=10)==-9
        process=launch();s=command('status')
        assert s['attempt_id']!=old_attempt and s['progress']==progress
        assert not s['interfaces']['target_binding']['current_attempt']
        stale=send(a.run,'bind_target',params)['payload']
        assert stale['status']=='failed' and stale['error']=='stale_attempt_callback'
        s=command('resume',confirmed_start_node='entry')
        topic,message_type=INTERFACES['authority']
        s=command('interface',generation=s['generation'],channel='authority',topic=topic,message_type=message_type,
                  source_kind='test_injection',session_id=params['session_id'],source_stamp_ns=1,evidence_ref=ref,
                  message=dict(version=1,chassis_owner=1,stm32_tick_ms=1,chassis_return_count=0,remote_rearm_required=True))
        assert s['status']=='paused' and not s['inspection_complete']
        s=command('review_interval',**dict(pending,generation=s['generation'],event_id='rescan1',kind='rescan_required',interval_m=[.4,.6]))
        assert s['progress']['W-L1']['pending_intervals_m']==[[0,.4],[.6,1]]
        assert s['progress']['W-L1']['rescan_intervals_m']==[[.4,.6]]
        assert not s['progress']['W-L1']['valid_intervals_m']
        s=command('cancel');s=command('stop');assert process.wait(timeout=10)==0
        contract.save_new(a.run/'evidence-check-result.json',dict(passed=True,source_kind='test_injection',
            physical_execution=False,steps=steps,old_generation_rejected=True,pending_survived_hard_restart=True,
            old_manual_binding_invalid=True,quality_not_approved=True,final=s,owned_process_stopped=True))
        print('D1 Operations evidence vector passed; synthetic injection only')
    finally:
        if process and process.poll() is None:
            process.terminate()
            try:process.wait(timeout=10)
            except subprocess.TimeoutExpired:process.kill();process.wait(timeout=5)
        for stream in logs:stream.close()


if __name__=='__main__':main()
