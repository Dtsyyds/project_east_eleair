#!/usr/bin/env python3
"""Kill/restart only a Popen-owned offline executor; verify durable progress."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from execute import prepare,send,contract,file_sha,ROOT


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--preview',type=Path,required=True);a=parser.parse_args();run=a.run.resolve()
    prepare(run,a.preview,'mock',3600)
    raw=run/'records/synthetic.json';contract.save_new(raw,dict(origin='synthetic_fixture',data='restart fixture'))
    process=None;logs=[];steps=[];sequence=0
    def launch():
        log=(run/f'runner-{len(logs)}.log').open('w');logs.append(log)
        p=subprocess.Popen([sys.executable,str(ROOT/'tools/mission/execute.py'),'serve','--enable','--run',str(run)],stdout=log,stderr=subprocess.STDOUT)
        return p
    def command(action,**params):
        response=send(run,action,params)['payload'];assert response['status']=='completed',response
        state=response['mission'];steps.append(dict(action=action,status=state['status']));return state
    bundle=contract.load(run/'preview.json')
    def observe(state,node,**updates):
        nonlocal sequence
        sequence+=1;seg=state['current_segment'];task=next((t for t in bundle['map']['tasks'] if seg and t['task_id']==seg['task_id']),None)
        observation=dict(origin='mock',sequence=sequence,source_stamp_ns=sequence+1000000000,session_id='mock-session',
            pose_sz_yaw=bundle['map']['nodes'][node]['pose_sz_yaw'],authority_valid=True,pose_valid=True,acquisition_ready=True,
            manual_takeover=False,probe_feedback='mock',probe_clear=True,probe_contact_confirmed=True,quality_valid=True,
            line_valid=True,predicted_only=False,weld_id=task['weld_id'] if task else None,selection_id='selected')
        observation.update(updates);return command('observe',generation=state['generation'],observation=observation)
    try:
        process=launch();state=command('load');state=command('start');state=observe(state,bundle['plan']['start_node'])
        while state['status']=='manual_transfer':
            seg=state['current_segment'];state=observe(state,seg['to_node'])
            state=command('confirm_transfer',generation=state['generation'],node=seg['to_node'],human_confirmed=True,cable_clear=True)
        seg=state['current_segment'];state=observe(state,seg['from_node'])
        state=command('confirm_target',generation=state['generation'],selection_id='selected',human_confirmed=True)
        event=dict(event_id='durable-partial',kind='valid_scan',task_id=seg['task_id'],interval_m=[0,1],reason='synthetic partial scan',
            quality=dict(target_confirmed=True,pose_valid=True,probe_contact_confirmed=True,acquisition_valid=True,review_approved=True,predicate_ref='synthetic:quality'),
            record_refs=[dict(origin='synthetic_fixture',run_id=run.name,session_id='mock-session',source_ref=raw.name,
                             sha256=file_sha(raw),source_start_ns=1,source_end_ns=2)])
        state=command('quality',generation=state['generation'],event=event)
        old_generation=state['generation'];old_attempt=state['attempt_id'];before=state['progress']
        process.kill();assert process.wait(timeout=10)==-9
        process=launch();state=command('status')
        assert state['status']=='paused' and state['progress']==before and state['attempt_id']!=old_attempt
        stale=send(run,'finish_segment',dict(generation=old_generation))['payload']
        assert stale['status']=='failed' and stale['error']=='stale_attempt_callback'
        state=command('resume',confirmed_start_node=seg['from_node'])
        assert state['status']=='waiting_ready'
        assert state['current_segment']['resume_intervals_m']==[[.91,3]]
        state=observe(state,seg['from_node']);state=command('confirm_target',generation=state['generation'],selection_id='selected',human_confirmed=True)
        state=command('pause');assert state['progress']==before
        state=command('resume',confirmed_start_node=seg['from_node']);state=observe(state,seg['from_node'],manual_takeover=True)
        assert state['status']=='paused' and state['reason']=='manual_takeover'
        state=command('cancel');assert state['status']=='cancelled' and not state['inspection_complete']
        state=command('stop');assert process.wait(timeout=10)==0
        result=dict(passed=True,origin='synthetic_fixture',steps=steps,hard_kill_restart=True,late_callback_rejected=True,
                    progress_preserved=True,overlap_m=.09,physical_execution=False,owned_processes_stopped=True)
        contract.save_new(run/'process-check-result.json',result);print(json.dumps(result))
    finally:
        if process and process.poll() is None:
            process.terminate()
            try:process.wait(timeout=10)
            except subprocess.TimeoutExpired:process.kill();process.wait(timeout=5)
        for log in logs:log.close()


if __name__=='__main__':main()
