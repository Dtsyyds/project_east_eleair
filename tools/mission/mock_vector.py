#!/usr/bin/env python3
"""Explicit synthetic input vector for the formal Operations mission executor."""
import argparse
import json
from pathlib import Path
import time

from execute import send, contract, file_sha


def run_vector(run):
    if contract.load(run/'policy.json')['mode'] != 'mock': raise ValueError('mock_vector_requires_mock_run')
    raw=run/'records'/'synthetic-acquisition.json'
    contract.save_new(raw,dict(origin='synthetic_fixture',probe_feedback='mock',quality='synthetic reviewed vector'))
    replies=[];sequence=0
    def command(action,**params):
        reply=send(run,action,params)
        if reply['payload']['status']!='completed': raise ValueError(reply)
        replies.append(dict(action=action,monotonic_s=time.monotonic(),status=reply['payload']['mission']['status']))
        return reply['payload']['mission']
    state=command('status')
    if state['status']=='idle': state=command('load')
    state=command('start')
    bundle=contract.load(run/'preview.json');m=bundle['map'];p=bundle['plan']
    def observe(state,node):
        nonlocal sequence
        sequence+=1;seg=state.get('current_segment');task=next((t for t in m['tasks'] if seg and t['task_id']==seg['task_id']),None)
        o=dict(origin='mock',sequence=sequence,source_stamp_ns=1000000000+sequence,session_id='mock-session',
               pose_sz_yaw=m['nodes'][node]['pose_sz_yaw'],authority_valid=True,pose_valid=True,acquisition_ready=True,
               manual_takeover=False,probe_feedback='mock',probe_clear=True,probe_contact_confirmed=True,quality_valid=True,
               line_valid=True,predicted_only=False,weld_id=task['weld_id'] if task else None,selection_id='mock-selection')
        return command('observe',generation=state['generation'],observation=o)
    state=observe(state,p['start_node'])
    for _ in range(100):
        seg=state['current_segment'];status=state['status']
        if status=='completed': break
        if status in ('manual_transfer','returning_exit'):
            state=observe(state,seg['to_node'])
            state=command('confirm_transfer',generation=state['generation'],node=seg['to_node'],human_confirmed=True,cable_clear=True)
        elif status=='confirm_target':
            state=observe(state,seg['from_node'])
            state=command('confirm_target',generation=state['generation'],selection_id='mock-selection',human_confirmed=True)
        elif status=='scanning':
            state=observe(state,seg['to_node'])
            event=dict(event_id='synthetic-'+seg['task_id'],kind='valid_scan',task_id=seg['task_id'],interval_m=seg['scan_interval_m'],
                reason='synthetic mock acquisition',quality=dict(target_confirmed=True,pose_valid=True,probe_contact_confirmed=True,
                acquisition_valid=True,review_approved=True,predicate_ref='synthetic:quality-v1'),record_refs=[dict(origin='synthetic_fixture',
                run_id=run.name,session_id='mock-session',source_ref=raw.name,sha256=file_sha(raw),source_start_ns=1,source_end_ns=2)])
            state=command('quality',generation=state['generation'],event=event)
            state=command('finish_segment',generation=state['generation'])
        else: raise ValueError(state)
    assert state['status']=='completed' and state['inspection_complete'] and not state['physical_execution']
    result=dict(passed=True,origin='synthetic_fixture',physical_execution=False,steps=replies,final=state)
    contract.save_new(run/'mock-vector-result.json',result)
    command('stop')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',required=True,type=Path);a=p.parse_args()
    result=run_vector(a.run.resolve());print(json.dumps(dict(passed=result['passed'],steps=len(result['steps']),physical_execution=False)))
