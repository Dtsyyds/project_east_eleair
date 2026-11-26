#!/usr/bin/env python3
"""Local file-mailbox offline runner using the existing Operations envelope."""
import argparse
import copy
import json
import os
from pathlib import Path
import signal
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
for source in ("packages/inspection_runtime/src", "packages/emat_core/src", "packages/tank_vision", "packages/d405_seam_tracking/src"):
    sys.path.insert(0, str(ROOT/source))
if os.environ.get('MISSION_RUNTIME_PYTHON'):
    overlay=Path(os.environ['MISSION_RUNTIME_PYTHON']).resolve()
    if not overlay.is_relative_to(ROOT/'.runtime') or not (overlay/'inspection_runtime/mission_execution.py').is_file():
        raise RuntimeError('invalid_isolated_python_overlay')
    sys.path.insert(0,str(overlay))
from inspection_runtime import tank_mission as contract
from inspection_runtime.mission_execution import MissionExecutor, atomic_json, file_sha


def runtime_dir(value):
    path = Path(value).resolve()
    if not path.is_relative_to(ROOT/".runtime"):
        raise ValueError("run_must_be_inside_project_runtime")
    return path


def prepare(run, preview, mode, ttl, region_previews=None, whole_plan=None):
    if not 0 < ttl <= 86400: raise ValueError("ttl_seconds_out_of_range")
    export = None
    if whole_plan:
        if preview or region_previews or mode != 'shadow': raise ValueError('whole_export_requires_exclusive_shadow_input')
        from inspection_runtime.mission_whole import load_export
        export, whole_bundles = load_export(whole_plan)
        bundle = whole_bundles[0]
    else:
        bundle = contract.load(preview)
    policy = contract.load(ROOT/"config/mission/execution_offline.json")
    policy.update(enabled=True, mode=mode)
    model = ROOT/".runtime/s100p/analysis/d405_retrain_20261109_221437/training/models/all_30/checkpoint.pt"
    sources = [model, ROOT/"config/d405/round1_a.yaml", ROOT/"packages/d405_seam_tracking/src/d405_seam_tracking/candidate_pipeline.py"]
    mission_id = (bundle.get('progress') or {}).get('mission_id') or 'mc-'+uuid.uuid4().hex
    admission = dict(schema_version="tank_mission_admission_v1", mission_id=mission_id,
                     preview_sha256=contract.digest(bundle), issued_at=time.time(), expires_at=time.time()+ttl,
                     mode=mode, physical_execution=False, relationships=bundle["map"]["relationships"],
                     dependencies=dict(transit="manual",probe="mock" if mode == "mock" else "unconnected",
                                       quality="synthetic_review" if mode == "mock" else "unconnected"),
                     runtime_files=[dict(path=str(p),sha256=file_sha(p)) for p in sources])
    bundles = None
    if region_previews or export:
        from inspection_runtime.mission_regions import validate
        if mode != 'shadow': raise ValueError('synthetic_sequence_requires_shadow')
        bundles = whole_bundles if export else [bundle] + [contract.load(p) for p in region_previews]
        validate(bundles)
        policy['synthetic_walkthrough'] = True
        admission['region_preview_sha256'] = [contract.digest(b) for b in bundles]
        for name in ('inspection_runtime.mission_execution', 'inspection_runtime.mission_regions'):
            path = Path(sys.modules[name].__file__).resolve()
            admission['runtime_files'].append(dict(path=str(path), sha256=file_sha(path)))
        if export:
            admission['whole_export_sha256'] = contract.digest(export)
            path = Path(sys.modules['inspection_runtime.mission_whole'].__file__).resolve()
            admission['runtime_files'].append(dict(path=str(path), sha256=file_sha(path)))
    run.mkdir(parents=True, exist_ok=False)
    for folder in ("inbox", "replies", "records"): (run/folder).mkdir()
    for name, value in (("preview.json", bundle), ("policy.json", policy), ("admission.json", admission)):
        contract.save_new(run/name, value)
    if bundles:
        contract.save_new(run/'region_previews.json', bundles)
    if export:
        contract.save_new(run/'whole_export.json', export)
    print(json.dumps(dict(run=str(run),mode=mode,physical_execution=False)))


def serve(run):
    # Import business modules before guarding optional package imports. No ROS
    # node, bridge, recorder or camera service is constructed by this runner.
    import yaml
    from inspection_runtime.operations import Operations
    from inspection_runtime.mission_isolation import isolate
    policy = contract.load(run/"policy.json")
    executor = MissionExecutor(run, policy)
    config = yaml.safe_load((ROOT/"config/communication/system.yaml").read_text())
    config.update(data_root=str(run), required_topics=[], mission_execution={"enabled":True})
    packets = []
    ops = Operations(config, packets.append, lambda: {}, mission_executor=executor)
    isolation = isolate()
    isolation['source_modules'] = {name:sys.modules[name].__file__ for name in (
        'inspection_runtime.operations', 'inspection_runtime.mission_execution', 'inspection_runtime.mission_regions',
        'inspection_runtime.tank_mission')}
    contract.save_new(run/("isolation-"+executor.state["attempt_id"]+".json"), isolation)
    running = True
    def stop_signal(_sig, _frame):
        nonlocal running
        running = False
    signal.signal(signal.SIGTERM, stop_signal); signal.signal(signal.SIGINT, stop_signal)
    atomic_json(run/"process.json",dict(pid=os.getpid(),start_ticks=Path(f"/proc/{os.getpid()}/stat").read_text().split()[21],
                                       run=str(run),attempt_id=executor.state["attempt_id"]))
    last_status = 0.
    try:
        while running:
            for path in sorted((run/"inbox").glob("*.json")):
                request = contract.load(path)
                ident = request.get("request_id")
                if not isinstance(ident,str) or not ident or not all(c.isalnum() or c in "-_" for c in ident):
                    raise ValueError("invalid_mailbox_request_id")
                response = run/"replies"/(path.stem+".json")
                if response.exists(): continue
                packets.clear()
                # The entire legacy Operations surface is NOT exposed here.
                if request.get("action", "").startswith("mission."):
                    ops.handle(request)
                    reply = packets[-1] if packets else {"payload":{"status":"failed","error":"invalid_request"}}
                else:
                    reply = {"payload":{"status":"failed","error":"offline_mission_only"}}
                atomic_json(response,reply)
                if request.get("action") == "mission.stop" and reply["payload"]["status"] == "completed": running=False
            executor.tick()
            if time.monotonic()-last_status > .25:
                atomic_json(run/"status.json",dict(header={"robot_id":"tank_inspection_robot","msg_type":"status_update"},
                                                 payload={"mission":executor.snapshot()}))
                last_status=time.monotonic()
            time.sleep(.02)
    finally:
        ops.close()
        atomic_json(run/"status.json",dict(header={"robot_id":"tank_inspection_robot","msg_type":"status_update"},
                                         payload={"mission":executor.snapshot()}))
        atomic_json(run/"process.json",dict(pid=os.getpid(),stopped=True,run=str(run)))


def send(run, action, parameters=None, request_id=None):
    ident=request_id or uuid.uuid4().hex
    require_id = ident and all(c.isalnum() or c in '-_' for c in ident)
    if not require_id: raise ValueError('invalid_request_id')
    request=dict(action='mission.'+action,request_id=ident,client_id='mission-cli',parameters=parameters or {})
    name=f'{time.monotonic_ns()}-{uuid.uuid4().hex}'
    atomic_json(run/'inbox'/(name+'.json'),request)
    deadline=time.monotonic()+10
    while time.monotonic()<deadline:
        response=run/'replies'/(name+'.json')
        if response.exists(): return contract.load(response)
        time.sleep(.02)
    raise TimeoutError('mission_runner_no_reply; request remains pending; retry same request_id, do not assume success')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command',choices=['prepare','serve','load','status','start','pause','resume','cancel','stop','observe','confirm_transfer','confirm_target','quality','finish_segment','tracking','interface','bind_target','review_interval','metric_progress','shadow_step'])
    parser.add_argument('--run',required=True,type=runtime_dir)
    parser.add_argument('--enable',action='store_true')
    parser.add_argument('--preview',type=Path)
    parser.add_argument('--whole-plan',type=Path,help='Original delivered tank_whole_mission_plan_v1 plan.json')
    parser.add_argument('--synthetic-region-preview',type=Path,action='append',default=[],
                        help='Append an existing B preview to a LOCAL synthetic shadow sequence; not a server export importer')
    parser.add_argument('--mode',choices=['mock','shadow'],default='shadow')
    parser.add_argument('--ttl-seconds',type=float,default=3600)
    parser.add_argument('--params',type=Path)
    parser.add_argument('--request-id')
    a=parser.parse_args()
    if a.command in ('prepare','serve') and not a.enable: parser.error('explicit --enable required; no physical mode exists')
    if a.command=='prepare':
        if not a.preview and not a.whole_plan: parser.error('--preview or --whole-plan required')
        prepare(a.run,a.preview,a.mode,a.ttl_seconds,a.synthetic_region_preview,a.whole_plan);return 0
    if a.command=='serve': serve(a.run);return 0
    result=send(a.run,a.command,contract.load(a.params) if a.params else {},a.request_id)
    print(json.dumps(result,ensure_ascii=False))
    return 0 if result['payload']['status']=='completed' else 2


if __name__=='__main__':
    raise SystemExit(main())
