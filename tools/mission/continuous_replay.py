#!/usr/bin/env python3
"""Continuous single-session RGB replay, bounded latest-frame queue, no ROS nodes.

extract reads existing MCAP; pilot fixes tolerances before A/B. Each phase runs
in a fresh guarded process. Source timestamps are retained, latency is monotonic.
"""
import argparse
import copy
from dataclasses import asdict, fields
import hashlib
import json
import math
from pathlib import Path
import resource
import signal
import statistics
import sys
import threading
import time

from execute import ROOT, prepare, contract, MissionExecutor, file_sha, runtime_dir
from replay_check import semantic


def sha_stream(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for chunk in iter(lambda:f.read(4*1024*1024),b''):h.update(chunk)
    return h.hexdigest()


def quantiles(values):
    values=sorted(values)
    return dict(p50=statistics.median(values),p95=values[math.ceil(.95*len(values))-1],max=max(values)) if values else None


def extract(a):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from d405_seam_tracking.dataset import image_array, from_camera_info, stamp_ns
    from inspection_runtime.mission_isolation import isolate
    types={name:get_message(name) for name in ('sensor_msgs/msg/Image','sensor_msgs/msg/CameraInfo')}
    # Force native ROS type support import before guard; do not initialize ROS.
    from rclpy.type_support import check_for_type_support
    for cls in types.values():check_for_type_support(cls)
    a.run.mkdir(parents=True,exist_ok=False)
    isolation=isolate()
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(a.bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    image_topic='/d405/camera/color/image_raw';info_topic='/d405/camera/color/camera_info'
    reader.set_filter(rosbag2_py.StorageFilter(topics=[image_topic,info_topic]))
    records=[];first=None;calibration=None;shape=None;last_stamp=0
    with (a.run/'frames.rgb').open('xb') as stream:
        while reader.has_next():
            topic,raw,bag_stamp=reader.read_next()
            m=deserialize_message(raw,types['sensor_msgs/msg/Image' if topic==image_topic else 'sensor_msgs/msg/CameraInfo'])
            if topic==info_topic:
                calibration=asdict(from_camera_info(m,topic));continue
            stamp=stamp_ns(m)
            if first is None:first=stamp
            if stamp-first > a.duration*1e9:break
            if stamp<=last_stamp:raise ValueError('nonmonotonic_source_window')
            last_stamp=stamp;rgb=image_array(m)
            if shape and list(rgb.shape)!=shape:raise ValueError('image_shape_changed')
            shape=list(rgb.shape);data=rgb.tobytes();stream.write(data)
            records.append(dict(sequence=len(records)+1,image_stamp_ns=stamp,bag_stamp_ns=bag_stamp,
                frame_id=m.header.frame_id,offset_s=(stamp-first)/1e9,image_sha256=hashlib.sha256(data).hexdigest(),
                calibration=calibration))
    used=[]
    # The selected window is in bag_0. Record every source file intersecting it.
    import yaml
    meta=yaml.safe_load((a.bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    for item in meta.get('files',[]):
        lo=item['starting_time']['nanoseconds_since_epoch'];hi=lo+item['duration']['nanoseconds']
        if lo<=records[-1]['bag_stamp_ns'] and hi>=records[0]['bag_stamp_ns']:
            p=a.bag/item['path'];used.append(dict(path=str(p),sha256=sha_stream(p)))
    if not used:raise ValueError('metadata_missing_file_time_index')
    report=dict(schema='tank_continuous_rgb_v1',session_id=a.bag.parent.name,bag=str(a.bag),
        metadata_sha256=file_sha(a.bag/'metadata.yaml'),sources=used,topic=image_topic,shape=shape,frames=records,
        raw_sha256=sha_stream(a.run/'frames.rgb'),continuous_duration_s=records[-1]['offset_s'],
        source_gap_ms=quantiles([(b['image_stamp_ns']-x['image_stamp_ns'])/1e6 for x,b in zip(records,records[1:])]),
        isolation=isolation,depth_included=False,spatiotemporal_fusion=False)
    contract.save_new(a.run/'index.json',report)
    print(json.dumps(dict(frames=len(records),duration_s=report['continuous_duration_s'],source_gap_ms=report['source_gap_ms'])))


def run(a):
    import numpy as np
    import yaml
    from d405_seam_tracking.candidate_pipeline import CandidatePipeline
    from d405_seam_tracking.contracts import Calibration,Frame,load_config
    from d405_seam_tracking.tracking_error import ErrorReference,tracking_error
    from inspection_runtime.mission_isolation import isolate
    from inspection_runtime.mission_tracking import TrackingShadowAdapter
    chassis=Path('/media/mcap_data/robot_chassis_ros2ctrl')
    sys.path.insert(0,str(chassis/'src/duct_robot_tracking'))
    from duct_robot_tracking.core import Observation,TrackingConfig,TrackingCore
    index=contract.load(a.index);records=index['frames'];cache=a.index.parent/'frames.rgb'
    if sha_stream(cache)!=index['raw_sha256']:raise ValueError('replay_cache_hash_mismatch')
    config=load_config(ROOT/'config/d405/round1_a.yaml')
    pipeline=CandidatePipeline(copy.deepcopy(config))
    reference=ErrorReference.load(ROOT/'config/d405/weld_tracking_error.yaml')
    core_path=chassis/'src/duct_robot_tracking/config/weld_tracking.yaml'
    raw=yaml.safe_load(core_path.read_text())['/**']['ros__parameters'];names={f.name for f in fields(TrackingConfig)}
    core_config=TrackingConfig(**{k:v for k,v in raw.items() if k in names})
    core=TrackingCore(core_config)
    mission=None;adapter=None
    if a.phase=='B':
        prepare(a.run,a.preview,'shadow',3600)
        mission=MissionExecutor(a.run,contract.load(a.run/'policy.json'))
        mission.handle(dict(action='mission.load',request_id='load',client_id='continuous',parameters={}))
        mission.handle(dict(action='mission.start',request_id='start',client_id='continuous',parameters={}))
        adapter=TrackingShadowAdapter(TrackingCore(core_config));adapter.bind_generation(mission.state['generation'])
    else:a.run.mkdir(parents=True,exist_ok=False)
    arr=np.memmap(cache,mode='r',dtype=np.uint8,shape=(len(records),*index['shape']))
    def frame(i):
        r=records[i]
        return Frame(arr[i],None,None,r['image_stamp_ns'],None,r['sequence'],
                     Calibration(**r['calibration']) if r['calibration'] else None,None,None,None,
                     dict(session=index['session_id'],bag=index['bag'],topic=index['topic'],
                          bag_receive_stamp_ns=str(r['bag_stamp_ns'])),r['bag_stamp_ns']).validate()
    # Load lazy native libraries and warm the model identically before timing.
    pipeline.process(frame(0))
    measured_sources = {str(Path(sys.modules[m].__file__).resolve()):file_sha(sys.modules[m].__file__) for m in (
        'inspection_runtime.mission_execution','inspection_runtime.mission_evidence',
        'inspection_runtime.mission_tracking','inspection_runtime.tank_mission','duct_robot_tracking.core')}
    measured_sources[str(Path(__file__).resolve())] = file_sha(__file__)
    isolation=isolate()
    timings=[];outputs=[];queue_events=[];injected=[];replaced=[];layer=[];producer_error=[]
    condition=threading.Condition();slot=[None];done=[False];max_depth=0;stop_event=threading.Event()
    schedule = contract.load(a.schedule)['outputs'] if a.schedule else None
    start=time.monotonic()+.2;cpu=time.process_time()
    def produce():
        try:
            for i,r in enumerate(records):
                deadline=start+r['offset_s']/a.speed
                if stop_event.wait(max(0.,deadline-time.monotonic())):break
                with condition:
                    if slot[0] is not None:replaced.append(slot[0][0])
                    slot[0]=(i,time.monotonic(),deadline)
                    injected.append(dict(sequence=r['sequence'],received_mono=slot[0][1],scheduled_mono=deadline))
                    queue_events.append([time.monotonic()-start,1]);condition.notify()
        except Exception as e:producer_error.append(repr(e))
        finally:
            with condition:done[0]=True;condition.notify()
    producer=None
    if a.phase!='pilot' and schedule is None:
        producer=threading.Thread(target=produce,name='offline-recorded-rgb');producer.start()
    try:
        count=0
        while True:
            if a.phase=='pilot' or schedule is not None:
                if count >= (len(schedule) if schedule is not None else min(40,len(records))):break
                i=schedule[count]['sequence']-1 if schedule is not None else count
                received=time.monotonic();scheduled=received
            else:
                with condition:
                    while slot[0] is None and not done[0]:condition.wait(.1)
                    if slot[0] is None:break
                    i,received,scheduled=slot[0];slot[0]=None
                    queue_events.append([time.monotonic()-start,0]);max_depth=1
            begin=time.monotonic();f=frame(i);result=pipeline.process(f)
            error,reason=tracking_error(result,f.image.shape[1],f.image.shape[0],reference)
            # Original pure core remains disabled: no hardware authority evidence.
            obs=Observation(f.image_stamp_ns,f.sequence,records[i]['frame_id'],error['valid'],
                            error['lateral_error_norm'],error['heading_error_rad'],error['confidence'])
            core.receive(obs,time.monotonic(),f.image_stamp_ns)
            command=asdict(core.tick(time.monotonic(),f.image_stamp_ns,safety_reason='offline_no_hardware_authority'))
            base_end=time.monotonic();shadow=None
            if mission:
                mission.handle(dict(action='mission.tracking',request_id='frame-'+str(f.sequence),client_id='continuous',
                    parameters=dict(generation=mission.state['generation'],result=result,source_kind='historical_replay')))
                shadow=adapter.step(mission.snapshot(),obs,time.monotonic(),f.image_stamp_ns,'offline_no_hardware_authority')
            end=time.monotonic();layer.append((end-base_end)*1000)
            timings.append(dict(sequence=f.sequence,processing_ms=(end-begin)*1000,latency_ms=(end-received)*1000,
                scheduled_latency_ms=(end-scheduled)*1000,queue_ms=(begin-received)*1000))
            outputs.append(dict(sequence=f.sequence,source_stamp_ns=f.image_stamp_ns,semantic_sha256=contract.digest(semantic(result)),
                error=error,error_reason=reason,command=command,state=result['state'],shadow=shadow))
            if f.sequence in a.inspect:
                contract.save_new(a.run/f'frame-{f.sequence}.json',semantic(result))
            count+=1
        processing_finished=time.monotonic()
        if producer:producer.join()
        if producer_error:raise RuntimeError(producer_error)
        elapsed=time.monotonic()-start;cpu_used=time.process_time()-cpu
        if mission:
            mission.handle(dict(action='mission.pause',request_id='end-pause',client_id='continuous',parameters={}))
            snapshot=mission.snapshot()
        else:snapshot=None
        report=dict(phase=a.phase,index_sha256=file_sha(a.index),input_count=len(injected) if producer else count,
            scheduling='sequential_recorded_processing_trace' if schedule is not None else 'latest_only_source_cadence',
            schedule_reference=str(a.schedule) if schedule is not None else None,
            processed_count=count,overwritten_unprocessed_count=len(replaced),overwritten_sequences=[i+1 for i in replaced],
            output_count=len(outputs),source_duration_s=index['continuous_duration_s'],speed=a.speed,
            wall_s=elapsed,cpu_s=cpu_used,cpu_percent_one_core=100*cpu_used/max(elapsed,.001),
            peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
            processing_ms=quantiles([t['processing_ms'] for t in timings]),latency_ms=quantiles([t['latency_ms'] for t in timings]),
            scheduled_latency_ms=quantiles([t['scheduled_latency_ms'] for t in timings]),layer_ms=quantiles(layer),
            drain_s=max(0.,processing_finished-injected[-1]['received_mono']) if injected else 0,
            queue_capacity=1,queue_max_depth=max_depth,queue_final_depth=int(slot[0] is not None),
            timings=timings,outputs=outputs,injections=injected,queue_events=queue_events,mission=snapshot,isolation=isolation,
            measured_runtime_source_sha256=measured_sources,
            physical_execution=False,source_modules={m:sys.modules[m].__file__ for m in (
                'inspection_runtime.mission_execution','inspection_runtime.tank_mission','duct_robot_tracking.core')},
            source_hashes={str(p):file_sha(p) for p in (ROOT/'config/d405/round1_a.yaml',core_path,
                ROOT/'config/d405/weld_tracking_error.yaml',ROOT/'packages/d405_seam_tracking/src/d405_seam_tracking/candidate_pipeline.py')})
        contract.save_new(a.run/'result.json',report)
        if a.phase=='pilot':
            samples=[t['processing_ms'] for t in timings[5:]];med=statistics.median(samples)
            mad=statistics.median(abs(x-med) for x in samples);p95=quantiles(samples)['p95']
            contract.save_new(a.run/'comparison-policy.json',dict(method='same continuous recording, source cadence, latest-only capacity 1; fresh process A/B',
                source_index_sha256=file_sha(a.index),pilot_median_ms=med,pilot_mad_ms=mad,
                median_increase_allowance_ms=max(.05*med,3*mad),p95_increase_allowance_ms=max(.1*p95,3*mad),
                cpu_increase_fraction=.15,rss_increase_allowance_kib=max(65536,.1*report['peak_rss_kib']),
                content='100% exact semantic digest and tracking error on common processed sequence IDs',
                normalization=['timing_ms excluded','candidate_set_id UUID prefix normalized, suffix and all values retained'],
                queue='processed + overwritten == injected; final queue empty; all source frames injected exactly once',
                fixed_before_A_B=True,speed=a.speed))
        print(json.dumps({k:report[k] for k in ('phase','input_count','processed_count','overwritten_unprocessed_count','processing_ms','peak_rss_kib')}))
    finally:
        stop_event.set()
        if producer and producer.is_alive():producer.join()
        if mission:mission.close()
        pipeline.close()


def compare(a):
    policy=contract.load(a.policy);left=contract.load(a.a/'result.json');right=contract.load(a.b/'result.json')
    if any(x['index_sha256']!=policy['source_index_sha256'] or x['speed']!=policy['speed'] for x in (left,right)):
        raise ValueError('comparison_input_or_cadence_mismatch')
    l={x['sequence']:x for x in left['outputs']};r={x['sequence']:x for x in right['outputs']};common=sorted(l.keys()&r.keys())
    mismatches=[i for i in common if (l[i]['semantic_sha256'],l[i]['error'])!=(r[i]['semantic_sha256'],r[i]['error'])]
    checks=dict(common_content_equal=bool(common) and not mismatches,
        median_within_allowance=right['processing_ms']['p50']-left['processing_ms']['p50']<=policy['median_increase_allowance_ms'],
        p95_within_allowance=right['processing_ms']['p95']-left['processing_ms']['p95']<=policy['p95_increase_allowance_ms'],
        cpu_within_allowance=right['cpu_s']/right['processed_count']<=left['cpu_s']/left['processed_count']*(1+policy['cpu_increase_fraction']),
        rss_within_allowance=right['peak_rss_kib']-left['peak_rss_kib']<=policy['rss_increase_allowance_kib'],
        count_conservation=all(x['processed_count']+x['overwritten_unprocessed_count']==x['input_count'] and x['queue_final_depth']==0 for x in (left,right)),
        same_injected_ids=[x['sequence'] for x in left['injections']]==[x['sequence'] for x in right['injections']],
        configuration_equal=left['source_hashes']==right['source_hashes'])
    report=dict(checks=checks,passed=all(checks.values()),common_frames=len(common),mismatch_sequences=mismatches,
        A_only=len(l.keys()-r.keys()),B_only=len(r.keys()-l.keys()),policy_sha256=file_sha(a.policy),
        references=dict(A=str(a.a/'result.json'),B=str(a.b/'result.json')),physical_execution=False)
    contract.save_new(a.output,report);print(json.dumps(report));return 0 if report['passed'] else 2


def main():
    p=argparse.ArgumentParser(description=__doc__);s=p.add_subparsers(dest='command',required=True)
    e=s.add_parser('extract');e.add_argument('--bag',type=Path,required=True);e.add_argument('--run',type=runtime_dir,required=True);e.add_argument('--duration',type=float,default=90)
    r=s.add_parser('run');r.add_argument('--phase',choices=['pilot','A','B'],required=True);r.add_argument('--run',type=runtime_dir,required=True);r.add_argument('--index',type=Path,required=True);r.add_argument('--preview',type=Path);r.add_argument('--speed',type=float,default=1.)
    r.add_argument('--schedule',type=Path,help='diagnostic only: replay exact processed sequence from an earlier result, without real-time injection')
    r.add_argument('--inspect',type=int,nargs='*',default=[])
    c=s.add_parser('compare');c.add_argument('--a',type=Path,required=True);c.add_argument('--b',type=Path,required=True);c.add_argument('--policy',type=Path,required=True);c.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.command=='run' and (not math.isfinite(a.speed) or a.speed<=0 or (a.phase=='B' and a.preview is None)):
        p.error('positive speed and B preview required')
    if a.command=='extract' and (not math.isfinite(a.duration) or a.duration<=0):p.error('positive duration required')
    def interrupted(_sig,_frame):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupted)
    return {'extract':extract,'run':run,'compare':compare}[a.command](a)


if __name__=='__main__':raise SystemExit(main())
