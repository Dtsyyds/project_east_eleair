"""Opt-in capture preparation and readback; uses existing Operations MCAP writer.

No sensor launch, actuator client or production control publisher exists here.
Manual events are durable session sidecars, not invented ROS observation topics.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import time
import uuid
import yaml
from inspection_runtime.paths import project_root

ROOT=project_root()

def digest(p):
    checksum = hashlib.sha256()
    with Path(p).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            checksum.update(block)
    return checksum.hexdigest()
def read(p): return json.loads(Path(p).read_text())
def write(p,v):
    from inspection_runtime.operations import save_json
    save_json(Path(p),v)
    with Path(p).open('rb') as stream:os.fsync(stream.fileno())
    fd=os.open(str(Path(p).parent),os.O_RDONLY)
    try:os.fsync(fd)
    finally:os.close(fd)


def snapshot_capture(run, config):
    settings=config['metric_capture'];origin=settings.get('origin')
    if origin not in ('synthetic','replay','real_recording'): raise ValueError('capture origin required')
    benchmark=Path(settings['benchmark_path']);b=read(benchmark)
    if b.get('schema')!='single_weld_benchmark_v1': raise ValueError('benchmark schema')
    dest=run/'capture';dest.mkdir();(dest/'events').mkdir();(dest/'snapshots').mkdir()
    paths=[benchmark,Path(config['record_qos_path']),Path(config['record_storage_path']),ROOT/'config/collection/metric_interfaces.json']
    paths += [Path(p) for p in settings.get('snapshot_files',[])]
    files=[]
    for i,p in enumerate(paths):
        target=dest/'snapshots'/f'{i:03d}-{p.name}';target.write_bytes(p.read_bytes())
        files.append(dict(original=str(p.resolve()),file=str(target.relative_to(run)),sha256=digest(target)))
    write(dest/'config.json',config);write(dest/'benchmark.json',b)
    write(dest/'manifest.json',dict(schema='metric_capture_session_v1',session_id=run.name,origin=origin,
          created_wall_ns=time.time_ns(),files=files,config_sha256=digest(dest/'config.json'),benchmark_sha256=digest(dest/'benchmark.json'),
          physical_synchronization_accepted=False))
    event(run,'capture_start','recorder','session created; writer readiness recorded in run.json')


def event(run,kind,operator,note,details=None):
    run=Path(run);m=read(run/'capture/manifest.json')
    allowed=('capture_start','capture_end','target_binding','stationary','forward','return','reference_arrival','note')
    if kind not in allowed or not operator or not note: raise ValueError('explicit event kind/operator/note required')
    details=details or {}
    if kind=='target_binding' and not all(details.get(k) for k in ('weld_id','geometry_version','evidence_ref')):
        raise ValueError('manual target binding needs weld, geometry version and evidence reference')
    ident=uuid.uuid4().hex
    value=dict(event_id=ident,session_id=m['session_id'],origin=m['origin'],kind=kind,operator_id=operator,
               source_kind='manual' if operator!='recorder' else 'recorder',wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),
               note=note,details=details,physical_state_confirmed=False)
    write(run/'capture/events'/f'{value["wall_ns"]}-{ident}.json',value)
    return value


def inspect(run):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    run=Path(run);m=read(run/'capture/manifest.json');config=read(run/'capture/config.json');b=read(run/'capture/benchmark.json')
    errors=[];stats={};frames={};decoded=0;transforms=set();samples={};clock_sync_false=0
    if m['session_id']!=run.name: errors.append('session_directory_mismatch')
    for key,file in [('config_sha256','config.json'),('benchmark_sha256','benchmark.json')]:
        if digest(run/'capture'/file)!=m[key]: errors.append('snapshot_hash_mismatch:'+file)
    for f in m['files']:
        p=(run/f['file']).resolve()
        if not p.is_relative_to(run.resolve()) or not p.is_file() or digest(p)!=f['sha256']: errors.append('snapshot_missing_or_changed:'+f['file'])
    files=sorted((run/'bag').glob('*.mcap'));closed=[]
    from inspection_runtime.operations import mcap_closed
    for path in files:
        closed.append(mcap_closed(path))
        try:
            reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
            types={t.name:t.type for t in reader.get_all_topics_and_types()}
            while reader.has_next():
                topic,data,received=reader.read_next();msg=deserialize_message(data,get_message(types[topic]));decoded+=1
                s=stats.setdefault(topic,dict(type=types[topic],count=0,first_receive_ns=received,last_receive_ns=received,source_first_ns=None,source_last_ns=None,max_gap_ns=0,duplicates=0,backwards=0,receive_backwards=0,header_missing=0))
                s['count']+=1
                if hasattr(msg,'clock_sync_valid') and not msg.clock_sync_valid: clock_sync_false+=1
                if hasattr(msg,'transforms'):
                    for tf in msg.transforms:transforms.add((tf.header.frame_id,tf.child_frame_id))
                if topic not in samples:
                    from rosidl_runtime_py.convert import message_to_ordereddict
                    if types[topic]=='sensor_msgs/msg/Image':samples[topic]=dict(encoding=msg.encoding,width=msg.width,height=msg.height)
                    else:samples[topic]=message_to_ordereddict(msg)
                if received<s['last_receive_ns']:s['receive_backwards']+=1
                s['last_receive_ns']=received
                header=getattr(msg,'header',None)
                if header is None:s['header_missing']+=1
                else:
                    stamp=header.stamp.sec*10**9+header.stamp.nanosec
                    frames.setdefault(topic,set()).add(header.frame_id)
                    if not header.frame_id and types[topic]=='nav_msgs/msg/Odometry':errors.append('pose_frame_empty')
                    if s['source_last_ns'] is not None:
                        diff=stamp-s['source_last_ns'];s['duplicates']+=diff==0;s['backwards']+=diff<0;s['max_gap_ns']=max(s['max_gap_ns'],diff)
                    else:s['source_first_ns']=stamp
                    s['source_last_ns']=stamp
        except Exception as exc:errors.append('readback:'+path.name+':'+str(exc))
    for topic in config['required_topics']:
        if not stats.get(topic,{}).get('count'):errors.append('missing_topic:'+topic)
    events=[]
    for path in sorted((run/'capture/events').glob('*.json')):
        try:
            e=read(path);events.append(e)
            if e['session_id']!=m['session_id'] or e['origin']!=m['origin']:errors.append('event_session_mismatch')
        except Exception as exc:errors.append('invalid_event:'+str(exc))
    kinds=[e['kind'] for e in events]
    if 'capture_start' not in kinds or 'capture_end' not in kinds:errors.append('session_start_or_end_missing')
    if not files or not all(closed):errors.append('mcap_not_normally_closed')
    blocks=[]
    for k in ('purpose','physical_reference'):
        if not b.get(k):blocks.append('benchmark_missing:'+k)
    if not b.get('verified'):blocks.append('benchmark_unverified')
    if b.get('synchronization',{}).get('verified') is not True:blocks.append('physical_sync_unverified')
    truth=b.get('independent_truth',{})
    if truth.get('independent_of_tested_lio') is not True or not truth.get('checkpoints'):blocks.append('independent_truth_missing')
    if set(truth.get('calibration_event_ids',[])) & set(truth.get('evaluation_event_ids',[])):blocks.append('calibration_evaluation_overlap')
    if 'target_binding' not in kinds:blocks.append('target_binding_missing')
    if clock_sync_false:blocks.append('encoder_clock_sync_not_valid')
    geometry=b.get('geometry',{})
    for key in ('version','frame_id','origin_m','positive_direction','end_m','weld_id'):
        if geometry.get(key) is None:blocks.append('geometry_missing:'+key)
    for key in ('source','measurement_date','applicable_configuration','uncertainty'):
        if b.get('calibration',{}).get(key) is None:blocks.append('calibration_missing:'+key)
    ids={e['event_id'] for e in events}
    if not truth.get('evaluation_event_ids') or not set(truth.get('evaluation_event_ids',[])).issubset(ids):blocks.append('evaluation_events_missing')
    if not set(truth.get('calibration_event_ids',[])).issubset(ids):blocks.append('calibration_events_missing')
    if truth.get('method') is None:blocks.append('truth_method_missing')
    if not b.get('calibration',{}).get('evidence_files'):blocks.append('calibration_evidence_files_missing')
    if geometry.get('frame_id'):
        pose_topic=config.get('metric_topic_map',{}).get('/aft_mapped_in_map','/aft_mapped_in_map')
        if frames.get(pose_topic)!={geometry['frame_id']}:blocks.append('pose_geometry_frame_mismatch')
    definitions=read(ROOT/'config/collection/metric_interfaces.json')
    for original,row in definitions.items():
        topic=config.get('metric_topic_map',{}).get(original,original)
        if topic in stats and stats[topic]['type']!=row['type']:errors.append('type_mismatch:'+topic)
    if not b.get('relations',{}).get('pose_to_reference') or not b.get('relations',{}).get('pose_to_weld'):blocks.append('coordinate_relations_missing')
    for topic,s in stats.items():
        if s['duplicates'] or s['backwards'] or s['receive_backwards']:blocks.append('time_anomaly:'+topic)
        limit=b.get('expected_max_gap_s')
        if limit is None:continue
        if s['max_gap_ns']>limit*1e9:blocks.append('time_gap:'+topic)
    if b.get('expected_max_gap_s') is None:blocks.append('gap_tolerance_unset')
    return dict(schema='metric_capture_check_v1',session_id=m['session_id'],origin=m['origin'],decoded_count=decoded,
                topics=stats,frames={k:sorted(v) for k,v in frames.items()},events=events,files=[dict(path=str(p),sha256=digest(p)) for p in files],
                samples=samples,transform_pairs=sorted(transforms),encoder_unsynchronized_count=clock_sync_false,
                errors=errors,acceptance_blocks=blocks,recording_readback_complete=not errors,
                metric_acceptance=False,physical_sync_accepted=False,
                same_session_scope='one recorder and session sidecars; not proof of sensor clock synchronization')


def run_capture(config_path, ready_file):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    from inspection_runtime.operations import Operations
    if Path(ready_file).exists(): raise ValueError('ready file already exists; choose a new path')
    config=yaml.safe_load(Path(config_path).read_text());interfaces=json.loads((ROOT/'config/collection/metric_interfaces.json').read_text())
    # Only typed read subscriptions, including fixtures; never launch drivers or command topics.
    rclpy.init();node=Node('metric_capture_observer',enable_rosout=False);live={}
    mapping=config.get('metric_topic_map',{})
    for original,row in interfaces.items():
        topic=mapping.get(original,original)
        if topic not in config['record_topics']:
            continue
        qos=QoSProfile(depth=100,reliability=ReliabilityPolicy.BEST_EFFORT if row['reliability']=='best_effort' else ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL if row['durability']=='transient_local' else DurabilityPolicy.VOLATILE)
        node.create_subscription(get_message(row['type']),topic,lambda msg,t=topic:live.update({t:time.monotonic()}),qos)
    ops=Operations(config,lambda packet:None,lambda:dict(live));stop=[False]
    signal.signal(signal.SIGINT,lambda *_:stop.__setitem__(0,True));signal.signal(signal.SIGTERM,lambda *_:stop.__setitem__(0,True))
    try:
        deadline=time.monotonic()+30
        while not stop[0] and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            if all(t in live for t in config['required_topics']):break
        if stop[0]:return
        config['observed_publishers']={t:[dict(node_name=i.node_name,node_namespace=i.node_namespace,type=i.topic_type,
            reliability=i.qos_profile.reliability.name,durability=i.qos_profile.durability.name,depth=i.qos_profile.depth)
            for i in node.get_publishers_info_by_topic(t)] for t in config['record_topics']}
        ops.preflight();ops.start({})
        write(ready_file,dict(run=str(ops.run_dir),pid=os.getpid(),recorder_pid=ops.recorder.pid))
        while not stop[0] and ops.recorder.poll() is None:rclpy.spin_once(node,timeout_sec=.1)
    finally:
        if ops.run_dir:
            # Flush currently queued feedback before the original stop freshness check.
            for _ in range(20):rclpy.spin_once(node,timeout_sec=0)
            ops.stop_guarded();event(ops.run_dir,'capture_end','recorder','writer stop attempted; see run.json')
        ops.close();node.destroy_node();rclpy.shutdown()


def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='action',required=True)
    a=sub.add_parser('prepare');a.add_argument('--output',type=Path,required=True);a.add_argument('--origin',choices=['synthetic','replay','real_recording'],required=True)
    a=sub.add_parser('record');a.add_argument('--config',type=Path,required=True);a.add_argument('--ready-file',type=Path,required=True)
    a=sub.add_parser('event');a.add_argument('--run',type=Path,required=True);a.add_argument('--kind',required=True);a.add_argument('--operator',required=True);a.add_argument('--note',required=True);a.add_argument('--details',type=Path)
    a=sub.add_parser('check');a.add_argument('--run',type=Path,required=True);a.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.action=='prepare':
        a.output.mkdir(parents=True,exist_ok=False)
        b=ROOT/'config/collection/metric_benchmark.template.json';(a.output/'benchmark.json').write_bytes(b.read_bytes())
        c=yaml.safe_load((ROOT/'config/collection/metric_capture.yaml').read_text());c['metric_capture'].update(origin=a.origin,benchmark_path=str((a.output/'benchmark.json').resolve()))
        (a.output/'capture.yaml').write_text(yaml.safe_dump(c,allow_unicode=True,sort_keys=False))
    elif a.action=='record':run_capture(a.config,a.ready_file)
    elif a.action=='event':print(json.dumps(event(a.run,a.kind,a.operator,a.note,read(a.details) if a.details else None),ensure_ascii=False))
    else:
        result=inspect(a.run)
        if a.output.exists():raise ValueError('new report path required')
        write(a.output,result);print(json.dumps(dict(complete=result['recording_readback_complete'],errors=result['errors'],blocks=result['acceptance_blocks'])))

if __name__=='__main__':main()
