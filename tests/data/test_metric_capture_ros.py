"""Explicit ROS 189 loopback fixture; only /fixture/d3a topics, no hardware nodes."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import yaml
import pytest

@pytest.mark.skipif(os.environ.get('ROS_DOMAIN_ID')!='189' or os.environ.get('ROS_LOCALHOST_ONLY')!='1',reason='explicit isolated domain 189 required')
@pytest.mark.parametrize('ending',['normal','ctrl_c','writer_kill','time_anomalies'])
def test_formal_operations_record_readback(ending):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    from inspection_runtime.data.metric_capture import ROOT,inspect,event
    base=Path(os.environ['D3_TEST_RUN'])/ending;base.mkdir()
    interfaces=json.loads((ROOT/'config/collection/metric_interfaces.json').read_text());mapping={t:'/fixture/d3a'+t for t in interfaces}
    config=yaml.safe_load((ROOT/'config/collection/metric_capture.yaml').read_text())
    config.update(data_root=str(base),minimum_free_bytes=1,metric_topic_map=mapping,
                  required_topics=[mapping[t] for t in config['required_topics']],record_topics=list(mapping.values()))
    b=json.loads((ROOT/'config/collection/metric_benchmark.template.json').read_text());b.update(purpose='acceptance',physical_reference='imu',expected_max_gap_s=.5)
    (base/'benchmark.json').write_text(json.dumps(b));config['metric_capture'].update(origin='synthetic',benchmark_path=str(base/'benchmark.json'))
    qos=yaml.safe_load((ROOT/'config/collection/metric_qos.yaml').read_text());(base/'qos.yaml').write_text(yaml.safe_dump({mapping[k]:v for k,v in qos.items()}));config['record_qos_path']=str(base/'qos.yaml')
    (base/'config.yaml').write_text(yaml.safe_dump(config));ready=base/'ready.json'
    rclpy.init();node=Node('d3a_synthetic_fixture',enable_rosout=False);pubs=[]
    for t,row in interfaces.items():
        qos=QoSProfile(depth=100,reliability=ReliabilityPolicy.BEST_EFFORT if row['reliability']=='best_effort' else ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL if row['durability']=='transient_local' else DurabilityPolicy.VOLATILE)
        cls=get_message(row['type']);pubs.append((t,node.create_publisher(cls,mapping[t],qos),cls))
    stop=threading.Event()
    def publish():
        seq=0
        while not stop.is_set():
            seq+=1;stamp=node.get_clock().now().to_msg()
            if ending=='time_anomalies':
                stamp.sec=100+seq//30;stamp.nanosec=0 if seq%5 else 900000000
            for t,pub,cls in pubs:
                m=cls()
                if hasattr(m,'header'):m.header.stamp=stamp;m.header.frame_id='synthetic_map' if 'mapped' in t else 'synthetic_body'
                if t.endswith('/image_raw'):m.height=128;m.width=128;m.encoding='rgb8';m.step=384;m.data=bytes([seq%255])*(128*128*3)
                elif t.endswith('camera_info'):m.height=128;m.width=128;m.k=[100.,0.,64.,0.,100.,64.,0.,0.,1.]
                elif 'mapped' in t:m.child_frame_id='synthetic_imu';m.pose.pose.orientation.w=1.;m.pose.pose.position.x=seq*.001
                elif t.endswith('tracking_valid'):m.data=True
                elif t.endswith('/chassis'):m.connected=True;m.chassis_feedback_valid=True;m.position_rad=[seq*.01]*4;m.clock_sync_valid=False
                elif t.endswith('control_authority'):m.version=1;m.chassis_owner=0;m.stm32_tick_ms=seq*30
                elif t.endswith('/status'):m.dry_run=True;m.reason='synthetic';m.image_stamp=stamp;m.frame_seq=seq
                elif t.startswith('/tf'):
                    from geometry_msgs.msg import TransformStamped
                    tf=TransformStamped();tf.header.stamp=stamp;tf.header.frame_id='synthetic_map';tf.child_frame_id='synthetic_imu';tf.transform.rotation.w=1.;m.transforms=[tf]
                pub.publish(m)
            stop.wait(.03)
    thread=threading.Thread(target=publish);thread.start();proc=None
    try:
        wrapper=base/'fixture_runner.py'
        wrapper.write_text("from inspection_runtime.operations import Operations\nimport shutil\nOperations.storage=lambda self:dict(mounted=True,free_bytes=shutil.disk_usage(self.config['data_root']).free)\nfrom inspection_runtime.data.metric_capture import main\nmain()\n")
        with (base/'runner.log').open('w') as log:
            proc=subprocess.Popen([sys.executable,str(wrapper),'record','--config',str(base/'config.yaml'),'--ready-file',str(ready)],stdout=log,stderr=subprocess.STDOUT)
            deadline=time.monotonic()+40
            while not ready.exists() and time.monotonic()<deadline and proc.poll() is None:time.sleep(.1)
            assert ready.exists(),(base/'runner.log').read_text()
            ids=json.loads(ready.read_text());run=Path(ids['run']);time.sleep(3)
            for kind in ['target_binding','stationary','forward','reference_arrival','return']:
                event(run,kind,'synthetic-operator','fixture only',dict(weld_id='synthetic-weld',geometry_version='fixture-v1',evidence_ref='capture/benchmark.json'))
            if ending=='writer_kill':os.kill(ids['recorder_pid'],signal.SIGKILL)
            else:proc.send_signal(signal.SIGINT if ending=='ctrl_c' else signal.SIGTERM)
            assert proc.wait(timeout=40)==0,(base/'runner.log').read_text()
            report=inspect(run);(base/'report.json').write_text(json.dumps(report,indent=2))
            assert report['origin']=='synthetic' and not report['metric_acceptance']
            if ending!='writer_kill':
                assert report['recording_readback_complete'],report['errors']
                assert all(report['topics'][t]['count']>0 for t in mapping.values())
            else:assert not report['recording_readback_complete']
            if ending=='time_anomalies':assert any(x.startswith('time_anomaly:') for x in report['acceptance_blocks'])
            assert not Path('/proc/'+str(ids['recorder_pid'])).exists()
    finally:
        if proc and proc.poll() is None:proc.terminate();proc.wait(timeout=40)
        stop.set();thread.join();node.destroy_node();rclpy.shutdown()
