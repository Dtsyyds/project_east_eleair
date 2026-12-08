"""Actual console, bridge, #19 tracker and scratch-built driver. UART terminates at FakeStm32."""
import asyncio
import contextlib
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest
from websockets.legacy.server import serve

from test_obstacle_review_ros import firefox, free_port
from test_micro_obstacle_ros import ROOT, CHASSIS, FIXTURE, isolated, from_path, synthetic_messages, vision_process


@isolated
def test_operator_software_stop(tmp_path, monkeypatch):
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import Float64MultiArray
    from duct_robot_msgs.msg import (WheelCommand, ProbeCommand, DriverStatus, ChassisTelemetry, ProbeTelemetry,
                                     ControlAuthorityState, WeldTrackingError)
    from geometry_msgs.msg import TwistStamped
    from sensor_msgs.msg import Image, CameraInfo
    from tools.robot_gateway import RobotGateway
    from tools.robot_session import arguments, launch_plan, bridge_config
    native=Path(os.environ['DUCT_DRIVER_EXECUTABLE']).resolve(strict=True)
    assert not native.is_relative_to(CHASSIS) and native.is_relative_to(Path(os.environ['STOP_TEST_BUILD']).resolve())
    pty=from_path('stop_pty',CHASSIS/'src/duct_stm32_driver_node/test/test_driver_node_pty.py')
    harness=from_path('stop_receivers',CHASSIS/'src/duct_robot_web_bridge/test/test_bridge_ros_ws.py')
    monkeypatch.setenv('XDG_CONFIG_HOME',str(tmp_path))
    monkeypatch.setenv('DUCT_HOST_MOTION_STOP','1')
    args=arguments(['--software-estop','--obstacle-review','--micro-obstacle-config',str(FIXTURE)])
    bridge_params=json.loads(bridge_config(args))['/**']['ros__parameters']
    port=free_port()
    bridge_params.update(port=port,command_topic='/tracking_test/output',
                         allowed_origins=['http://127.0.0.1:8081'],software_stop_directory=str(tmp_path/'journal'))
    params=tmp_path/'bridge.json'
    params.write_text(json.dumps({'/**':{'ros__parameters':bridge_params}}))
    tracker_cmd=dict(launch_plan(args,params))['guarded_tracker'].copy()
    tracker_cmd[tracker_cmd.index('--review-state')+1]=str(tmp_path/'review.json')
    tracker_cmd.insert(tracker_cmd.index('--ros-args'),'--fixture-geometry')
    tracker_cmd+=['-p','command_topic:=/tracking_test/output','-p','dry_run:=false',
                  '-p','reception_time_mode:=false','-p','expected_frame_id:=camera_optical_frame']
    wire=[]
    class InstrumentedPty(pty.FakeStm32):
        remote_owner = returns = 0
        def telemetry(self):
            super().telemetry()
            self.send(pty.frame(0x3C,self.sequence,struct.pack('<IIBB',self.tick(),self.returns,self.remote_owner,0x11)))
        def respond(self,data):
            if data[:2]==bytes((0xB5,0x5B)) and data[2] in (0x30,0x38):
                wire.append((time.monotonic_ns(),data[2],data[3],bytes(data[4:-2]).hex()))
            super().respond(data)

    async def run(stack):
        device=InstrumentedPty()
        stack.callback(device.close)
        assert Path(device.path).parent==Path('/dev/pts')
        def start(name,cmd):
            log=stack.enter_context((tmp_path/(name+'.log')).open('w'))
            proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT)
            def terminate():
                if proc.poll() is None:
                    proc.send_signal(signal.SIGCONT)
                    proc.terminate()
                    proc.wait(10)
            stack.callback(terminate)
            return proc
        driver_cmd=[str(native),'--ros-args','-p','drive_mode:=tracked_2wd','-p','serial_port:='+device.path,
                    '-p','software_stop_enabled:=true']
        # Isolate the test's deterministic owner and health fixture from native telemetry.
        for name in ('driver/status','telemetry/chassis','telemetry/probe','driver/control_authority'):
            driver_cmd+=['-r','/duct_robot/'+name+':=/native_fixture/'+name]
        driver=start('driver',driver_cmd)
        bridge_cmd=[sys.executable,str(CHASSIS/'src/duct_robot_web_bridge/scripts/web_bridge'),
                    '--ros-args','--params-file',str(params)]
        bridge=start('bridge',bridge_cmd)
        start('tracker',tracker_cmd)
        stack.enter_context(vision_process(tmp_path,'stop-24-depth',True))
        peer=Node('software_stop_fixture')
        stack.callback(peer.destroy_node)
        executor=SingleThreadedExecutor()
        executor.add_node(peer)
        stack.callback(executor.shutdown)
        h=SimpleNamespace(driver_enabled=True,sequence=0,probe_owner=0,authority_owner=0,authority_returns=0,peer=peer)
        for attr,cls,topic in [('driver_pub',DriverStatus,'/duct_robot/driver/status'),
                ('chassis_pub',ChassisTelemetry,'/duct_robot/telemetry/chassis'),
                ('probe_pub',ProbeTelemetry,'/duct_robot/telemetry/probe'),
                ('vision_pub',WeldTrackingError,'/weld_tracking/error'),
                ('authority_pub',ControlAuthorityState,'/duct_robot/driver/control_authority')]:
            setattr(h,attr,peer.create_publisher(cls,topic,1))
        hw_bit=False
        original=h.driver_pub
        class DriverHealth:
            def publish(self,m):
                if hw_bit:
                    m.robot_flags |= 2
                original.publish(m)
        h.driver_pub=DriverHealth()
        wheels=peer.create_publisher(WheelCommand,'/duct_robot/control/chassis',1)
        duty=peer.create_publisher(ProbeCommand,'/duct_robot/control/probe',1)
        peer.create_subscription(Float64MultiArray,'/probe_duty_controller/commands',
            lambda m:duty.publish(ProbeCommand(duty=[int(v) for v in m.data])),10)
        motion=[]
        def receiver(m):
            vx,wz=m.twist.linear.x,m.twist.angular.z
            motion.append((time.monotonic_ns(),vx,wz))
            # Test controller boundary, matching hardware.write's ordinary enable=true/stop=false.
            wheels.publish(WheelCommand(drive_mode=1,enable=True,stop=False,
                        velocity_radps=[-(vx+wz*.1075)/.02,-(vx-wz*.1075)/.02]))
        peer.create_subscription(TwistStamped,'/tracking_test/output',receiver,20)
        dp=peer.create_publisher(Image,'/d405/camera/depth/image_rect_raw',5)
        ip=peer.create_publisher(CameraInfo,'/d405/camera/depth/camera_info',5)
        scenario='flat'
        async def depths():
            while True:
                m,i=synthetic_messages(scenario,time.time_ns())
                ip.publish(i);dp.publish(m)
                await asyncio.sleep(.09)
        async def spin():
            while True:
                executor.spin_once(timeout_sec=0)
                await asyncio.sleep(.002)
        async def inspection(ws):
            while not ws.closed:
                await ws.send(json.dumps(dict(header=dict(robot_id='tank_inspection_robot',msg_type='status_update'),
                    payload=dict(capabilities=dict(operations={'vision.start':True}),
                                 vision=dict(service_id='fixture',status='running',diagnostics_fresh=True,
                                             capture_only=False,revision=1)))))
                await asyncio.sleep(.12)
        background=[asyncio.create_task(job) for job in (spin(),depths(),harness.Harness.health_loop(h))]
        try:
            async with contextlib.AsyncExitStack() as network:
                status=await network.enter_async_context(serve(inspection,'127.0.0.1',0))
                public=free_port()
                gateway=RobotGateway(camera_port=status.sockets[0].getsockname()[1],robot_port=port,
                                      public_ws_port=public,web_root=ROOT/'apps/web_console_chassis_tracking')
                async def serve_gateway():
                    return await network.enter_async_context(serve(gateway.websocket,'127.0.0.1',public,
                                                                    process_request=gateway.http_request))
                server=await serve_gateway()
                async with firefox(tmp_path,f'http://127.0.0.1:{public}/') as (js,refresh):
                    snap='RobotTrackingControl.snapshot()'
                    safety=snap+'?.software_stop'
                    review=snap+'?.obstacle_review'
                    rows=[]
                    async def get(expression):
                        return json.loads(await js('JSON.stringify(('+expression+')??null)'))
                    async def wait(expression):
                        deadline=time.monotonic()+12
                        while time.monotonic()<deadline:
                            if await js('Boolean('+expression+')'):
                                return
                            await asyncio.sleep(.04)
                        raise AssertionError((expression,await get(safety),await get(review),
                                              await js('document.getElementById("notice").textContent')))
                    async def click(id):
                        await wait('!document.getElementById('+json.dumps(id)+').disabled')
                        await js('document.getElementById('+json.dumps(id)+').click()')
                    async def capture(action):
                        state=await get(safety)
                        data=dict(action=action,safety=state,review=(await get(review) or {}).get('phase'),
                                  tracking=await get(snap+'?.tracking?.enabled'),wire_count=len(wire),
                                  controller=motion[-1] if motion else None,observed_ns=str(time.monotonic_ns()))
                        rows.append(data)
                        (tmp_path/'events.json').write_text(json.dumps(rows,indent=2))
                        (tmp_path/'pty.json').write_text(json.dumps(wire))
                        print('STOP24',action,state['request_id'],state['driver'],state['latched'],flush=True)
                        return state
                    async def reset():
                        await click('software-reset')
                        await wait(safety+'?.latched===false')
                    async def accepted():
                        await wait(safety+'?.driver==="host_stop_written" && '+safety+'?.latched')
                    def nonzero(w):
                        return w[1]==0x30 and any(struct.unpack('<ffB',bytes.fromhex(w[3]))[:2])
                    await accepted()
                    await reset()
                    await wait(review+'?.recovery_block===""')
                    await click('review-finish')
                    await wait(review+'?.phase==="awaiting_enable"')
                    await click('review-resume')
                    await wait(snap+'?.tracking?.enabled')
                    await asyncio.sleep(.2)
                    assert any(nonzero(w) for w in wire)
                    await click('software-stop')
                    await accepted()
                    await wait(snap+'?.tracking?.enabled===false')
                    a=await capture('A moving, operator stop and native driver receipt')
                    assert not a['stm32_correlated'] and a['physical_standstill'] is None
                    rx=int(a['receipt']['host_rx_ns'])
                    assert any(w[0]>=rx and w[1:3]==(0x30,a['receipt']['wheel_sequence'])
                               and bytes.fromhex(w[3])[-1]&2 for w in wire)
                    assert any(w[0]>=rx and w[1:3]==(0x38,a['receipt']['probe_sequence']) and int(w[3],16)==0
                               for w in wire)
                    wheels.publish(WheelCommand(drive_mode=1,velocity_radps=[2.,2.],enable=True))
                    await asyncio.sleep(.28)
                    assert not any(nonzero(w) for w in wire if w[0]>=int(a['receipt']['wheel_written_ns']))
                    await click('software-stop')
                    await refresh()
                    await wait(safety+'?.request_id==='+json.dumps(a['request_id']))
                    await capture('A duplicate and refreshed page')
                    await reset()
                    assert not await get(snap+'?.tracking.enabled')

                    driver.send_signal(signal.SIGSTOP)
                    await click('software-stop')
                    await wait(safety+'?.driver==="driver_response_timeout"')
                    hw_bit=True
                    await wait(safety+'?.stm32_latched===true')
                    b=await capture('B no driver reply; independent hardware bit set')
                    assert b['request_id']!=a['request_id'] and b['receipt'] is None
                    server.close()
                    await server.wait_closed()
                    await wait('!'+snap)
                    assert '连接中断' in await js('document.getElementById("software-request").textContent')
                    server=await serve_gateway()
                    await wait(safety+'?.request_id==='+json.dumps(b['request_id']))
                    await capture('B gateway reconnected, no motion')
                    hw_bit=False
                    driver.send_signal(signal.SIGCONT)
                    await accepted()
                    await reset()

                    scenario='h3'
                    await wait(review+'?.phase==="pending"')
                    event19=await get(review+'.event_id')
                    h.authority_owner=device.remote_owner=1
                    await wait(snap+'?.remote_takeover?.active')
                    await click('software-stop')
                    await accepted()
                    c=await capture('C #19 active and remote owner, stop accepted')
                    assert (await get(review+'.event_id'))==event19
                    h.authority_owner=device.remote_owner=0
                    h.authority_returns+=1
                    device.returns=h.authority_returns
                    await reset()
                    assert (await get(review+'.phase'))=='pending'
                    await capture('C #24 reset; #19 still blocks tracking')
                    await click('software-stop')
                    await accepted()
                    scenario='flat'
                    await wait(review+'?.recovery_block===""')
                    await click('review-finish')
                    await wait(review+'?.phase==="awaiting_enable"')
                    d=await capture('C #19 finished; #24 remains latched')
                    assert d['latched'] and not await get(snap+'?.tracking.enabled')
                    old_epoch=d['epoch']
                    bridge.kill();await asyncio.to_thread(bridge.wait,5)
                    await wait('!'+snap)
                    bridge=start('bridge-restarted',bridge_cmd)
                    await wait(safety+'?.epoch && '+safety+'.epoch!=='+json.dumps(old_epoch))
                    await accepted()
                    assert (await get(safety+'.request_id'))==d['request_id']
                    old=dict(event_id=d['request_id'],epoch=old_epoch)
                    rejected=await js('RobotTrackingControl.request("safety.reset",'+json.dumps(old)+').catch(e=>e.message)')
                    assert rejected=='stale_stop_event',rejected
                    prior_driver=(await get(safety+'.receipt.driver_epoch'))
                    driver.kill();await asyncio.to_thread(driver.wait,5)
                    await wait(safety+'?.driver!=="host_stop_written"')
                    # Simulate a late service reply that carries the previous event ID.
                    from duct_robot_msgs.srv import HostMotionStop
                    def old_receipt(req,res):
                        res.accepted=res.latched=True
                        res.event_id=a['request_id']
                        res.driver_epoch=int(a['receipt']['driver_epoch'])
                        res.hold_received_ns=int(a['receipt']['host_rx_ns'])
                        res.wheel_written_ns=int(a['receipt']['wheel_written_ns'])
                        return res
                    stale=peer.create_service(HostMotionStop,'/duct_robot/driver/host_motion_stop',old_receipt)
                    await wait(safety+'?.driver==="driver_event_unconfirmed"')
                    await capture('D delayed receipt rejected; stale reset rejected after bridge restart')
                    peer.destroy_service(stale)
                    driver=start('driver-restarted',driver_cmd)
                    await accepted()
                    assert (await get(safety+'.receipt.driver_epoch'))!=prior_driver
                    await refresh()
                    await wait(safety+'?.request_id==='+json.dumps(d['request_id']))
                    await capture('D native driver restarted, current event re-established')
                    await reset()
                    await capture('D explicit reset; tracking still disabled')
                    assert not any(nonzero(w) for w in wire if w[0]>rx+250_000_000)
                    # Explicit fresh manual commands after reset, with both existing ROS leases active.
                    manual_start=time.monotonic_ns()
                    async def manual():
                        for _ in range(15):
                            for action,param in (('chassis.move',{'vx':.04,'wz':0.}),('probe.move',{'duty':[180,0]})):
                                result=await js('RobotTrackingControl.request('+json.dumps(action)+','+
                                                json.dumps(param)+').then(x=>x.status).catch(e=>e.message)')
                                assert result=='completed',result
                            if (any(nonzero(w) for w in wire if w[0]>=manual_start) and
                                    any(w[1]==0x38 and int(w[3],16)!=0 for w in wire if w[0]>=manual_start)):
                                return
                            await asyncio.sleep(.04)
                        raise AssertionError('manual wheel/PWM did not reach PTY')
                    await manual()
                    await click('software-stop')
                    await accepted()
                    m=await capture('manual wheel and probe leases revoked')
                    await asyncio.sleep(.4)
                    after=int(m['receipt']['probe_written_ns'])
                    assert not any(nonzero(w) or (w[1]==0x38 and int(w[3],16)!=0) for w in wire if w[0]>after)
                    assert not any(cmd in (0x60,0x61) for cmd,_ in device.commands)
        finally:
            for task in background:
                task.cancel()
            await asyncio.gather(*background,return_exceptions=True)
    rclpy.init(args=[])
    try:
        with contextlib.ExitStack() as stack:
            asyncio.run(run(stack))
    finally:
        rclpy.shutdown()
