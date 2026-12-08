"""Three operator events through Firefox, the shipped robot page/gateway, DDS and the mock sink."""
import asyncio
import contextlib
from collections import deque
import json
import signal
import socket
import subprocess
import time
from unittest.mock import patch

import pytest
from websockets.legacy.client import connect
from websockets.legacy.server import serve

from test_micro_obstacle_ros import ROOT, CHASSIS, FIXTURE, from_path, synthetic_messages, vision_process, isolated


def free_port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0))
        return sock.getsockname()[1]


@contextlib.asynccontextmanager
async def firefox(directory, url):
    """Drive the native headless browser using its WebDriver BiDi endpoint."""
    profile = directory/'firefox'
    profile.mkdir()
    # Keep the unrelated SLAM iframe and default machine ports outside this offline session.
    (profile/'user.js').write_text('user_pref("network.security.ports.banned", "8082,9001,9002,9003");')
    port = free_port()
    with (directory/'browser.log').open('w') as log:
        proc = subprocess.Popen(['firefox','--headless','--no-remote','--profile',str(profile),
                                 '--remote-debugging-port',str(port),'about:blank'],stdout=log,stderr=log)
        try:
            for _ in range(150):
                try:
                    ws = await connect(f'ws://127.0.0.1:{port}/session')
                    break
                except OSError:
                    if proc.poll() is not None:
                        raise RuntimeError('Firefox exited')
                    await asyncio.sleep(.1)
            else:
                raise RuntimeError('Firefox unavailable')
            async with contextlib.AsyncExitStack() as sockets:
                sockets.push_async_callback(ws.close)
                seq = 0
                async def call(method, **params):
                    nonlocal seq
                    seq += 1
                    await ws.send(json.dumps(dict(id=seq,method=method,params=params)))
                    while True:
                        reply = json.loads(await asyncio.wait_for(ws.recv(),10))
                        if reply.get('id') == seq:
                            assert reply['type'] == 'success', reply
                            return reply['result']
                await call('session.new',capabilities={})
                ctx = (await call('browsingContext.getTree'))['contexts'][0]['context']
                child = None
                async def evaluate(context, expression):
                    result = await call('script.evaluate',target={'context':context},expression=expression,awaitPromise=True)
                    assert result['type']=='success',result
                    return result['result'].get('value')
                async def navigate():
                    nonlocal child
                    await call('browsingContext.navigate',context=ctx,url=url,wait='complete')
                    await evaluate(ctx, '''document.querySelector('nav [data-view="chassis"]').click()''')
                    for _ in range(80):
                        children = (await call('browsingContext.getTree',root=ctx))['contexts'][0]['children']
                        found = next((c for c in children if '/robot/index.html?ws=' in c['url']),None)
                        if found:
                            child = found['context']
                            return
                        await asyncio.sleep(.05)
                    raise AssertionError('chassis tab unavailable')
                async def js(expression):
                    return await evaluate(child,expression)
                await navigate()
                yield js,navigate
        finally:
            proc.terminate()
            await asyncio.to_thread(proc.wait,10)


@isolated
def test_corrupt_snapshot_requires_new_evidence_and_bound_enable(tmp_path, monkeypatch):
    import rclpy
    from rclpy.parameter import Parameter
    from std_srvs.srv import SetBool
    from test_micro_obstacle import CONFIG
    from tools.vision.run_guarded_tracker import GuardedTracker
    monkeypatch.setenv('XDG_CONFIG_HOME',str(tmp_path))
    path = tmp_path/'state.json'
    path.write_text('{"first":')
    rclpy.init(args=[])
    try:
        tracker = GuardedTracker(CONFIG,fixture=True,review_state=path,parameter_overrides=[
            Parameter('command_topic',value='/tracking_test/output')])
        try:
            assert tracker.review.pending and tracker.review.record['phase']=='recovery_check'
            assert tracker.review.record['reason']=='restart_state_unconfirmed'
            assert tracker.review.record['first'] is None
            assert tracker.review.apply('finish') == (False,'control_authority_unconfirmed')
            reply = tracker.on_enable(SetBool.Request(data=True),SetBool.Response())
            assert not reply.success and reply.message=='event_bound_start_required'
            assert not tracker.core.enabled
        finally:
            tracker.destroy_node()
    finally:
        rclpy.shutdown()


@isolated
def test_operator_disposition(tmp_path, monkeypatch):
    import rclpy
    from rclpy.parameter import Parameter
    from duct_robot_msgs.msg import WeldTrackingError, ControlAuthorityState
    from geometry_msgs.msg import TwistStamped
    from sensor_msgs.msg import Image, CameraInfo
    from std_msgs.msg import Bool
    from duct_robot_web_bridge.node import WebBridgeNode
    from tools.robot_gateway import RobotGateway
    from tools.robot_session import arguments, bridge_config, launch_plan
    monkeypatch.setenv('XDG_CONFIG_HOME',str(tmp_path))
    hmod = from_path('bridge_test_peer',CHASSIS/'src/duct_robot_web_bridge/test/test_bridge_ros_ws.py')
    args = arguments(['--obstacle-review','--micro-obstacle-config',str(FIXTURE)])
    assert json.loads(bridge_config(args))['/**']['ros__parameters']['obstacle_review_enabled']
    plan = dict(launch_plan(args,tmp_path/'bridge.json'))
    assert 'start_tracking:=false' in plan['robot']
    cmd = plan['guarded_tracker'].copy()
    cmd[cmd.index('--review-state')+1] = str(tmp_path/'state.json')
    cmd.insert(cmd.index('--ros-args'),'--fixture-geometry')
    cmd += ['-p','dry_run:=false','-p','command_topic:=/tracking_test/output',
            '-p','expected_frame_id:=camera_optical_frame','-p','reception_time_mode:=false']

    def bridge(parameter_overrides):
        return WebBridgeNode(parameter_overrides=[
            *[p for p in parameter_overrides if p.name!='command_topic'],
            Parameter('obstacle_review_enabled',value=True),Parameter('command_topic',value='/tracking_test/output'),
            Parameter('allowed_origins',value=['http://127.0.0.1:8081'])])

    async def run():
        with patch.object(hmod,'WebBridgeNode',bridge):
            h = hmod.Harness()
        h.peer.create_subscription(TwistStamped,'/tracking_test/output',h.commands.append,20)
        h.vision_pub = h.peer.create_publisher(WeldTrackingError,'/weld_tracking/error',1)
        h.authority_pub = h.peer.create_publisher(ControlAuthorityState,'/duct_robot/driver/control_authority',1)
        dp = h.peer.create_publisher(Image,'/d405/camera/depth/image_rect_raw',5)
        ip = h.peer.create_publisher(CameraInfo,'/d405/camera/depth/camera_info',5)
        inhibits = []
        h.peer.create_subscription(Bool,'/weld_tracking/inhibit',lambda m:inhibits.append(m.data),20)
        estop = False
        driver = h.driver_pub
        class DriverFixture:
            def publish(self,msg):
                if estop:
                    msg.robot_flags |= 2
                driver.publish(msg)
        h.driver_pub = DriverFixture()
        scenario = 'flat'
        published = deque(maxlen=128)
        def depth(case,stamp=None):
            msg,info = synthetic_messages('h3' if case=='sim12' else case,stamp or time.time_ns())
            if case=='sim12':
                import numpy as np
                raw = np.frombuffer(msg.data,dtype='<u2').copy()
                raw[raw==97] = 88  # Nominal 100 mm plane, 12 mm simulated raised return.
                msg.data = raw.tobytes()
            published.append((msg,info))
            ip.publish(info)
            dp.publish(msg)
        async def feed():
            while True:
                if scenario:
                    depth(scenario)
                await asyncio.sleep(.09)
        def status():
            return h.node.extra_status()['obstacle_review']
        def bind():
            return {k:status()[k] for k in ('event_id','ticket')}
        rows = []
        def record(round_id, action, result=None):
            s=status()
            item=dict(round=round_id,action=action,result=result,event_id=s['event_id'],phase=s['phase'],
                      first=s['first'],latest=s['latest'],reason=s['reason'],gate=s['gate_reason'],
                      blocker=s['recovery_block'],zero_stamp=s['controller_zero_stamp_ns'],
                      receiver_stamp_ns=(h.commands[-1].header.stamp.sec*10**9 +
                                         h.commands[-1].header.stamp.nanosec) if h.commands else None,
                      tracking_enabled=h.node.tracking_status['enabled'],arbiter=h.node.tracking_status['reason'],
                      hardware_estop=s['hardware_estop'],physical_standstill=s['physical_standstill'],
                      owner=h.node.authority_status['chassis_owner'],
                      output=[h.commands[-1].twist.linear.x,h.commands[-1].twist.angular.z] if h.commands else None)
            if s['first'] and not (tmp_path/(s['event_id']+'.depth.cdr')).exists():
                from rclpy.serialization import serialize_message
                stamp = int(s['first']['source']['stamp_ns'])
                image,info = next((m,i) for m,i in published if
                                  m.header.stamp.sec*10**9 + m.header.stamp.nanosec == stamp)
                for kind,msg in (('depth',image),('camera_info',info)):
                    (tmp_path/(s['event_id']+'.'+kind+'.cdr')).write_bytes(serialize_message(msg))
            rows.append(item)
            (tmp_path/'events.json').write_text(json.dumps(rows,indent=2))
            print('REVIEW',round_id,action,s['phase'],item['arbiter'],item['output'],flush=True)
        async def wait(predicate):
            await h.wait(predicate,timeout=12)
        def stopped():
            return h.commands and h.commands[-1].twist.linear.x==h.commands[-1].twist.angular.z==0
        def first_stop_index():
            opened = int(status()['opened_ns'])
            return next(i for i,m in enumerate(h.commands) if
                        m.header.stamp.sec*10**9 + m.header.stamp.nanosec >= opened and
                        m.twist.linear.x == m.twist.angular.z == 0)
        def no_motion(mark):
            assert h.commands[mark:]
            assert all(m.twist.linear.x==m.twist.angular.z==0 for m in h.commands[mark:])
        async def inspection_status(ws):
            # Only the read-only Operations status is simulated. The D405 process below consumes DDS depth.
            while not ws.closed:
                obs=status().get('latest') or {}
                packet=dict(header=dict(robot_id='tank_inspection_robot',msg_type='status_update'),
                    payload=dict(capabilities=dict(operations={'vision.start':True}),vision=dict(
                        service_id='offline-inspection',status='running' if obs.get('source') else 'starting',
                        diagnostics_fresh=True,revision=1,capture_only=False)))
                await ws.send(json.dumps(packet))
                await asyncio.sleep(.1)
        def tracker(stack, name):
            log=stack.enter_context((tmp_path/(name+'.log')).open('w'))
            proc=subprocess.Popen(cmd,stdout=log,stderr=log)
            def end():
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                    proc.wait(10)
            stack.callback(end)
            return proc
        await h.start()
        task=asyncio.create_task(feed())
        try:
            async with contextlib.AsyncExitStack() as network:
                inspection=await network.enter_async_context(serve(inspection_status,'127.0.0.1',0))
                gateway=RobotGateway(camera_port=inspection.sockets[0].getsockname()[1],
                                     robot_port=h.port,web_root=ROOT/'apps/web_console_chassis_tracking')
                server=await network.enter_async_context(serve(gateway.websocket,'127.0.0.1',0,process_request=gateway.http_request))
                port=server.sockets[0].getsockname()[1]
                endpoint=f'ws://127.0.0.1:{port}/ws/robot'
                gateway.public_ws_port=port
                url=f'http://127.0.0.1:{port}/'
                async with firefox(tmp_path,url) as (js,refresh):
                    async def click(name,expect=None):
                        for _ in range(75):
                            if await js(f'!document.getElementById("review-{name}").disabled'):
                                break
                            await asyncio.sleep(.04)
                        else:
                            raise AssertionError(('disabled',name,await js('document.body.innerText')))
                        await js(f'document.getElementById("review-{name}").click()')
                        if expect:
                            await wait(lambda: status().get('phase')==expect)
                    async def request(action,params):
                        return json.loads(await js('RobotTrackingControl.request('+
                            json.dumps(action)+','+json.dumps(params)+').catch(e=>({reason:e.message,status:"failed"})).then(JSON.stringify)'))
                    async def phase(name):
                        await wait(lambda:status().get('phase')==name)
                    async def finish_start():
                        await wait(lambda: status().get('recovery_block')=='')
                        await click('finish','awaiting_enable')
                        assert not h.node.tracking_status['enabled']
                        await click('resume','closed')
                        await wait(lambda:h.commands and h.commands[-1].twist.linear.x>0)
                    with contextlib.ExitStack() as stack:
                        process=tracker(stack,'tracker-before')
                        vision=stack.enter_context(contextlib.ExitStack())
                        vision.enter_context(vision_process(tmp_path,'sim-depth-19-1',True))
                        await phase('recovery_check')
                        await finish_start()
                        scenario='h2'
                        await phase('pending')
                        await wait(lambda:stopped() and status()['controller_zero_stamp_ns'])
                        a=bind()
                        record('A','obstacle')
                        async with connect(endpoint) as other:
                            denied=await h.command(other,'tracking.obstacle.review',dict(**a,decision='hold'))
                            assert denied['reason']=='another_web_client_owns_control',denied
                            record('A','other browser rejected',denied)
                        await click('hold','held')
                        record('A','hold')
                        scenario='flat'
                        await wait(lambda:status()['recovery_block']=='')
                        assert not h.node.tracking_status['enabled']
                        estop=True
                        await wait(lambda:status()['hardware_estop'] is True)
                        denied=await request('tracking.obstacle.review',dict(**bind(),decision='finish'))
                        assert denied['reason']=='chassis_safety_locked',denied
                        record('A','finish rejected with STM32 estop',denied)
                        estop=False
                        await wait(lambda:status()['recovery_block']=='')
                        await click('finish','awaiting_enable')
                        record('A','finish')
                        await click('resume','closed')
                        await wait(lambda:h.commands[-1].twist.linear.x>0)
                        record('A','explicit start')

                        scenario='h3'
                        await phase('pending')
                        await wait(lambda:stopped() and status()['controller_zero_stamp_ns'])
                        mark=first_stop_index()
                        b=bind()
                        assert a['event_id']!=b['event_id']
                        first=status()['first']
                        record('B','obstacle')
                        await request('tracking.stop',{})
                        await wait(lambda:inhibits and inhibits[-1] is True)
                        deny=await request('tracking.start',bind())
                        assert deny['status']=='failed',deny
                        await wait(lambda:inhibits[-1] is False)
                        record('B','web inhibit cleared; start rejected',deny)
                        async with connect(endpoint) as other:
                            params=dict(**b,decision='finish')
                            denied=await h.command(other,'tracking.obstacle.review',params,request='B-double')
                            duplicate=await h.command(other,'tracking.obstacle.review',params,request='B-double')
                            assert denied['reason']=='obstacle_still_present' and duplicate['duplicate']
                            record('B','repeated finish',duplicate)
                        scenario='missing'
                        await wait(lambda:status()['latest'].get('state')=='unknown')
                        denied=await request('tracking.obstacle.review',dict(**bind(),decision='finish'))
                        assert denied['status']=='failed',denied
                        record('B','unknown',denied)
                        scenario=None
                        depth('flat',int(first['source']['stamp_ns'])-1)
                        await wait(lambda:status().get('observation_unknown')=='source_expired')
                        record('B','late clear and expiry')
                        depth('flat')
                        await wait(lambda:status()['recovery_block']=='awaiting_two_fresh_clear_frames')
                        denied=await request('tracking.obstacle.review',dict(**bind(),decision='finish'))
                        assert denied['status']=='failed'
                        await refresh()
                        await wait(lambda:status()['first']==first)
                        for _ in range(80):
                            if first['source']['stamp_ns'] in (await js('document.getElementById("review-values").textContent')):
                                break
                            await asyncio.sleep(.05)
                        else:
                            raise AssertionError('refresh lost first frame')
                        no_motion(mark)
                        record('B','single clear and page refresh; first frame retained',
                               dict(nonzero_outputs=0,commands_checked=len(h.commands)-mark))
                        before_return=bind()
                        h.authority_returns+=1  # A short takeover between two received owner samples.
                        await wait(lambda:bind()!=before_return)
                        denied=await request('tracking.obstacle.review',dict(**before_return,decision='hold'))
                        assert denied['reason']=='stale_obstacle_event',denied
                        record('B','short takeover invalidates the old ticket',denied)
                        no_motion(mark)
                        scenario='flat'
                        await finish_start()
                        record('B-to-C','fresh clear, authorized finish and explicit new start')

                        scenario='sim12'
                        await phase('pending')
                        await wait(lambda:stopped() and status()['controller_zero_stamp_ns'])
                        mark=first_stop_index()
                        first=status()['first']
                        assert first['candidates'][0]['height_mm']==pytest.approx(12,abs=.01)
                        assert status()['event_id'] not in (a['event_id'],b['event_id'])
                        record('C','simulated 12 mm obstacle')
                        await click('manual','manual')
                        old=bind()
                        record('C','transfer to manual')
                        h.authority_owner=1
                        await wait(lambda:h.node.remote_chassis and status()['remote_count'] is not None)
                        record('C','RC takeover')
                        await asyncio.to_thread(vision.close)
                        await wait(lambda:status().get('observation_unknown')=='source_expired')
                        assert status()['first']==first and not h.node.tracking_status['enabled']
                        record('C','vision process stopped')
                        vision.enter_context(vision_process(tmp_path,'sim-depth-19-2',True))
                        await wait(lambda:(status()['latest'].get('source') or {}).get('session')=='sim-depth-19-2')
                        assert status()['first']==first
                        record('C','vision restarted')
                        process.kill()
                        await asyncio.to_thread(process.wait,10)
                        await wait(lambda:not status()['fresh'])
                        tracker(stack,'tracker-after')
                        await wait(lambda:status()['fresh'] and status().get('phase')=='pending' and
                                   status()['ticket'].partition('.')[0]!=old['ticket'].partition('.')[0])
                        assert status()['event_id']==old['event_id'] and status()['first']==first
                        record('C','arbiter restarted, evidence restored')
                        async with connect(endpoint) as other:
                            for stale in (old,b):
                                denied=await h.command(other,'tracking.obstacle.review',dict(**stale,decision='finish'))
                                assert denied['reason']=='stale_obstacle_event',denied
                                record('C','pre-restart confirmation' if stale is old else 'prior event confirmation',denied)
                            denied=await h.command(other,'tracking.obstacle.review',dict(**bind(),decision='finish'))
                            assert denied['reason']=='remote_owns_chassis',denied
                            record('C','current request denied under RC',denied)
                        h.authority_owner=0
                        await asyncio.sleep(.2)
                        assert h.node.remote_chassis
                        h.authority_returns+=1
                        await wait(lambda:not h.node.remote_chassis and status()['remote_count'] is None)
                        scenario='flat'
                        await wait(lambda:status()['recovery_block']=='')
                        await click('finish','awaiting_enable')
                        no_motion(mark)
                        record('C','confirmed handback and finish; awaits explicit start',
                               dict(nonzero_outputs=0,commands_checked=len(h.commands)-mark))
                        assert status()['physical_standstill'] is None
        finally:
            task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await task
            await h.close()
    rclpy.init(args=[])
    try:
        asyncio.run(run())
    finally:
        rclpy.shutdown()
