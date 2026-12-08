"""Stop tasks through their existing fixed local control endpoints. No device or process teardown."""
import asyncio
import contextlib
import json
import uuid

from websockets.legacy.client import connect

ORIGIN = 'http://127.0.0.1:8080'
ENDPOINTS = {'inspection': 'ws://127.0.0.1:9001/ws/inspection', 'robot': 'ws://127.0.0.1:9002',
             'slam': 'ws://127.0.0.1:8082/ws'}
COLLECTING = {'preflighting', 'starting', 'recording', 'stopping', 'finalizing'}
BUSY = {'starting', 'running', 'playing', 'paused', 'stopping', 'saving'}


class Link:
    def __init__(self, socket, name, token):
        self.socket, self.name, self.token = socket, name, token
        self.state = {}
        self.revision = 0
        self.changed = asyncio.Event()
        self.pending = {}
        self.error = None

    async def read(self):
        try:
            async for raw in self.socket:
                packet = json.loads(raw)
                p = packet.get('payload', packet)
                kind = packet.get('header', {}).get('msg_type', packet.get('type'))
                if kind == 'response':
                    future = self.pending.get(p.get('request_id'))
                    if future and not future.done():
                        if p.get('status') == 'completed' or p.get('ok') is True:
                            future.set_result(p)
                        elif p.get('status') == 'failed' or p.get('ok') is False or p.get('status') == 'rejected':
                            future.set_exception(ValueError(str(p.get('error') or p.get('reason') or '操作未获确认')))
                key = {'inspection':'task', 'robot':'tracking', 'slam':'state'}[self.name]
                if kind in ('status_update', 'status') and key in p:
                    self.state = p
                    self.revision += 1
                    self.changed.set()
        finally:
            self.error = '与' + self.name + '的控制连接已断开'
            self.changed.set()
            for future in self.pending.values():
                if not future.done():
                    future.set_exception(ConnectionError(self.error))

    async def until(self, predicate, newer=0):
        while True:
            if self.error:
                raise ConnectionError(self.error)
            if self.revision > newer and predicate(self.state):
                return self.state
            self.changed.clear()
            await asyncio.wait_for(self.changed.wait(), 6)

    async def command(self, action, parameters=None, session=None):
        rid = uuid.uuid4().hex
        if self.name == 'slam':
            packet = dict(op=action, request_id=rid, session_id=session, params={})
        else:
            packet = dict(header=dict(robot_id='tank_inspection_robot', msg_type='command'),
                          payload=dict(action=action, client_id='console-stop', request_id=rid,
                                       parameters=parameters or {}, token=self.token))
        wait = self.pending[rid] = asyncio.get_running_loop().create_future()
        try:
            await self.socket.send(json.dumps(packet))
            return await asyncio.wait_for(wait, 90)
        finally:
            self.pending.pop(rid, None)


async def stop_inspection(link, root):
    initial = await link.until(lambda s: True)
    task = initial['task']
    run = task.get('run_id') if task['status'] in COLLECTING else None

    async def collection():
        nonlocal run
        try:
            await link.command('collection.stop', {'run_id':run} if run else {})
        except ValueError as exc:
            # The recorder sets the measurement cancellation flag before this reply.
            if '正在停止并封存' not in str(exc):
                raise
        state = await link.until(lambda s: s['task']['status'] not in COLLECTING and
                                 s['measurement']['status'] not in ('running','stopping'), newer=first)
        if task['status'] in COLLECTING:
            run = run or state['task'].get('run_id')
            if run:
                from console_recordings import RUN, registration
                if not RUN.fullmatch(run):
                    raise ValueError("采集服务返回的批次编号无效")
                marker = registration(root / run, run)
                if marker.get('mcap_valid') is not True or marker.get('mcap_status') != 'closed':
                    raise ValueError('录包校验未通过，已保留文件 ' + run)
                return '采集已封口 ' + run + ('（部分数据缺失）' if not marker.get('complete') else '')
        return '采集、测厚已停止'

    async def visual():
        s = await link.until(lambda s: not s['vision'].get('busy'))
        if s['vision']['status'] in BUSY:
            await link.command('vision.stop')
            await link.until(lambda s: not s['vision'].get('busy') and s['vision']['status'] == 'stopped')
        return '视觉已停止'

    async def replay():
        state = await link.until(lambda s: True, newer=first)
        if state['replay']['status'] in BUSY:
            if state['replay']['status'] != 'stopping':
                await link.command('replay.stop')
            await link.until(lambda s: s['replay']['status'] not in BUSY)
        return '回放已停止'

    async def training():
        s = await link.until(lambda s: not s.get('models', {}).get('busy'))
        if s.get('models', {}).get('running'):
            await link.command('model.cancel', {'job_id': s['models']['job_id']})
            await link.until(lambda s: not s['models'].get('running'))
        return '训练已停止'

    async def mission():
        state = initial['mission']
        if state['status'] not in ('idle','loaded','cancelled','stopped','completed','shadow_completed'):
            await link.command('mission.stop')
            await link.until(lambda s: s['mission']['status'] in ('stopped','cancelled','completed','shadow_completed'))
            return '巡检任务已停止'
        return '巡检任务空闲'

    first = link.revision
    operations = {'采集与测厚':collection, '视觉':visual, '回放':replay, '训练':training}
    if initial.get('mission', {}).get('enabled'):
        operations['巡检任务'] = mission
    results = await asyncio.gather(*(operation() for operation in operations.values()), return_exceptions=True)
    errors = [f'{label}：{str(v) or type(v).__name__}' for label,v in
              zip(operations, results) if isinstance(v, Exception)]
    if errors:
        raise ValueError('。'.join([s for s in results if isinstance(s,str)] + errors))
    return '。'.join(results)


async def stop_robot(link, _root):
    await link.until(lambda s: True)
    # Leave firmware ownership and the magnetic attachment unchanged. Use normal stop commands.
    async def stop(action):
        for attempt in range(8):
            try:
                await link.command(action)
                return
            except ValueError as exc:
                if not any(reason in str(exc) for reason in ('another_web_client_owns_domain','tracking_request_in_progress')) or attempt == 7:
                    raise
                await asyncio.sleep(.35)
    actions = ['chassis.stop', 'tracking.stop']
    if link.state['capabilities']['operations'].get('probe.stop'):
        actions.append('probe.stop')
    results = await asyncio.gather(*(stop(action) for action in actions), return_exceptions=True)
    failures = [f'{action}：{error}' for action,error in zip(actions,results) if isinstance(error,Exception)]
    if failures:
        raise ValueError('。'.join(failures))
    state = await link.until(lambda s: s['tracking'].get('fresh') and not s['tracking'].get('enabled'), newer=link.revision)
    if state.get('remote_takeover',{}).get('active'):
        return '网页运动任务已停止，遥控器持有控制权'
    return ('底盘网页控制与循迹已停止' if state.get('driver',{}).get('connected') else
            '底盘网页控制与循迹已停止，驱动反馈未连接')


async def stop_slam(link, _root):
    s = await link.until(lambda s: True)
    if s['state'] not in BUSY:
        return '建图空闲'
    sid = s['session_id']
    if s['state'] not in ('stopping','saving'):
        await link.command('stop', session=sid)
    s = await link.until(lambda s: s.get('session_id')==sid and s['state'] not in BUSY)
    if s['state'] != 'stopped':
        raise ValueError(s.get('error') or '建图保存未确认')
    return '建图已结束' + ('，保存结果已返回' if s.get('save') else '')


async def stop_endpoint(name, operation, root, token):
    async with connect(ENDPOINTS[name], origin=ORIGIN, open_timeout=4, close_timeout=1,
                       max_size=8*1024*1024, compression=None) as ws:
        link = Link(ws, name, token)
        reader = asyncio.create_task(link.read())
        try:
            return await asyncio.wait_for(operation(link, root), 150)
        finally:
            reader.cancel()
            with contextlib.suppress(asyncio.CancelledError, ConnectionError):
                await reader


async def stop_all(root, token, report):
    async def one(name, operation):
        try:
            message = await stop_endpoint(name, operation, root, token)
            report(name, True, message)
        except Exception as exc:
            report(name, False, str(exc) or type(exc).__name__)
    await asyncio.gather(one('robot', stop_robot), one('inspection', stop_inspection), one('slam', stop_slam))
