"""Real browser + existing status envelope; no control actions or hardware backend."""
import asyncio
import importlib.util
import threading
import json
import os
from pathlib import Path

import pytest

ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('mission_browser_helpers',ROOT/'tests/system/test_websocket_console.py')
helpers=importlib.util.module_from_spec(spec);spec.loader.exec_module(helpers)
browser=helpers.browser


@pytest.mark.parametrize('app',['web_console','web_console_chassis_tracking'])
def test_status_envelope_progress_and_original_console(browser,app):
    from aiohttp import web
    loop=asyncio.new_event_loop();ready=threading.Event();info={};clients=set()
    packet=dict(header=dict(robot_id='tank_inspection_robot',msg_type='status_update'),payload={})
    async def websocket(request):
        ws=web.WebSocketResponse();await ws.prepare(request);clients.add(ws)
        try:
            await ws.send_json(packet)
            async for _ in ws: pass
        finally:clients.discard(ws)
        return ws
    async def start():
        application=web.Application();application.router.add_get('/ws',websocket)
        application.router.add_get('/',lambda _:web.FileResponse(ROOT/'apps'/app/'index.html'))
        application.router.add_static('/',ROOT/'apps'/app)
        runner=web.AppRunner(application);await runner.setup();site=web.TCPSite(runner,'127.0.0.1',0);await site.start()
        async def tick():
            while True:
                for ws in list(clients):await ws.send_json(packet)
                await asyncio.sleep(.2)
        info.update(runner=runner,port=site._server.sockets[0].getsockname()[1],ticker=asyncio.create_task(tick()));ready.set()
    def serve():asyncio.set_event_loop(loop);loop.run_until_complete(start());loop.run_forever()
    thread=threading.Thread(target=serve);thread.start();assert ready.wait(10)
    try:
        browser.open(f'http://127.0.0.1:{info["port"]}/?ws=ws://127.0.0.1:{info["port"]}/ws')
        browser.wait('window.tankConsole.snapshot().connected')
        assert browser.js('return !document.getElementById("mission-status-panel").open')
        browser.js('document.querySelector("[data-view=collection]").click()')
        browser.wait('document.getElementById("mission-state").textContent.includes("未启用")')
        packet['payload']['mission']=dict(schema_version='tank_mission_execution_v1',mode='mock',status='paused',
            mission_id='synthetic-browser',physical_execution=False,inspection_complete=False,reason='line_lost',
            progress={'W-L1':dict(status='partial_valid',valid_intervals_m=[[0,1]],remaining_intervals_m=[[1,3]],rescan_intervals_m=[[1,2]])})
        browser.wait('document.getElementById("mission-state").textContent.includes("paused")')
        assert browser.js('return document.getElementById("mission-progress").textContent.includes("未完成 [[1,3]]")')
        assert browser.js('return document.getElementById("mission-state").textContent.includes("检测未完成")')
        packet['payload']['mission']['progress']['W-L1']['pending_intervals_m']=[[2,3]]
        packet['payload']['mission']['interfaces']={'target_binding':dict(source_kind='manual',fresh=False,
            evidence_ref={'source_ref':'operator-review.json'})}
        browser.wait('document.getElementById("mission-progress").textContent.includes("待确认 [[2,3]]")')
        assert browser.js('return document.getElementById("mission-progress").textContent.includes("旧确认无效")')
        packet['payload']['mission']['metric_progress']=dict(weld_id='W-L1',position_m=.25,direction='reverse',reference_point='body',source_kind='test_injection',valid=False,reason='lateral_deviation',geometry_version='synthetic-v1')
        browser.wait('document.getElementById("mission-progress").textContent.includes("沿缝 W-L1")')
        assert browser.js('return document.getElementById("mission-progress").textContent.includes("质量未知")')
        assert browser.js('return document.getElementById("mission-progress").textContent.includes("lateral_deviation")')
        # Reuse actual kill/restart artifacts when the process vector is supplied.
        evidence_root=os.environ.get('MISSION_SEQUENCE_EVIDENCE_ROOT')
        if evidence_root:
            for scenario,total in [('open','3/3'),('closed','1.8/3')]:
                for stage in ('before-confirm','restart-before-confirm','after-confirm','restart-after-confirm','final'):
                    saved=json.loads((Path(evidence_root)/scenario/(stage+'-status.json')).read_text())['payload']['mission']
                    packet['payload']['mission']=saved
                    browser.wait('document.getElementById("mission-state").textContent.includes('+json.dumps(saved['status'])+')')
                    browser.wait('document.getElementById("mission-progress").textContent.includes('+json.dumps('计划覆盖 '+total+' m')+')')
                    browser.wait('document.getElementById("mission-progress").textContent.includes('+json.dumps(saved['region_sequence']['sequence_id'])+')')
                    if 'before-confirm' in stage:
                        transfer=saved['region_sequence']['pending_transfer']
                        label=f"等待人工转场：{transfer['from_region']}（出口 {transfer['from_node']}） → {transfer['to_region']}"
                        browser.wait('document.getElementById("mission-progress").textContent.includes('+json.dumps(label)+')')
                        assert browser.js('return document.getElementById("mission-progress").textContent.includes("应确认入口 B-entry")')
                    if scenario=='closed':
                        assert browser.js('return document.getElementById("mission-progress").textContent.includes("no_feasible_connection_scan_and_safe_exit_in_search")')
                        assert browser.js('return document.getElementById("mission-progress").textContent.includes("阻断 [[0,1.2]] m")')
                        assert browser.js('return document.getElementById("mission-progress").textContent.includes("connection_not_permitted")')
                    if saved['region_sequence']['formal_export_verified']:
                        assert browser.js('return document.getElementById("mission-progress").textContent.includes("正式整罐计划")')
                    output=os.environ.get('MISSION_BROWSER_EVIDENCE_ROOT')
                    if output:
                        dest=Path(output);dest.mkdir(parents=True,exist_ok=True)
                        (dest/(app+'-'+scenario+'-'+stage+'.json')).write_text(json.dumps(dict(
                            source_snapshot=str(Path(evidence_root)/scenario/(stage+'-status.json')),
                            state=browser.js('return document.getElementById("mission-state").textContent'),
                            progress=browser.js('return document.getElementById("mission-progress").textContent')),
                            ensure_ascii=False,indent=2))
                    assert browser.js('return document.getElementById("mission-progress").textContent.includes("本轮真实有效检测新增 0 m")')
        browser.js('document.querySelector("[data-view=models]").click()')
        assert browser.js('return document.getElementById("view-models").classList.contains("active")')
    finally:
        async def cleanup():
            info['ticker'].cancel()
            for ws in list(clients):await ws.close()
            await info['runner'].cleanup()
        try:asyncio.run_coroutine_threadsafe(cleanup(),loop).result(10)
        finally:loop.call_soon_threadsafe(loop.stop);thread.join(10);loop.close()
