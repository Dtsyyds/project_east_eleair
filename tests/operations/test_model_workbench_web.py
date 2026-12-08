"""Real Firefox DOM and existing WebSocket commands against isolated Operations."""
import asyncio
import importlib.util
import json
import threading
from types import SimpleNamespace
from pathlib import Path
import pytest

from inspection_runtime.paths import project_root
from test_model_workbench import workbench, make_candidate
from inspection_runtime.model_workbench import digest
from test_operations import controller

spec=importlib.util.spec_from_file_location('model_browser_helpers',project_root()/'tests/system/test_websocket_console.py')
helpers=importlib.util.module_from_spec(spec);spec.loader.exec_module(helpers)
browser=helpers.browser


@pytest.mark.parametrize('legacy',[False,True])
@pytest.mark.parametrize('app',['web_console','web_console_chassis_tracking'])
def test_browser_annotation_through_operations(browser,controller,workbench,app,legacy,monkeypatch):
    from aiohttp import web
    ops,_,_=controller
    index_path=workbench.datasets/'VISION-fixture/index.json'
    index=json.loads(index_path.read_text())
    index['samples'].append(dict(index['samples'][0]))
    index_path.write_text(json.dumps(index))
    if legacy:
        sample = workbench.sample
        label = workbench.label
        def legacy_sample(parameters):
            result = sample(parameters)
            result.pop('group')
            return result
        def legacy_label(parameters):
            assert parameters['split'] == 'train'
            result = label(parameters)
            result.pop('labelled')
            return result
        monkeypatch.setattr(workbench, 'sample', legacy_sample)
        monkeypatch.setattr(workbench, 'label', legacy_label)
    loop=asyncio.new_event_loop();ready=threading.Event();info={}
    clients=set()
    def emit(packet):
        for ws in list(clients):asyncio.run_coroutine_threadsafe(ws.send_json(packet),loop)
    ops.emit=emit
    async def websocket(request):
        ws=web.WebSocketResponse(max_msg_size=4*1024*1024);await ws.prepare(request);clients.add(ws)
        ops.packet('status_update',ops.snapshot())
        try:
            async for msg in ws:
                if msg.type==web.WSMsgType.TEXT:ops.handle(json.loads(msg.data)['payload'])
        finally:clients.discard(ws)
        return ws
    async def start():
        application=web.Application();application.router.add_get('/ws',websocket)
        async def root(_):return web.FileResponse(project_root()/'apps'/app/'index.html')
        application.router.add_get('/',root);application.router.add_static('/',project_root()/'apps'/app)
        runner=web.AppRunner(application);await runner.setup();site=web.TCPSite(runner,'127.0.0.1',0);await site.start()
        async def tick():
            while True:
                ops.packet('status_update',ops.snapshot());await asyncio.sleep(.2)
        info.update(runner=runner,port=site._server.sockets[0].getsockname()[1],ticker=asyncio.create_task(tick()));ready.set()
    def serve():
        asyncio.set_event_loop(loop);loop.run_until_complete(start());loop.run_forever()
    thread=threading.Thread(target=serve);thread.start();assert ready.wait(10)
    try:
        browser.open(f'http://127.0.0.1:{info["port"]}/?ws=ws://127.0.0.1:{info["port"]}/ws')
        browser.wait("window.tankConsole.snapshot().connected")
        browser.wait("document.getElementById('model-refresh').disabled && document.getElementById('model-availability').textContent.includes('尚未启用')")
        ops.models=workbench
        browser.wait("!document.getElementById('model-refresh').disabled")
        browser.wait("document.getElementById('model-availability').textContent === ''")
        assert browser.js("return document.getElementById('model-open').disabled")
        browser.js("document.querySelector('[data-view=models]').click()")
        browser.click('model-refresh');browser.wait("document.getElementById('model-dataset').options.length===1")
        browser.wait("!document.getElementById('model-open').disabled");browser.click('model-open');browser.wait("document.getElementById('model-position').textContent.includes('1/2')")
        browser.js("document.getElementById('model-negative').checked=true;document.getElementById('model-author').value='browser-fixture';document.getElementById('model-negative').dispatchEvent(new Event('change'));window.confirm=()=>{throw Error('unexpected unsaved draft')};document.getElementById('model-group').value='样件 A'")
        browser.wait("!document.getElementById('model-save').disabled");browser.click('model-save');browser.wait("document.getElementById('model-message').textContent.includes('人工标注已保存')")
        assert workbench.labels('VISION-fixture')['samples']['0']['annotation']['no_seam'] is True
        assert workbench.labels('VISION-fixture')['samples']['0']['group']=='样件 A'
        browser.wait("document.getElementById('model-dataset').selectedOptions[0].textContent.includes('1/2 已标注')")
        browser.wait("!document.getElementById('model-next').disabled");browser.click('model-next')
        browser.wait("document.getElementById('model-position').textContent.includes('2/2')")
        assert browser.js("return document.getElementById('model-group').value") == '样件 A'
        browser.wait("!document.getElementById('model-prev').disabled");browser.click('model-prev')
        browser.wait("document.getElementById('model-negative').checked")
        browser.wait("!document.getElementById('model-train').disabled");browser.click('model-train');browser.wait("document.getElementById('model-message').textContent.includes('无法确认视觉节点已停止')")
        ops.vision=SimpleNamespace(snapshot=lambda: {'status':'offline'}, service_call=lambda _: {'available':False}, close=lambda: None)
        browser.wait("!document.getElementById('model-train').disabled");browser.click('model-train')
        browser.wait("document.getElementById('model-message').textContent.includes('请先保存此数据集的每张图片')")
        assert not (workbench.root/'jobs').exists()
        browser.wait("!document.getElementById('model-next').disabled");browser.click('model-next')
        browser.wait("document.getElementById('model-position').textContent.includes('2/2')")
        browser.js("document.getElementById('model-negative').click()")
        browser.wait("!document.getElementById('model-save').disabled");browser.click('model-save')
        browser.wait("document.getElementById('model-message').textContent.includes('人工标注已保存')")
        assert workbench.labels('VISION-fixture')['samples']['1']['group']=='样件 A'
        out = make_candidate(workbench)
        (out / 'request.json').write_text(json.dumps({'display_name': '薄板直缝 第2版'}))
        reasons = ['covered_fraction_regressed_or_missing']
        report = json.loads((out / 'verification.json').read_text())
        (out / 'verification.json').write_text(json.dumps(dict(report, blocking_reasons=reasons)))
        (out / 'status.json').write_text(json.dumps(dict(status='completed', eligible=False,
            blocking_reasons=reasons, verification_sha256=digest(out / 'verification.json'))))
        browser.wait("!document.getElementById('model-refresh').disabled")
        browser.click('model-refresh')
        browser.wait("!document.getElementById('model-activate').disabled")
        browser.js("window.confirm=text=>{window.lastPrompt=text;return false}")
        browser.click('model-activate')
        browser.wait("window.lastPrompt.includes('薄板直缝 第2版') && window.lastPrompt.includes('覆盖率下降')")
        assert not (workbench.root / 'active.json').exists()
        browser.js("window.confirm=()=>true")
        browser.click('model-activate')
        browser.wait("document.getElementById('model-current').textContent.includes('薄板直缝 第2版')")
        assert workbench.snapshot()['active']['quality_override'] is True
    finally:
        async def cleanup():
            info['ticker'].cancel()
            for ws in list(clients): await ws.close()
            await info['runner'].cleanup()
        try: asyncio.run_coroutine_threadsafe(cleanup(),loop).result(10)
        finally:
            loop.call_soon_threadsafe(loop.stop);thread.join(10);loop.close()
