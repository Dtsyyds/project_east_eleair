"""Real Firefox DOM and existing WebSocket commands against isolated Operations."""
import asyncio
import importlib.util
import json
import threading
from pathlib import Path
import pytest

from inspection_runtime.paths import project_root
from test_model_workbench import workbench
from test_operations import controller

spec=importlib.util.spec_from_file_location('model_browser_helpers',project_root()/'tests/system/test_websocket_console.py')
helpers=importlib.util.module_from_spec(spec);spec.loader.exec_module(helpers)
browser=helpers.browser


@pytest.mark.parametrize('app',['web_console','web_console_chassis_tracking'])
def test_browser_annotation_through_operations(browser,controller,workbench,app):
    from aiohttp import web
    ops,_,_=controller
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
        browser.wait("!document.getElementById('model-open').disabled");browser.click('model-open');browser.wait("document.getElementById('model-position').textContent.includes('1/1')")
        browser.js("document.getElementById('model-negative').checked=true;document.getElementById('model-author').value='browser-fixture';document.getElementById('model-group').value='sample-A'")
        browser.wait("!document.getElementById('model-save').disabled");browser.click('model-save');browser.wait("document.getElementById('model-message').textContent.includes('人工标注已保存')")
        assert workbench.labels('VISION-fixture')['samples']['0']['annotation']['no_seam'] is True
        browser.wait("!document.getElementById('model-open').disabled");browser.click('model-open');browser.wait("document.getElementById('model-negative').checked")
        browser.wait("!document.getElementById('model-train').disabled");browser.click('model-train');browser.wait("document.getElementById('model-message').textContent.includes('无法确认视觉节点已停止')")
        assert not (workbench.root/'jobs').exists()
    finally:
        async def cleanup():
            info['ticker'].cancel()
            for ws in list(clients): await ws.close()
            await info['runner'].cleanup()
        try: asyncio.run_coroutine_threadsafe(cleanup(),loop).result(10)
        finally:
            loop.call_soon_threadsafe(loop.stop);thread.join(10);loop.close()
