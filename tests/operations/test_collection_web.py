"""Real Firefox selection, reconnect and loss rendering against Operations."""
import asyncio
import importlib.util
import json
import threading
import time

import pytest
import yaml

from inspection_runtime.paths import project_root
from test_operations import controller
from test_collection_selection import fake_writer

spec = importlib.util.spec_from_file_location('collection_browser', project_root() / 'tests/system/test_websocket_console.py')
helpers = importlib.util.module_from_spec(spec)
spec.loader.exec_module(helpers)
browser = helpers.browser


@pytest.mark.parametrize('app', ['web_console', 'web_console_chassis_tracking'])
def test_sensor_selection_loss_recovery_refresh_and_manual_stop(browser, fake_writer, app):
    from aiohttp import web
    ops, _, live, commands = fake_writer
    loop = asyncio.new_event_loop()
    ready, clients, info = threading.Event(), set(), {}
    publishing = threading.Event(); publishing.set()
    def emit(packet):
        for ws in list(clients):
            asyncio.run_coroutine_threadsafe(ws.send_json(packet), loop)
    ops.emit = emit
    async def websocket(request):
        ws = web.WebSocketResponse(); await ws.prepare(request); clients.add(ws)
        ops.packet('status_update', ops.snapshot())
        try:
            async for message in ws:
                if message.type == web.WSMsgType.TEXT: ops.handle(json.loads(message.data)['payload'])
        finally: clients.discard(ws)
        return ws
    async def start():
        application = web.Application(); application.router.add_get('/ws', websocket)
        async def root(_): return web.FileResponse(project_root() / 'apps' / app / 'index.html')
        application.router.add_get('/', root); application.router.add_static('/', project_root() / 'apps' / app)
        runner = web.AppRunner(application); await runner.setup()
        site = web.TCPSite(runner, '127.0.0.1', 0); await site.start()
        async def tick():
            while True:
                if publishing.is_set(): live['/eddy/data'] = time.monotonic()
                ops.tick(); await asyncio.sleep(.1)
        info.update(runner=runner, port=site._server.sockets[0].getsockname()[1], ticker=asyncio.create_task(tick()))
        ready.set()
    def serve():
        asyncio.set_event_loop(loop); loop.run_until_complete(start()); loop.run_forever()
    thread = threading.Thread(target=serve); thread.start(); assert ready.wait(10)
    url = f'http://127.0.0.1:{info["port"]}/?ws=ws://127.0.0.1:{info["port"]}/ws'
    try:
        browser.open(url)
        browser.wait("document.querySelectorAll('#collection-sensors input').length > 3")
        browser.js("document.querySelector('[data-view=collection]').click()")
        assert browser.js("return [...document.querySelectorAll('#collection-sensors input')].every(x=>x.checked)")
        browser.js("for(const input of document.querySelectorAll('#collection-sensors input')) if(input.checked) input.click()")
        assert browser.js("return document.getElementById('quick-start').disabled && document.getElementById('start-recording').disabled")
        browser.js("document.querySelector('[data-sensor=eddy]').click()")
        browser.wait("!document.getElementById('quick-start').disabled")
        browser.click('quick-start')
        browser.wait("window.tankConsole.snapshot().task?.status === 'recording'")
        assert ops.task['sensors'] == ['eddy']
        assert '/eddy/data' in commands[0] and '/camera/front/image_raw' not in commands[0]
        run, writer = ops.run_dir, ops.recorder
        publishing.clear(); live.clear()
        browser.wait("document.getElementById('collection-stream-status').textContent.includes('数据缺失')", timeout=10)
        assert ops.recorder is writer and ops.task['status'] == 'recording'
        if app == 'web_console':
            import base64
            evidence = project_root() / '.runtime/s100p/validation/20261118_collection_flow'
            evidence.mkdir(parents=True, exist_ok=True)
            (evidence / 'selection_and_gap.png').write_bytes(base64.b64decode(
                browser.call('WebDriver:TakeScreenshot', {'full': False})))
        browser.open(url)
        browser.wait("document.querySelector('[data-sensor=eddy]')?.disabled === true")
        assert browser.js("return [...document.querySelectorAll('#collection-sensors input:checked')].map(x=>x.dataset.sensor)") == ['eddy']
        assert ops.recorder is writer and ops.run_dir == run
        publishing.set()
        browser.wait("document.getElementById('collection-stream-status').textContent.includes('数据正常')")
        browser.wait("document.getElementById('collection-gap-status').textContent.includes('当前 0 路中断')")
        (run / 'bag/metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
            'relative_file_paths': ['fixture.mcap'], 'topics_with_message_count': [
                {'topic_metadata': {'name': t}, 'message_count': 5} for t in ops.task['record_topics']]}}))
        browser.click('quick-stop')
        browser.wait("window.tankConsole.snapshot().task?.status === 'incomplete'")
        assert ops.recorder is None and ops.task['mcap_valid'] is True and len(commands) == 1
        browser.wait("document.querySelector('[data-sensor=eddy]')?.disabled === false")
    finally:
        async def cleanup():
            info['ticker'].cancel()
            for ws in list(clients): await ws.close()
            await info['runner'].cleanup()
        try: asyncio.run_coroutine_threadsafe(cleanup(), loop).result(10)
        finally:
            loop.call_soon_threadsafe(loop.stop); thread.join(10); loop.close()
