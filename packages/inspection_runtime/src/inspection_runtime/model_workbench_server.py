"""Offline model-only host for the existing console. No ROS or device adapters."""
import argparse
import asyncio
from pathlib import Path
from types import SimpleNamespace

from .paths import load_system_config, project_root, config_path
from .model_workbench import ACTIONS
from .operations import Operations


class OfflineOperations(Operations):
    def __init__(self, config, emit):
        super().__init__(config, emit, lambda: {})
        # Explicit offline readiness adapter; this object has no start/stop methods.
        self.vision = SimpleNamespace(snapshot=lambda: {'status': 'offline'},
                                      service_call=lambda _: {'available': False}, close=lambda: None)

    def snapshot(self):
        value = super().snapshot()
        value['capabilities']['mode'] = 'offline_model_only'
        value['capabilities']['operations'] = {k:v for k,v in value['capabilities']['operations'].items() if k in ACTIONS}
        return value

    def handle(self, request):
        if not isinstance(request, dict) or request.get('action') not in ACTIONS: return
        super().handle(request)


def main():
    from aiohttp import web
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=config_path('communication/robot_all.yaml'))
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8084)
    parser.add_argument('--data-root', type=Path, required=True, help='Parent containing sealed vision_experiments/')
    args=parser.parse_args()
    import os
    os.environ['INSPECTION_SYSTEM_CONFIG']=str(args.config.resolve())
    config=load_system_config()
    import yaml
    config['model_workbench']=yaml.safe_load((project_root()/'config/vision/model_workbench.yaml').read_text())
    config['data_root']=str(args.data_root.resolve())
    clients=set(); holder={}
    def emit(packet):
        for ws in list(clients):asyncio.run_coroutine_threadsafe(ws.send_json(packet),holder['loop'])
    ops=OfflineOperations(config,emit)
    async def websocket(request):
        ws=web.WebSocketResponse(max_msg_size=256*1024);await ws.prepare(request);clients.add(ws)
        try:
            async for msg in ws:
                if msg.type==web.WSMsgType.TEXT:
                    try: ops.handle(msg.json().get('payload'))
                    except (ValueError, TypeError): pass
        finally:clients.discard(ws)
        return ws
    async def index(_):return web.FileResponse(project_root()/'apps/web_console/index.html')
    async def connection(_):
        return web.Response(text="window.RobotConnectionDefaults={inspection:(location.protocol==='https:'?'wss://':'ws://')+location.host+'/ws'};",content_type='application/javascript')
    async def startup(app):
        holder['loop']=asyncio.get_running_loop()
        async def status():
            while True:
                ops.packet('status_update',ops.snapshot());await asyncio.sleep(.5)
        holder['ticker']=asyncio.create_task(status())
    async def cleanup(app):
        holder['ticker'].cancel()
        for ws in list(clients):await ws.close()
        await asyncio.to_thread(ops.close)
    app=web.Application();app.router.add_get('/ws',websocket);app.router.add_get('/',index)
    app.router.add_get('/connection_config.js',connection)
    app.router.add_static('/',project_root()/'apps/web_console')
    app.on_startup.append(startup);app.on_cleanup.append(cleanup)
    print(f'Offline model workbench: http://{args.host}:{args.port}/?ws=ws://{args.host}:{args.port}/ws',flush=True)
    web.run_app(app,host=args.host,port=args.port)


if __name__=='__main__':main()
