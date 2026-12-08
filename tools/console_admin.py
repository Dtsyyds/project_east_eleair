"""Field console controls. The request worker outlives a browser tab or refresh."""
import asyncio
import hmac
import json
import logging
import os
import re
import secrets
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from console_recordings import delete_recording, finish_deletions
from console_tasks import stop_all

PROJECT = Path(__file__).resolve().parents[1]
RUNS = Path(os.environ.get('FIELD_DATA_ROOT','/media/mcap_data')) / 'runs'
HOSTS = set(os.environ.get('R10_CONSOLE_HOSTS','192.168.127.10,192.168.1.148,127.0.0.1,localhost').split(','))
OPERATORS = set(os.environ.get('R10_CONSOLE_OPERATORS','127.0.0.1,192.168.127.12,192.168.1.142').split(','))
PORT = 8089
KEY = secrets.token_urlsafe(32)
file_lock = threading.Lock()


class StopJob:
    def __init__(self):
        self.lock = threading.Lock()
        self.job = dict(id=None, state='idle', parts={})
        self.recent = []

    def status(self):
        with self.lock:
            return dict(self.job, parts=dict(self.job['parts']))

    def begin(self, ident, token):
        with self.lock:
            if ident in self.recent:
                return
            self.recent = [*self.recent[-63:], ident]
            if self.job['state']=='stopping':
                return
            self.job = dict(id=ident,state='stopping',parts={})
        threading.Thread(target=self.run, args=(token,), daemon=True).start()

    def run(self, token):
        def report(name, ok, message):
            with self.lock:
                self.job['parts'][name] = dict(ok=ok, message=message)
        try:
            asyncio.run(stop_all(RUNS, token, report))
        except Exception as exc:
            report('service', False, str(exc))
        finally:
            with self.lock:
                parts = self.job['parts']
                self.job['state'] = ('stopped' if len(parts)==3 and all(p['ok'] for p in parts.values()) else 'partial')


job = StopJob()


class Handler(BaseHTTPRequestHandler):
    def allowed(self):
        origin = self.headers.get('Origin','')
        host = self.headers.get('Host','')
        return any(host==f'{h}:{self.server.server_port}' and origin==f'http://{h}:8080' for h in HOSTS)

    def reply(self, code, payload):
        data = json.dumps(payload,ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Type','application/json; charset=utf-8')
        self.send_header('Content-Length',str(len(data)))
        if self.allowed():
            self.send_header('Access-Control-Allow-Origin',self.headers['Origin'])
            self.send_header('Vary','Origin')
            self.send_header('Access-Control-Allow-Methods','GET, POST, OPTIONS')
            self.send_header('Access-Control-Allow-Headers','Content-Type, X-Console-Key')
        self.end_headers()
        self.wfile.write(data)

    def do_OPTIONS(self):
        self.reply(200 if self.allowed() else 403, {})

    def do_GET(self):
        if not self.allowed():
            return self.reply(403, {})
        if self.path!='/status':
            return self.reply(404, {})
        self.reply(200, dict(job=job.status(), key=KEY))

    def do_POST(self):
        if self.client_address[0] not in OPERATORS:
            return self.reply(403, {'error':'当前终端未登记为操作工作站'})
        if not self.allowed() or not hmac.compare_digest(self.headers.get('X-Console-Key',''),KEY):
            return self.reply(403, {'error':'请从本车上位机刷新操作状态'})
        try:
            size = int(self.headers.get('Content-Length',0))
            if not 0<size<=2048 or self.headers.get_content_type()!='application/json':
                raise ValueError('请求格式错误')
            body = json.loads(self.rfile.read(size))
            if not isinstance(body,dict):
                raise ValueError('请求格式错误')
            if self.path=='/stop':
                if not isinstance(body.get('id'),str) or not re.fullmatch(r'[a-zA-Z0-9_-]{8,100}',body['id']):
                    raise ValueError('无效请求编号')
                token=body.get('token','')
                if not isinstance(token,str):
                    raise ValueError('控制凭据格式错误')
                job.begin(body['id'], token)
                return self.reply(202,dict(job=job.status()))
            if self.path=='/delete':
                if not body.get('run') or body.get('confirm')!=body['run']:
                    raise ValueError('请确认所选批次')
                with file_lock:
                    result=delete_recording(RUNS,body['run'],PROJECT)
                return self.reply(200,result)
            return self.reply(404,{})
        except (ValueError,OSError,KeyError,TypeError) as exc:
            self.reply(409,{'error':str(exc)})
        except Exception:
            self.reply(503,{'error':'板端操作服务暂不可用，请刷新状态'})

    def log_message(self, *_args):
        pass


def resume_deletions():
    try:
        with file_lock:
            finish_deletions(RUNS, PROJECT)
    except Exception:
        logging.exception('无法完成先前的录包清理')


if __name__=='__main__':
    threading.Thread(target=resume_deletions, daemon=True).start()
    ThreadingHTTPServer(('0.0.0.0',PORT),Handler).serve_forever()
