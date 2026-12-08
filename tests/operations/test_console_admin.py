"""Exercise console control without addressing vehicle devices or operator recordings."""
import asyncio
import json
import sqlite3
import sys
import threading
import urllib.request
import urllib.error
from pathlib import Path

import pytest
from websockets.legacy.server import serve
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools'))
import console_admin as admin
import console_recordings as records
import console_tasks as tasks


def sealed(root,name='WS-demo'):
    p=root/name; (p/'bag').mkdir(parents=True)
    (p/'run.json').write_text(json.dumps(dict(run_id=name,status='incomplete',complete=False,writer_closed=True,
                                              mcap_valid=True,mcap_status='closed')))
    (p/'bag/part.mcap').write_bytes(b'fixture')
    return p


def test_single_source_delete_and_protection(tmp_path):
    root=tmp_path/'runs'; p=sealed(root); keep=sealed(root,'WS-keep')
    with pytest.raises(ValueError): records.delete_recording(root,'../WS-keep',tmp_path)
    (root/'WS-link').symlink_to(keep)
    with pytest.raises(ValueError): records.delete_recording(root,'WS-link',tmp_path)
    d=json.loads((p/'run.json').read_bytes())
    (p/'run.json').write_text(json.dumps(dict(d,writer_closed=False)))
    with pytest.raises(ValueError): records.delete_recording(root,p.name,tmp_path)
    (p/'run.json').write_text(json.dumps(d))
    with (p/'bag/part.mcap').open('rb'),pytest.raises(ValueError,match='正在'):
        records.delete_recording(root,p.name,tmp_path)
    native=tmp_path/'.runtime/bev-native/state/jobs.sqlite3'; native.parent.mkdir(parents=True)
    with sqlite3.connect(native) as db:
        db.execute('CREATE TABLE jobs(source TEXT, status TEXT)')
        db.execute('INSERT INTO jobs VALUES(?,?)',(str(p),'queued'))
    with pytest.raises(ValueError,match='BEV'):
        records.delete_recording(root,p.name,tmp_path)
    with sqlite3.connect(native) as db:
        db.execute("UPDATE jobs SET status='completed'")
    dbp=tmp_path/'.runtime/bev-delivery/state/intents.db'; dbp.parent.mkdir(parents=True)
    with sqlite3.connect(dbp) as db:
        db.executescript('CREATE TABLE intents(run TEXT PRIMARY KEY,data TEXT);CREATE TABLE settings(key TEXT PRIMARY KEY,value TEXT);CREATE TABLE events(run TEXT,at REAL,data TEXT);')
        j=dict(run_id=p.name,state='传输中',pending=True,attempt=123)
        db.execute('INSERT INTO intents VALUES(?,?)',(p.name,json.dumps(j)))
    with pytest.raises(ValueError,match='传到'): records.delete_recording(root,p.name,tmp_path)
    with sqlite3.connect(dbp) as db:
        db.execute('UPDATE intents SET data=?',(json.dumps(dict(j,state='等待连接')),))
    records.delete_recording(root,p.name,tmp_path)
    assert not p.exists() and (keep/'bag/part.mcap').read_bytes()==b'fixture'
    with sqlite3.connect(dbp) as db:
        job=json.loads(db.execute('SELECT data FROM intents').fetchone()[0])
        assert not job['pending'] and job['attempt']!=123


def test_stop_receipts_and_partial_failure(tmp_path,monkeypatch):
    async def run():
        p=sealed(tmp_path)
        actions=[]
        states={'inspection':dict(task=dict(status='recording',run_id=p.name),measurement=dict(status='running'),
                                   vision=dict(status='running'),models=dict(running=True,job_id='model-1'),replay=dict(status='paused'),
                                   mission=dict(enabled=True,status='scanning')),
                'robot':dict(tracking=dict(fresh=True,enabled=True),driver=dict(connected=True),capabilities=dict(operations={'probe.stop':True})),
                'slam':dict(state='running',session_id='map-01',save=True)}
        async def handler(ws,name):
            s=states[name]
            async def tick():
                while True:
                    packet=dict(type='status',**s) if name=='slam' else dict(header=dict(msg_type='status_update'),payload=s)
                    await ws.send(json.dumps(packet)); await asyncio.sleep(.025)
            ticker=asyncio.create_task(tick())
            try:
                async for raw in ws:
                    packet=json.loads(raw); v=packet.get('payload',packet); a=v.get('action',v.get('op')); actions.append(a)
                    if a=='collection.stop': s['task'].update(status='incomplete'); s['measurement'].update(status='failed')
                    if a=='vision.stop': s['vision'].update(status='stopped')
                    if a=='replay.stop': s['replay'].update(status='stopped')
                    if a=='mission.stop': s['mission'].update(status='stopped')
                    if a=='model.cancel': assert v['parameters']['job_id']=='model-1'; s['models'].update(running=False)
                    if a=='tracking.stop': s['tracking']['enabled']=False
                    if a=='stop': assert v['session_id']=='map-01'; s['state']='stopped'
                    if name=='slam': reply=dict(type='response',ok=True,request_id=v['request_id'])
                    else: reply=dict(header=dict(msg_type='response'),payload=dict(request_id=v['request_id'],status='completed'))
                    await ws.send(json.dumps(reply))
            finally:
                ticker.cancel(); await asyncio.gather(ticker,return_exceptions=True)
        from contextlib import AsyncExitStack
        async with AsyncExitStack() as stack:
            for name in states:
                def bind(label):
                    async def dispatch(ws): await handler(ws,label)
                    return dispatch
                srv=await stack.enter_async_context(serve(bind(name),'127.0.0.1',0))
                monkeypatch.setitem(tasks.ENDPOINTS,name,'ws://127.0.0.1:'+str(srv.sockets[0].getsockname()[1]))
            report={}
            await tasks.stop_all(tmp_path,'',lambda name,ok,msg:report.update({name:(ok,msg)}))
            assert all(ok for ok,_ in report.values()),report
            assert p.name in report['inspection'][1] and (p/'bag/part.mcap').is_file()
            assert set(actions)=={'collection.stop','vision.stop','model.cancel','replay.stop','mission.stop','chassis.stop','tracking.stop','probe.stop','stop'}
            monkeypatch.setitem(tasks.ENDPOINTS,'slam','ws://127.0.0.1:1')
            await tasks.stop_all(tmp_path,'',lambda name,ok,msg:report.update({name:(ok,msg)}))
            assert not report['slam'][0] and report['robot'][0] and report['inspection'][0]
    asyncio.run(run())


def test_http_removal_requires_console_and_explicit_batch(tmp_path,monkeypatch):
    monkeypatch.setattr(admin,'RUNS',tmp_path/'runs'); monkeypatch.setattr(admin,'PROJECT',tmp_path)
    src=sealed(admin.RUNS)
    server=admin.ThreadingHTTPServer(('127.0.0.1',0),admin.Handler)
    thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    url='http://127.0.0.1:'+str(server.server_port)
    opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
    def post(confirm,origin=tasks.ORIGIN,key=admin.KEY):
        return opener.open(urllib.request.Request(url+'/delete',data=json.dumps(dict(run=src.name,confirm=confirm)).encode(),
                           headers={'Origin':origin,'Content-Type':'application/json','X-Console-Key':key}))
    try:
        for confirm,origin,key in [(src.name,'http://other.invalid',admin.KEY),(src.name,tasks.ORIGIN,'wrong'),('WS-other',tasks.ORIGIN,admin.KEY)]:
            with pytest.raises(urllib.error.HTTPError): post(confirm,origin,key)
            assert src.is_dir()
        with post(src.name) as res: assert json.load(res)['run']==src.name
        assert not src.exists()
    finally: server.shutdown();server.server_close();thread.join()


def test_repeated_stop_joins_job_and_replayed_request_does_not_stop_next_batch(monkeypatch):
    entered, release=threading.Event(),threading.Event()
    calls=[]
    async def runner(root,token,report):
        calls.append(1);entered.set()
        await asyncio.to_thread(release.wait,3)
        for name in ('robot','inspection','slam'): report(name,True,'ok')
    monkeypatch.setattr(admin,'stop_all',runner)
    job=admin.StopJob()
    job.begin('request-01','')
    assert entered.wait(2)
    job.begin('request-02','')
    assert job.status()['id']=='request-01'
    release.set()
    import time
    for _ in range(100):
        if job.status()['state']=='stopped': break
        time.sleep(.01)
    assert job.status()['state']=='stopped'
    job.begin('request-01','')
    job.begin('request-02','')
    assert len(calls)==1 and job.status()['state']=='stopped'
