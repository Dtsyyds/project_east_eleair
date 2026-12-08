"""RDK-side removal of one identified WS recording, including interrupted cleanup."""
import contextlib
import json
import os
from pathlib import Path
import re
import shutil
import sqlite3
import time

RUN = re.compile(r'WS-[A-Za-z0-9_-]{1,100}')
PENDING_DIR = '.console-deleting'


def check_mounts(path):
    # mountinfo includes bind mounts on the same device, which is_mount() may miss.
    for record in Path('/proc/self/mountinfo').read_text().splitlines():
        field = re.sub(r'\\([0-7]{3})', lambda m: chr(int(m[1],8)), record.split()[4])
        mount = Path(field)
        if mount == path or path in mount.parents:
            raise ValueError('批次中包含挂载点，无法删除')


def in_use(path, original):
    prefixes = (str(path) + '/', str(original) + '/')
    for proc in Path('/proc').iterdir():
        if not proc.name.isdecimal():
            continue
        try:
            args = (proc / 'cmdline').read_bytes().split(b'\0')
            if b'inspection_operations.replay_worker' in args and os.fsencode(original / 'bag') in args:
                return True
            for fd in (proc / 'fd').iterdir():
                try:
                    if os.readlink(fd).startswith(prefixes):
                        return True
                except (FileNotFoundError, ProcessLookupError):
                    continue
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
    return False


def registration(path, name):
    marker = path / 'run.json'
    if path.is_symlink() or not path.is_dir() or path.is_mount() or marker.is_symlink() or not marker.is_file():
        raise ValueError('找不到该采集批次')
    doc = json.loads(marker.read_bytes())
    if doc.get('run_id') != name or doc.get('status') not in ('complete', 'incomplete', 'failed'):
        raise ValueError('只能删除已结束的批次')
    if doc.get('writer_closed') is not True or doc.get('mcap_status') in ('open', 'writing'):
        raise ValueError('录制尚未确认关包')
    return doc


def update_intent(db, name):
    if db is None:
        return
    row = db.execute('SELECT data FROM intents WHERE run=?', (name,)).fetchone()
    if row:
        job = json.loads(row[0])
        if job.get('pending') and not job.get('received'):
            if job.get('state') == '传输中':
                raise ValueError('该批次正在传到工作站，请在传输完成后删除')
            job.update(state='车端原包已删除', pending=False, attempt=time.time_ns(),
                       reason='', failure_stage=None, message='已取消本批次的车端投递')
        job['source_deleted'] = True
        payload = json.dumps(job, ensure_ascii=False)
        db.execute('UPDATE intents SET data=? WHERE run=?', (payload, name))
        db.execute('INSERT INTO events VALUES(?,?,?)', (name, time.time(), payload))
    db.execute("DELETE FROM settings WHERE key=?", ('manifest:' + name,))


def locked_db(stack, path):
    if not path.exists():
        return None
    db = stack.enter_context(contextlib.closing(sqlite3.connect(path.resolve().as_uri() + '?mode=rw', uri=True, timeout=5)))
    stack.enter_context(db)
    db.execute('BEGIN IMMEDIATE')
    return db


def delete_recording(root, name, project):
    if not isinstance(name, str) or not RUN.fullmatch(name):
        raise ValueError('无效采集批次编号')
    source = root / name
    registration(source, name)
    check_mounts(source)
    trash = root / PENDING_DIR
    trash.mkdir(mode=0o700, exist_ok=True)
    if trash.is_symlink() or not trash.is_dir() or trash.is_mount():
        raise ValueError('删除暂存目录无效')
    dest = trash / name
    with contextlib.ExitStack() as stack:
        runtime = project / '.runtime'
        delivery = locked_db(stack, runtime / 'bev-delivery/state/intents.db')
        native = locked_db(stack, runtime / 'bev-native/state/jobs.sqlite3')
        if native and native.execute("SELECT 1 FROM jobs WHERE source=? AND status IN ('queued','running')",
                                     (str(source),)).fetchone():
            raise ValueError('板端 BEV 正在使用此包，请在任务结束后删除')
        registration(source, name)
        if dest.exists() or dest.is_symlink():
            raise ValueError('该批次正在清理')
        update_intent(delivery, name)
        os.rename(source, dest)
        try:
            if in_use(dest, source):
                raise ValueError('批次正在回放、读取或写入，请在使用结束后删除')
            if delivery:
                delivery.commit()
        except Exception:
            os.rename(dest, source)
            raise
    shutil.rmtree(dest)
    return {'run': name, 'message': '已删除车端采集包 ' + name}


def finish_deletions(root, project):
    trash = root / PENDING_DIR
    if trash.is_symlink() or not trash.is_dir() or trash.is_mount():
        return
    for path in trash.iterdir():
        if not RUN.fullmatch(path.name) or path.is_symlink() or not path.is_dir() or path.is_mount():
            continue
        # A rename preceded the old process's commit. Recheck users before resuming.
        source = root / path.name
        if source.exists() or in_use(path, source):
            continue
        with contextlib.ExitStack() as stack:
            db = locked_db(stack, project / '.runtime/bev-delivery/state/intents.db')
            update_intent(db, path.name)
        check_mounts(path)
        shutil.rmtree(path)
