"""Opt-in browser checks in the real Viewer, with a simulated backend only."""
import asyncio
import base64
import copy
import json
import os
from pathlib import Path
import shutil
import sys
import threading

import pytest
from websockets.asyncio.server import serve

from slam_console.server import Server
from test_browser import Browser, SimulatedManager

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "packages/inspection_runtime/src"))
from inspection_runtime.mission import digest, plan


def test_mission_asset_allowlist():
    from http import HTTPStatus
    from types import SimpleNamespace
    from websockets.datastructures import Headers
    from websockets.server import ServerProtocol
    app = Server(SimulatedManager(), ["localhost"])
    response = app.http(SimpleNamespace(respond=lambda code, body: ServerProtocol().reject(code, body)),
                        SimpleNamespace(path="/mission.js?v=1", headers=Headers({"Host":"localhost:8082"})))
    assert response.status_code == HTTPStatus.OK
    assert response.headers.get_all("Content-Type") == ["text/javascript; charset=utf-8"]
    assert b"tank_mission_plan_v1" in response.body


@pytest.mark.skipif(os.environ.get("SLAM_BROWSER_TEST") != "1" or not shutil.which("firefox"),
                    reason="explicit headless Firefox with local mock sockets")
def test_optional_preview_progress_zoom_and_original_controls(tmp_path):
    manager = SimulatedManager()
    app = Server(manager, ["127.0.0.1"])
    loop, started, holder = asyncio.new_event_loop(), threading.Event(), {}

    async def serving():
        async with serve(app.client, "127.0.0.1", 0, process_request=app.http) as server:
            holder["port"] = port = server.sockets[0].getsockname()[1]
            app.hosts = {f"127.0.0.1:{port}"}; app.origins = {f"http://127.0.0.1:{port}"}
            holder["stop"] = asyncio.Event(); started.set()
            await holder["stop"].wait()

    thread = threading.Thread(target=lambda: loop.run_until_complete(serving()), daemon=True)
    thread.start(); assert started.wait(5)
    browser = None
    try:
        browser = Browser(tmp_path)
        browser.call("WebDriver:Navigate", {"url": f'http://127.0.0.1:{holder["port"]}/'})
        browser.wait('return document.getElementById("toggle").textContent === "启动"')
        assert browser.script('return !document.getElementById("mission-panel").open && document.getElementById("mission-canvas").hidden')
        scene = json.loads((ROOT / "config/mission/synthetic_region_v1.json").read_text())
        raw = dict(run_id="synthetic",record_uri="fixture://scan",sha256="a"*64,source_time_ns=[1,2])
        history = dict(schema="tank_mission_ledger_v1",binding=digest(scene),events=[
            dict(id="v1",task_id="L1",status="valid",interval_m=[0,1],reviewer="fixture",quality_basis="synthetic",evidence_trust="synthetic",raw=raw),
            dict(id="v2",task_id="L1",status="rescan",interval_m=[1,2],reviewer="fixture",quality_basis="synthetic",evidence_trust="synthetic",raw=raw)])
        result = plan(scene, enabled=True, ledger=history)

        def load(value):
            return browser.script('''
const file = new File([JSON.stringify(VALUE)], 'plan.json', {type:'application/json'});
const transfer = new DataTransfer(); transfer.items.add(file);
document.getElementById('mission-panel').open = true;
document.getElementById('mission-file').files = transfer.files;
document.getElementById('mission-file').dispatchEvent(new Event('change'));
return true;'''.replace('VALUE', json.dumps(value)))

        load(result)
        browser.wait('return document.getElementById("mission-info").textContent.includes("SYNTHETIC")')
        assert browser.script('return document.getElementById("mission-tasks").textContent.includes("有效 [[0,1]]") && document.getElementById("mission-tasks").textContent.includes("复扫 [[1,2]]")')
        before = browser.script('return document.getElementById("mission-canvas").toDataURL()')
        browser.script('document.getElementById("mission-canvas").dispatchEvent(new WheelEvent("wheel",{deltaY:-300}));return true')
        assert browser.script('return document.getElementById("mission-canvas").toDataURL()') != before
        browser.script('document.getElementById("mission-reset").click();return true')
        assert browser.script('return document.getElementById("mission-canvas").toDataURL()') == before
        # Existing pointcloud/data-selection controls still act independently.
        browser.script('document.getElementById("topic").value="/cloud_registered";document.getElementById("topic").dispatchEvent(new Event("change"));document.getElementById("top").click();document.getElementById("reset").click();return true')
        assert browser.script('return document.getElementById("topic").value') == "/cloud_registered"
        assert browser.script('return document.getElementById("mission-canvas").toDataURL()') == before
        assert manager.starts == 0
        browser.script('document.getElementById("mission-panel").scrollIntoView();return true')
        (tmp_path / "mission-preview.png").write_bytes(base64.b64decode(browser.call("WebDriver:TakeScreenshot", {"full": True})["value"]))
        invalid = copy.deepcopy(result); invalid["schema"] = "v9"
        load(invalid)
        browser.wait('return document.getElementById("mission-info").textContent.includes("加载失败")')
        assert browser.script('return document.getElementById("mission-canvas").hidden && document.getElementById("mission-tasks").children.length===0')
        assert manager.starts == 0
    finally:
        if browser: browser.close()
        loop.call_soon_threadsafe(holder["stop"].set); thread.join(10); loop.close()
