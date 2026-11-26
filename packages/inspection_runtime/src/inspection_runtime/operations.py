"""Owned MCAP recorder and fresh EMAT measurement; no shell commands from clients."""
from __future__ import annotations

import concurrent.futures
import copy
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import threading
import time
import uuid
from collections import OrderedDict
from types import SimpleNamespace

import yaml
from inspection_runtime.replay import ReplayController, ACTIVE as REPLAY_ACTIVE
from inspection_runtime.vision import VisionController, ACTIONS as VISION_ACTIONS, ACTIVE as VISION_ACTIVE

from inspection_runtime.model_workbench import ModelWorkbench, ACTIONS as MODEL_ACTIONS

from inspection_runtime.collection import select_topics, sensor_catalog, sensor_for_topic
from inspection_runtime.paths import project_root, config_path
ROOT = project_root()
MCAP_MAGIC = b"\x89MCAP0\r\n"
DATA_TIMEOUT_SECONDS = 3.0


def mcap_closed(path):
    try:
        with path.open("rb") as stream:
            if stream.read(8) != MCAP_MAGIC:
                return False
            stream.seek(-8, os.SEEK_END)
            return stream.read(8) == MCAP_MAGIC
    except OSError:
        return False



def save_json(path, value):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    temporary.replace(path)


class Operations:
    ACTIONS = ("collection.preflight", "collection.start", "collection.stop", "collection.status", "emat.measure", "history.list",
               "replay.start", "replay.pause", "replay.resume", "replay.stop", "replay.status",
               "camera.settings.get", "camera.settings.apply", "camera.settings.save") + VISION_ACTIONS + MODEL_ACTIONS

    def __init__(self, config, emit, live_topics, publish_ultrasound=None, camera_operation=None, vision_service=None,
                 mission_executor=None):
        self.config, self.emit, self.live_topics = config, emit, live_topics
        self.publish_ultrasound = publish_ultrasound
        self.camera_operation = camera_operation
        self.camera_busy = False
        self.camera_uncertain = False
        self.camera_settings = {'status': 'idle'}
        self.model_busy = False
        self.models = ModelWorkbench(config) if config.get("model_workbench", {}).get("enabled", False) else None
        self.vision_busy = False
        self.vision = VisionController(config, self.storage, live_topics, vision_service) if vision_service else None
        # Only an explicitly composed offline runner can supply this owner.
        # Production OperationsNode does not construct an execution adapter.
        self.missions = mission_executor if config.get('mission_execution', {}).get('enabled') is True else None
        if self.missions is not None:
            from inspection_runtime.mission_execution import ACTIONS as MISSION_ACTIONS
            self.ACTIONS = self.ACTIONS + MISSION_ACTIONS
        self.lock = threading.RLock()
        self.collection_lock = threading.Lock()
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=3)
        self.requests = OrderedDict()
        self.revision = 0
        self.service_id = uuid.uuid4().hex
        self.task = {"status": "idle", "message": "设备预览已启动，点击一键启动采集。"}
        self.measurement = {"status": "idle", "message": "点击一键测厚，采集新波形并运行算法。"}
        self.recorder = None
        self.recorder_log = None
        self.started = None
        self.run_dir = None
        self.collection_cancel = threading.Event()
        self.measure_cancel = threading.Event()
        self.closed = False
        self.failure_reason = ""
        self.d405_recovery = {}
        self.d405_recovery_received = None
        self.stream_gaps = {}
        self.collection_profile = dict(config.get("collection_profile", {"id": "full_system", "label": "整机采集"}))
        self._default_record_topics = None
        self.replay_start_pending = False
        self.replay = ReplayController(config, self.packet)
        from emat_core import emat_serial_once
        self.serial_api = emat_serial_once
        from emat_core import measure_thickness
        self.algorithm = measure_thickness

    def packet(self, kind, payload):
        self.emit({"header": {"robot_id": "tank_inspection_robot", "msg_type": kind}, "payload": payload})

    def camera_recovery_status(self, value):
        if (not isinstance(value, dict) or value.get('schema') != 'd405_recovery_v1'
                or value.get('state') not in ('starting', 'verifying', 'running', 'recovering',
                                              'backoff', 'owner_busy', 'stopping', 'stopped')):
            return
        with self.lock:
            self.d405_recovery = copy.deepcopy(value)
            self.d405_recovery_received = time.monotonic()

    def configured_record_topics(self):
        if 'record_topics' in self.config:
            return self.config['record_topics']
        if self._default_record_topics is None:
            share = ROOT / "ros2_ws/src/bringup/inspection_bringup/config"
            topics = yaml.safe_load((share / "record_topics.yaml").read_text())
            self._default_record_topics = topics['topics'] + ['/inspection/emat/result']
        return list(self._default_record_topics)

    def collection_selection(self, parameters):
        profile = parameters.get("profile")
        if profile not in (None, "", self.collection_profile["id"]):
            raise ValueError("未知采集方案")
        selected, recorded, required = select_topics(self.configured_record_topics(), self.config["required_topics"], parameters)
        # Every configured raw camera stream is continuous, including D405 IR.
        # Calibration, diagnostics and triggered EMAT results are not periodic.
        for topic in recorded:
            if topic.endswith(('/image_raw', '/image_rect_raw')) and topic not in required:
                required.append(topic)
        return selected, recorded, required

    def _gap_event(self, event, gap):
        if self.run_dir:
            with (self.run_dir / 'stream_interruptions.jsonl').open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(dict(gap, event=event), ensure_ascii=False, allow_nan=False) + '\n')

    def _track_streams(self, now, live, stopping=False):
        """Mark observed silence per topic; device/guardian absence never stops a run.

        Missing frame counts cannot be inferred from receipt timestamps. Keep full
        transitions on disk and only the latest 100 intervals in status packets.
        """
        required = self.task.get('required_topics', self.config['required_topics'])
        missing = [t for t in required if now-live.get(t, -math.inf) >= DATA_TIMEOUT_SECONDS]
        wall = time.strftime('%Y-%m-%dT%H:%M:%S%z')
        changed = False
        for topic in required:
            gap = self.stream_gaps.get(topic)
            if topic in missing and gap is None:
                sequence = self.task.get('interruption_count', 0) + 1
                since = max(self.started if self.started is not None else now,
                            live.get(topic, self.started if self.started is not None else now))
                gap = {'id': sequence, 'device': sensor_for_topic(topic), 'topics': [topic],
                       'started_at': time.strftime('%Y-%m-%dT%H:%M:%S%z', time.localtime(time.time()-(now-since))),
                       'detected_at': wall, 'ended_at': None, 'duration_seconds': max(0., now-since),
                       'recovered': False, 'missing_frames': None, 'evidence': 'no_recent_valid_message',
                       'detection_timeout_seconds': DATA_TIMEOUT_SECONDS}
                self.stream_gaps[topic] = (gap, since)
                history = self.task.setdefault('stream_interruptions', [])
                history.append(gap)
                del history[:-100]
                self.task['interruption_count'] = sequence
                self.task['data_continuity'] = 'gaps'
                self._gap_event('missing', gap)
                changed = True
            elif topic not in missing and gap is not None:
                interval, since = self.stream_gaps.pop(topic)
                interval.update(ended_at=wall, duration_seconds=max(0., now-since), recovered=True)
                self._gap_event('recovered', interval)
                changed = True
        for interval, since in self.stream_gaps.values():
            interval.update(duration_seconds=max(0., now-since), observed_until=wall)
            if stopping:
                self._gap_event('stopped_while_missing', interval)
        self.task['missing_topics'] = missing
        self.task['active_interruptions'] = [dict(gap) for gap, _ in self.stream_gaps.values()]
        self.task['camera_data_state'] = 'recovering' if any(t.startswith('/d405/') for t in missing) else 'streaming'
        if missing:
            self.task['message'] = '持续采集中，等待设备恢复；数据缺口已标记：' + '、'.join(missing)
        elif self.task.get('data_continuity') == 'gaps':
            self.task['message'] = '设备数据已恢复，继续当前采集任务；本次数据含中断记录。'
        selected = self.task.get('sensors', [])
        self.task['sensor_status'] = [dict(s, status=(
            'missing' if any(t in missing for t in s['topics']) else
            'streaming' if any(t in required for t in s['topics']) else 'on_demand'))
            for s in sensor_catalog(self.task.get('record_topics', [])) if s['id'] in selected]
        if changed or stopping:
            self.persist()
        return missing

    def storage(self):
        root = Path(self.config["data_root"])
        result = {"mounted": False, "free_bytes": 0,
                  "minimum_free_bytes": self.config["minimum_free_bytes"], "path": str(root)}
        try:
            result.update(mounted=root.is_mount(), free_bytes=shutil.disk_usage(root).free)
        except OSError as error:
            # A removed or failed disk must reach the recording guard and UI;
            # it must not terminate the ROS timer or mask the original failure.
            result["error"] = str(error)
            result["mounted"] = False
        return result

    def snapshot(self):
        with self.lock:
            self.revision += 1
            task = copy.deepcopy(self.task)
            task.update(revision=self.revision, service_id=self.service_id)
            measurement = copy.deepcopy(self.measurement)
            measurement.update(revision=self.revision, service_id=self.service_id)
            replay = self.replay.snapshot()
            replay.update(revision=self.revision, service_id=self.service_id)
            if self.started is not None and task["status"] in ("recording", "stopping", "finalizing"):
                task["elapsed_seconds"] = time.monotonic() - self.started
            if self.run_dir:
                try:
                    task["bytes_written"] = sum(p.stat().st_size for p in self.run_dir.glob("bag/*.mcap"))
                except OSError as error:
                    task["storage_error"] = str(error)
            return {"capabilities": {"protocol_version": 3, "robot_id": "tank_inspection_robot", "mode": "hardware",
                    "operations": {name: {"supported": True, "timeout_ms": 120000} for name in self.ACTIONS
                                   if (not name.startswith('camera.') or self.camera_operation is not None)
                                   and (not name.startswith('vision.') or self.vision is not None)
                                   and (name != 'emat.measure' or self.config.get('emat', {}).get('enabled', True))
                                   and (not name.startswith('model.') or self.models is not None)},
                    "collection": {"profiles": [dict(self.collection_profile)],
                                   "sensors": sensor_catalog(self.configured_record_topics()),
                                   "sensor_selection": True, "continue_on_sensor_loss": True}},
                    "vision": dict(self.vision.snapshot() if self.vision else {"status": "unavailable"}, busy=self.vision_busy, revision=self.revision, service_id=self.service_id),
                    "models": dict(self.models.snapshot() if self.models else {"enabled": False}, busy=self.model_busy),
                    "task": task, "storage": self.storage(), "measurement": measurement, "replay": replay,
                    "camera_settings": dict(copy.deepcopy(self.camera_settings), revision=self.revision, service_id=self.service_id),
                    **({'mission': self.missions.snapshot()} if self.missions is not None else {})}

    def response(self, request, status, **extra):
        result = {"request_id": request["request_id"], "client_id": request.get("client_id", ""),
                  "action": request["action"], "status": status, **extra}
        with self.lock:
            key = (request.get("client_id", ""), request["request_id"])
            self.requests[key] = result
            # Original PNG replies are bounded separately from small command acknowledgements.
            images = [k for k,v in self.requests.items() if v.get('model_result', {}).get('image_chunk')]
            for old in images[:-4]: self.requests.pop(old, None)
            while len(self.requests) > 128:
                self.requests.popitem(last=False)
        self.packet("response", result)

    def handle(self, request):
        if not isinstance(request, dict):
            return
        ident, action = request.get("request_id"), request.get("action")
        if not isinstance(ident, str) or not 1 <= len(ident) <= 128 or not isinstance(action, str):
            return
        client = request.get("client_id", "")
        if not isinstance(client, str) or len(client) > 128:
            return
        parameters = request.get("parameters", {})
        if not isinstance(parameters, dict):
            self.response(request, "failed", error="参数格式错误")
            return
        with self.lock:
            if action.startswith('mission.'):
                if self.closed or self.missions is None:
                    self.response(request, 'failed', error='离线任务执行器未启用'); return
                try:
                    result = self.missions.handle(request)
                    if len(json.dumps(result, ensure_ascii=False, allow_nan=False).encode()) > 800000:
                        raise ValueError('任务状态超过通信预算，请查看隔离运行的 execution.json')
                    self.response(request, 'completed', mission=result)
                except (ValueError, KeyError, TypeError, OSError) as error:
                    self.response(request, 'failed', error=str(error))
                return
            previous = self.requests.get((client, ident))
            if previous:
                self.packet("response", previous)
                return
            if self.closed or action not in self.ACTIONS:
                self.response(request, "failed", error="不支持该操作")
                return
            if action.startswith('model.'):
                if self.models is None or self.model_busy:
                    self.response(request, 'failed', error='模型工作台未启用或正在处理操作'); return
                if action in ('model.train', 'model.activate', 'model.rollback') and (
                        self.vision_busy or (self.vision and self.vision.snapshot()['status'] in VISION_ACTIVE)
                        or self.replay_start_pending or self.replay.snapshot()['status'] in REPLAY_ACTIVE
                        or self.recorder is not None or self.task['status'] in ('preflighting', 'starting', 'recording', 'stopping', 'finalizing')):
                    self.response(request, 'failed', error='请先停止视觉、采集和回放'); return
                self.model_busy = True
                self.response(request, 'accepted')
                self.pool.submit(self.work, request); return
            if action in ('vision.start', 'vision.capture_start', 'collection.start', 'collection.preflight', 'replay.start') and self.models and (
                    self.model_busy or self.models.snapshot()['running']):
                self.response(request, 'failed', error='请先等待模型操作完成或停止训练'); return
            if action.startswith('vision.'):
                if self.vision is None:
                    self.response(request, 'failed', error='视觉巡迹服务未配置'); return
                if parameters and action not in ('vision.select_candidate', 'vision.clear_selection'):
                    self.response(request, 'failed', error='视觉巡迹操作不接受路径、命令或模型参数'); return
                if action == 'vision.status':
                    self.response(request, 'completed', **self.snapshot()); return
                if self.vision_busy:
                    self.response(request, 'failed', error='视觉巡迹操作正在处理，请等待结果'); return
                if action in ('vision.start', 'vision.capture_start') and (self.replay_start_pending or self.replay.snapshot()['status'] in REPLAY_ACTIVE):
                    self.response(request, 'failed', error='请先停止回放，再启动实时视觉巡迹'); return
                self.vision_busy = True
                self.response(request, 'accepted')
                self.pool.submit(self.work, request)
                return
            if action.startswith('camera.settings.'):
                if self.camera_operation is None or self.camera_busy:
                    self.response(request, 'failed', error='相机调参服务不可用或正在处理请求')
                    return
                if action != 'camera.settings.get' and (
                        self.recorder is not None or self.task['status'] in ('preflighting', 'starting', 'recording', 'stopping', 'finalizing')
                        or self.replay_start_pending or self.replay.snapshot()['status'] in REPLAY_ACTIVE):
                    self.response(request, 'failed', error='请先停止采集和回放，再调整相机参数')
                    return
                if self.camera_uncertain and action != 'camera.settings.get':
                    self.response(request, 'failed', error='上次调参未确认，请先读取当前参数')
                    return
                self.camera_busy = True
                self.camera_settings = dict(self.camera_settings, status='running', request_id=ident, error=None)
                self.response(request, 'accepted')
                self.pool.submit(self.work, request)
                return
            if (self.camera_busy or self.camera_uncertain) and action in ('collection.start', 'collection.preflight', 'replay.start'):
                self.response(request, 'failed', error='相机参数正在读取或调整，请稍后重试')
                return
            if action in ("collection.status", "replay.status"):
                self.response(request, "completed", **self.snapshot())
                if action == "replay.status":
                    self.replay.restore()
                return
            if action == "history.list":
                files = sorted((Path(self.config["data_root"]) / "runs").glob("WS-*/run.json"), reverse=True)[:50]
                history = []
                for path in files:
                    try:
                        history.append(json.loads(path.read_text()))
                    except (OSError, ValueError):
                        continue
                self.response(request, "completed", history=history)
                return
            if action == 'replay.start' and self.vision and (self.vision_busy or self.vision.snapshot()['status'] in VISION_ACTIVE):
                self.response(request, 'failed', error='请先停止实时视觉巡迹，再启动回放'); return
            if action.startswith("replay."):
                if action == "replay.start" and self.task["status"] in ("preflighting", "starting", "recording", "stopping", "finalizing"):
                    self.response(request, "failed", error="请先停止采集再回放")
                    return
                if action == "replay.start":
                    if self.replay_start_pending or self.replay.snapshot()["status"] in REPLAY_ACTIVE:
                        self.response(request, "failed", error="已有回放正在进行，请先停止回放")
                        return
                    self.replay_start_pending = True
                self.response(request, "accepted")
                self.pool.submit(self.work, request)
                return
            if action == "emat.measure":
                if not self.config.get("emat", {}).get("enabled", True):
                    self.response(request, "failed", error="电磁超声未配置")
                    return
                if parameters.get("source", "live") not in ("live", "saved"):
                    self.response(request, "failed", error="未知测厚数据来源")
                    return
                if self.measurement["status"] in ("running", "stopping"):
                    self.response(request, "failed", error="测厚正在进行")
                    return
                self.measure_cancel.clear()
                self.measurement = {"status": "running", "progress_percent": 0, "message": "正在测厚…",
                                    "source": parameters.get("source", "live"), "request_id": ident}
            elif action == "collection.stop":
                supplied_run = parameters.get("run_id")
                if supplied_run and supplied_run != self.task.get("run_id"):
                    self.response(request, "failed", error="采集批次不匹配")
                    return
                self.collection_cancel.set()
                self.measure_cancel.set()
                if self.measurement["status"] == "running":
                    self.measurement.update(status="stopping", message="正在停止测厚…")
                if self.task["status"] in ("stopping", "finalizing"):
                    self.response(request, "failed", error="正在停止并封存")
                    return
                if self.task["status"] in ("starting", "recording"):
                    self.task.update(status="stopping", message="正在关闭记录并封存…")
            else:
                if self.replay_start_pending or self.replay.snapshot()["status"] in REPLAY_ACTIVE:
                    self.response(request, "failed", error="请先停止回放再启动采集")
                    return
                if self.recorder is not None:
                    self.response(request, "failed", error="上一批记录进程尚未关闭，请先点击一键停止")
                    return
                if self.task["status"] in ("starting", "recording", "stopping", "finalizing", "preflighting"):
                    self.response(request, "failed", error="已有采集任务正在运行")
                    return
                self.collection_cancel.clear()
                self.failure_reason = ""
                self.run_dir = None
                self.started = None
                self.task = {"status": "starting" if action == "collection.start" else "preflighting"}
            self.response(request, "accepted")
            self.pool.submit(self.work, request)

    def work(self, request):
        action = request["action"]
        try:
            if action.startswith('model.'):
                if action in ('model.activate', 'model.rollback', 'model.train'):
                    if self.vision is None or self.vision.service_call('probe').get('available'):
                        raise RuntimeError('无法确认视觉节点已停止，拒绝模型操作')
                result = self.models.execute(action, request.get('parameters', {}))
                self.response(request, 'completed', model_result=result, **self.snapshot()); return
            if action.startswith('vision.'):
                if action == 'vision.start': self.vision.start()
                elif action == 'vision.capture_start': self.vision.start(capture_only=True)
                elif action == 'vision.stop': self.vision.stop()
                elif action in ('vision.select_candidate', 'vision.clear_selection'):
                    self.vision.select_candidate(request.get('parameters', {}), clear=action == 'vision.clear_selection')
                else:
                    with self.lock:
                        run_id = self.task.get('run_id') if self.task.get('status') == 'recording' else None
                    self.vision.save_sample(run_id)
            elif action.startswith('camera.settings.'):
                value = self.camera_operation(action, request.get('parameters', {}))
                with self.lock:
                    self.camera_settings = dict(value, status='completed', request_id=request['request_id'])
                    self.camera_uncertain = bool(value.get('fault'))
            elif action.startswith("replay."):
                if action == "replay.start":
                    self.replay.start(request.get("parameters", {}))
                elif action == "replay.stop":
                    self.replay.stop()
                else:
                    self.replay.command(action.split(".")[1])
            elif action == "emat.measure":
                if request.get("parameters", {}).get("source") == "saved":
                    self.measure_saved()
                else:
                    self.measure()
            else:
                with self.collection_lock:
                    if action == "collection.stop":
                        self.stop()
                    else:
                        self.preflight(request.get("parameters", {}))
                        if self.collection_cancel.is_set():
                            raise RuntimeError("采集启动已取消")
                        if action == "collection.start":
                            self.start(request.get("parameters", {}))
                        else:
                            with self.lock:
                                warnings = any(c['status'] == 'warning' for c in self.task['preflight_checks'])
                                self.task.update(status="ready", message="预检完成，可启动采集；缺失设备将等待恢复并标记缺口。" if warnings else "预检通过，可一键启动采集。")
            self.response(request, "completed", **self.snapshot())
        except Exception as error:
            if action.startswith('model.'):
                self.response(request, 'failed', error=str(error), **self.snapshot()); return
            if action.startswith('vision.'):
                self.response(request, 'failed', error=str(error), **self.snapshot()); return
            if action.startswith('camera.settings.'):
                with self.lock:
                    self.camera_settings = dict(self.camera_settings, status='failed', error=str(error))
                    if action != 'camera.settings.get':
                        self.camera_uncertain = True
                self.response(request, 'failed', error=str(error), **self.snapshot())
                return
            if action.startswith("replay."):
                self.response(request, "failed", error=str(error), **self.snapshot())
                return
            if action == "collection.start" and self.recorder is not None:
                self.stop_guarded()
            with self.lock:
                target = self.measurement if action == "emat.measure" else self.task
                target.update(status="failed", error=str(error), message=str(error))
                if action == "emat.measure":
                    target.pop("thickness_mm", None)
                if self.run_dir and action != "emat.measure":
                    self.persist()
            self.response(request, "failed", error=str(error), **self.snapshot())
        finally:
            if action.startswith('model.'):
                with self.lock: self.model_busy = False
            if action.startswith('vision.'):
                with self.lock: self.vision_busy = False
            if action.startswith('camera.settings.'):
                with self.lock:
                    self.camera_busy = False
            if action == "replay.start":
                with self.lock:
                    self.replay_start_pending = False

    def preflight(self, parameters=None):
        selected, recorded, required = self.collection_selection(parameters or {})
        storage = self.storage()
        now = time.monotonic()
        live = self.live_topics()
        checks = [{"label": "采集盘", "status": "passed" if storage["mounted"] else "failed"},
                  {"label": "剩余空间", "status": "passed" if storage["free_bytes"] >= self.config["minimum_free_bytes"] else "failed"}]
        checks += [{"label": topic, "status": "passed" if now - live.get(topic, -math.inf) < DATA_TIMEOUT_SECONDS else "warning",
                    "message": "数据正常" if now-live.get(topic, -math.inf) < DATA_TIMEOUT_SECONDS else "暂无数据，启动后等待恢复并标记缺口"}
                   for topic in required]
        with self.lock:
            self.task.update(preflight_checks=checks, sensors=selected, record_topics=recorded, required_topics=required)
        missing = [item["label"] for item in checks if item["status"] == "failed"]
        if missing:
            raise RuntimeError("采集预检失败：" + "、".join(missing))

    def start(self, parameters):
        selected, record_topics, required = self.collection_selection(parameters)
        share = ROOT / "ros2_ws/src/bringup/inspection_bringup/config"
        topics = yaml.safe_load((share / "record_topics.yaml").read_text())
        camera_settings = None
        if self.camera_operation and 'mindvision' in selected:
            try:
                camera_settings = self.camera_operation('camera.settings.get', {})
            except Exception as error:
                camera_settings = {'status': 'unavailable', 'error': str(error)}
        run_id = "WS-" + time.strftime("%Y%m%d_%H%M%S") + "-" + uuid.uuid4().hex[:8]
        directory = Path(self.config["data_root"]) / "runs" / run_id
        directory.mkdir(parents=True)
        cmd = ["ros2", "bag", "record", "--storage", "mcap", "--output", str(directory / "bag"),
               "--max-bag-size", str(topics["production"]["max_bag_size"]), "--max-bag-duration", "900",
               "--max-cache-size", str(self.config.get("record_cache_size", 268435456)), "--storage-config-file", str(self.config.get("record_storage_path", share / "mcap_writer_options.yaml")),
               "--qos-profile-overrides-path", str(self.config.get("record_qos_path", share / "qos_overrides.yaml")), *record_topics]
        if self.config.get('metric_capture', {}).get('enabled') is True:
            from .data.metric_capture import snapshot_capture
            snapshot_capture(directory, self.config)
        with self.lock:
            self.run_dir = directory
            self.started = None
            self.stream_gaps = {}
            self.task.update(status="starting", run_id=run_id, run_directory=str(directory),
                             stream_interruptions=[], active_interruptions=[], interruption_count=0, sensors=selected, data_continuity='continuous', camera_data_state='starting',
                             collection_profile=dict(self.collection_profile),
                             required_topics=list(required),
                             record_topics=list(record_topics),
                             hardware=copy.deepcopy(self.config.get("hardware", {})),
                             camera_settings=camera_settings,
                             started_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"), message="正在创建采集文件…",
                             metadata={key: str(parameters.get(key, ""))[:500] for key in ("task_name", "asset_id", "seam_id", "operator_note")})
            if self.collection_cancel.is_set():
                raise RuntimeError("采集启动已取消")
            self.recorder_log = (directory / "recorder.log").open("wb")
            try:
                self.recorder = subprocess.Popen(cmd, stdout=self.recorder_log, stderr=subprocess.STDOUT, start_new_session=True)
            except Exception:
                self.recorder_log.close()
                raise
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            if self.collection_cancel.is_set():
                self.stop()
                raise RuntimeError("采集启动已取消")
            if self.recorder.poll() is not None:
                raise RuntimeError("记录进程启动失败，请查看 " + str(directory / "recorder.log"))
            if list((directory / "bag").glob("*.mcap")):
                with self.lock:
                    self.started = time.monotonic()
                    self.task.update(status="recording", message="正在采集，数据目录：" + str(directory),
                                     mcap_status="recording", video_status="recorded_in_mcap")
                    self.persist()
                return
            self.collection_cancel.wait(.1)
        self.stop()
        raise RuntimeError("记录文件创建超时")

    def persist(self):
        if self.run_dir:
            record = copy.deepcopy(self.task)
            record["path_hint"] = str(self.run_dir)
            record["finalize_status"] = record["status"]
            save_json(self.run_dir / "run.json", record)

    def stop(self):
        with self.lock:
            process = self.recorder
            if process is None:
                return
            # Check before shutting down the writer. A stream may have written
            # only one frame and then stopped before the periodic guard ran.
            now, live = time.monotonic(), self.live_topics()
            required = self.task.get('required_topics', self.config['required_topics'])
            try:
                stale = self._track_streams(now, live, stopping=True)
            except OSError as error:
                # A failed journal write must not prevent closing the recorder.
                self.failure_reason = self.failure_reason or "采集记录无法写入：" + str(error)
                stale = [t for t in required if now-live.get(t, -math.inf) >= DATA_TIMEOUT_SECONDS]
            self.task["stream_checks_at_stop"] = [
                {"label": topic, "status": "failed" if topic in stale else "passed"}
                for topic in required]
            self.task.update(status="stopping", message="正在正常关闭 MCAP 写入…")
        forced = False
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                forced = True
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=10)
        with self.lock:
            if self.recorder_log:
                self.recorder_log.close()
                self.recorder_log = None
            self.recorder = None
            self.task.update(status="finalizing", message="正在检查各设备的实际记录数量…",
                             elapsed_seconds=time.monotonic() - self.started if self.started else 0)
        metadata_path = self.run_dir / "bag/metadata.yaml"
        counts = {}
        files_ok = False
        if metadata_path.exists():
            metadata = yaml.safe_load(metadata_path.read_text())["rosbag2_bagfile_information"]
            counts = {item["topic_metadata"]["name"]: item["message_count"] for item in metadata["topics_with_message_count"]}
            files = metadata.get("relative_file_paths", [])
            files_ok = bool(files) and all(mcap_closed(self.run_dir / "bag" / p) for p in files)
        missing = [topic for topic in required if counts.get(topic, 0) <= 0]
        complete = files_ok and not missing and not forced and process.returncode == 0 and not self.failure_reason and self.task.get("data_continuity") != "gaps"
        with self.lock:
            self.task.update(status="complete" if complete else "incomplete", complete=complete,
                             topic_counts=counts, writer_closed=not forced, mcap_valid=files_ok,
                             mcap_validation="file_footer_and_topic_metadata",
                             mcap_status="closed" if files_ok else "invalid", video_status="recorded_in_mcap",
                             message="采集已停止，文件已保存：" + str(self.run_dir) if complete else
                             "采集已停止，数据未完整：" + (self.failure_reason or "、".join(missing) or
                             ("已保存，数据含中断记录：" + "、".join(stale) if self.task.get("data_continuity") == "gaps" else "MCAP 未正常关闭")),
                             finalize_checks=[{"label": "writer 关闭", "status": "passed" if not forced and process.returncode == 0 else "failed"},
                                              {"label": "MCAP 文件", "status": "passed" if files_ok else "failed"}] +
                                             [{"label": t, "status": "passed" if counts.get(t, 0) > 0 else "failed"} for t in required])
            self.persist()

    def measure(self):
        import serial
        settings = self.config["emat"]
        device = Path(settings["serial_port"])
        if not device.exists():
            raise RuntimeError("电磁超声串口未连接：" + str(device))
        hardware = self.config.get("hardware", {})
        eddy = Path(hardware.get("eddy_device", "/dev/eddy"))
        if hardware.get("start_eddy", True) and eddy.exists() and device.resolve() == eddy.resolve():
            raise RuntimeError("电磁超声与涡流串口冲突")
        count = int(settings["sample_count"])
        if not 256 <= count <= 65536:
            raise ValueError("电磁超声采样数量超出范围")
        directory = Path(self.config["data_root"]) / "measurements" / (time.strftime("%Y%m%d_%H%M%S") + "-" + uuid.uuid4().hex[:8])
        storage = self.storage()
        if not storage["mounted"] or storage["free_bytes"] < self.config["minimum_free_bytes"]:
            raise RuntimeError("采集盘未挂载或空间不足")
        directory.mkdir(parents=True)
        args = SimpleNamespace(raw_hex_trace=False, write_timeout_ms=500, ack_timeout_ms=500, inter_command_delay_ms=800)
        data = bytearray()
        with serial.Serial(str(device), baudrate=int(settings["baudrate"]), timeout=.05, write_timeout=.5, exclusive=True) as port:
            try:
                self.serial_api.run_start(port, args)
            except self.serial_api.ReadTimeout as error:
                raise RuntimeError("电磁超声启动/清零应答超时，请检查设备供电和串口连接") from error
            interval = float(settings["read_interval_ms"]) / 1000
            if not math.isfinite(interval) or interval < 0:
                raise ValueError("读取间隔无效")
            previous = None
            last_report = 0
            try:
                for index in range(count):
                    if self.measure_cancel.is_set():
                        raise RuntimeError("测厚已停止")
                    if previous is not None:
                        self.measure_cancel.wait(max(0, previous + interval - time.monotonic()))
                    if self.measure_cancel.is_set():
                        raise RuntimeError("测厚已停止")
                    previous = time.monotonic()
                    self.serial_api.write_exactly(port, b"\x00", .5)
                    data.extend(self.serial_api.read_exactly(port, 1, .5))
                    if previous - last_report > .5:
                        with self.lock:
                            self.measurement.update(progress_percent=(index + 1) / count * 95,
                                                    message=f"正在读取波形 {index + 1}/{count}…")
                        last_report = previous
            except Exception:
                (directory / "waveform.partial.txt").write_text(" ".join(f"{v:02X}" for v in data), encoding="ascii")
                raise
        (directory / "waveform.txt").write_text(" ".join(f"{v:02X}" for v in data), encoding="ascii")
        if self.publish_ultrasound:
            self.publish_ultrasound(list(data), float(settings["sampling_rate_hz"]))
        self.analyse_waveform(list(data), directory / "waveform.txt", "live")

    def measure_saved(self):
        settings = self.config["emat"]
        # Last successfully acquired live waveform takes priority over the
        # configured project waveform. Never load partial data.
        captures = sorted((Path(self.config["data_root"]) / "measurements").glob("*/waveform.txt"),
                          key=lambda p: p.stat().st_mtime, reverse=True)
        path = captures[0] if captures else ROOT / settings["saved_waveform"]
        self.analyse_waveform(self.algorithm.read_signal(path), path, "saved")

    def analyse_waveform(self, data, path, source):
        settings = self.config["emat"]
        for key in ("sound_speed_m_s", "sampling_rate_hz"):
            if not math.isfinite(float(settings[key])) or float(settings[key]) <= 0:
                raise ValueError("声速或采样率无效")
        analysis = self.algorithm.analyse(list(data), float(settings["sound_speed_m_s"]),
                                          float(settings["sampling_rate_hz"]), float(settings["adc_zero"]), int(settings["start_sample"]))
        thickness = float(analysis["thickness_mm"])
        if not math.isfinite(thickness) or thickness <= 0:
            raise RuntimeError("测厚算法未得到有效结果")
        if self.measure_cancel.is_set():
            raise RuntimeError("测厚已停止")
        result = {"status": "completed", "thickness_mm": thickness, "unit": "mm", "progress_percent": 100,
                  "measurement_id": uuid.uuid4().hex,
                  "request_id": self.measurement.get("request_id"),
                  "sample_count": len(data), "sound_speed_m_s": settings["sound_speed_m_s"],
                  "sampling_rate_hz": settings["sampling_rate_hz"], "echo_count": len(analysis["echo_peaks"]),
                  "calibrated": bool(settings["calibrated"]), "waveform_path": str(path), "source": source,
                  "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                  "message": f"算法结果：{thickness:.4f} mm · " + ("实时采集" if source == "live" else "已有波形：" + path.name)}
        if source == "live":
            save_json(path.with_name("result.json"), result)
        else:
            storage = self.storage()
            if not storage["mounted"] or storage["free_bytes"] < self.config["minimum_free_bytes"]:
                raise RuntimeError("采集盘未挂载或空间不足")
            results = Path(self.config["data_root"]) / "measurements/analysis"
            results.mkdir(parents=True, exist_ok=True)
            save_json(results / (time.strftime("%Y%m%d_%H%M%S") + "-" + uuid.uuid4().hex[:8] + ".json"), result)
        with self.lock:
            self.measurement = result

    def tick(self):
        with self.lock:
            if self.missions is not None:
                self.missions.tick()
            if self.recorder and self.task["status"] == "recording":
                reason = ""
                storage = self.storage()
                if self.recorder.poll() is not None:
                    reason = "记录进程异常退出"
                elif not storage["mounted"]:
                    reason = "采集盘已卸载，已自动停止"
                elif storage["free_bytes"] < self.config["minimum_free_bytes"]:
                    reason = "采集盘空间不足，已自动停止"
                else:
                    now = time.monotonic()
                    live = self.live_topics()
                    try:
                        self._track_streams(now, live)
                    except OSError as error:
                        reason = "采集记录无法写入：" + str(error)
                if reason:
                    self.failure_reason = reason
                    self.task.update(status="stopping", message=reason)
                    self.pool.submit(self.stop_guarded)
        self.packet("status_update", self.snapshot())

    def stop_guarded(self):
        try:
            with self.collection_lock:
                self.stop()
        except Exception as error:
            with self.lock:
                self.task.update(status="failed", message=str(error))
                self.persist()

    def close(self):
        with self.lock:
            self.closed = True
            if self.missions is not None:
                self.missions.close()
            self.collection_cancel.set()
            self.measure_cancel.set()
        self.pool.shutdown(wait=True)
        if self.models: self.models.close()
        if self.vision: self.vision.close()
        self.replay.close()
        self.stop_guarded()
