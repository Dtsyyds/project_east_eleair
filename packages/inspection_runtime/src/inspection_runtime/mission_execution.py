"""Single-owner, persistent mission state machine for OFFLINE / SHADOW use only.

Uses the delivered B planner/ledger verbatim. There is intentionally no actuator
adapter in this module: intents cannot reach tracking, ROS, serial or a bridge.
"""
from __future__ import annotations

import copy
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import threading
import time
import uuid

from . import tank_mission as contract
from . import mission_evidence
from . import mission_regions


ACTIONS = tuple("mission."+x for x in (
    "load", "status", "start", "observe", "confirm_transfer", "confirm_target",
    "quality", "finish_segment", "pause", "resume", "cancel", "stop", "tracking",
    "interface", "bind_target", "review_interval", "metric_progress", "shadow_step"))
ACTIVE = {"waiting_ready", "manual_transfer", "confirm_target", "scanning", "verify_segment", "returning_exit"}


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def file_sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def atomic_json(path, value):
    """Same-filesystem replace + file/directory fsync, under the executor flock."""
    temp = path.with_name(path.name+"."+uuid.uuid4().hex+".tmp")
    try:
        with temp.open("x") as stream:
            json.dump(value, stream, ensure_ascii=False, allow_nan=False)
            stream.flush(); os.fsync(stream.fileno())
        os.replace(temp, path)
        fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try: os.fsync(fd)
        finally: os.close(fd)
    finally:
        if temp.exists(): temp.unlink()


class MissionExecutor:
    """Owns one run; accepts only locally configured B preview and admission.

    Observations are explicit synthetic/mock inputs or passive shadow evidence.
    They are never observations from an automatically started hardware adapter.
    """
    def __init__(self, run_dir, policy, *, clock=time.monotonic, wall=time.time):
        self.run_dir = Path(run_dir).resolve()
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.policy = copy.deepcopy(policy)
        require(policy.get('schema_version') == 'tank_mission_execution_policy_v1', 'execution_policy_schema_incompatible')
        require(policy.get("enabled") is True, "feature_disabled")
        require(policy.get("mode") in ("mock", "shadow"), "physical_execution_not_available")
        for key in ("freshness_s", "pose_tolerance_m", "yaw_tolerance_rad", "position_error_m", "probe_coverage_m"):
            require(contract.positive(policy.get(key)), "invalid_policy:"+key)
        require(policy.get("overlap_basis"), "overlap_error_budget_required")
        self.clock, self.wall, self.lock = clock, wall, threading.RLock()
        self.owner_file = (self.run_dir/"owner.lock").open("a+")
        try:
            fcntl.flock(self.owner_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self.owner_file.close(); raise ValueError("mission_owner_already_running")
        self.path = self.run_dir/"execution.json"
        self.latest, self.received, self.sequence = None, None, -1
        self.telemetry_requests = {}
        self.closed = False
        self.state = dict(schema_version="tank_mission_execution_v1", mode=policy["mode"],
                          status="idle", mission_id=None, attempt_id=uuid.uuid4().hex,
                          generation=uuid.uuid4().hex, owner=None, segment_index=0,
                          reason=None, requests={}, intents=[], transitions=[], inspection_complete=False,
                          physical_execution=False, policy_sha256=contract.digest(policy))
        try:
            if self.path.exists():
                self.state = contract.load(self.path)
                require(self.state["schema_version"] == "tank_mission_execution_v1" and
                        self.state["policy_sha256"] == contract.digest(policy), "checkpoint_policy_mismatch")
                self.state["attempt_id"] = uuid.uuid4().hex
                self.state["generation"] = uuid.uuid4().hex
                self.state.pop('tracking_shadow', None)
                if self.state["status"] not in ("idle", "cancelled", "stopped", "completed", "shadow_completed",
                                                 "waiting_region_transfer", "region_blocked"):
                    self._transition("paused", "process_restart_requires_revalidation")
                self._intent("stop_inhibit", "startup_no_replay_of_prior_intents")
            self._save()
        except Exception:
            self.owner_file.close(); raise

    def _save(self):
        atomic_json(self.path, self.state)

    def _intent(self, action, reason):
        self.state["intents"].append(dict(action=action, reason=reason,
            generation=self.state["generation"], attempt_id=self.state["attempt_id"],
            monotonic_s=self.clock(), dispatched=False, mode=self.policy["mode"]))
        self.state["intents"] = self.state["intents"][-128:]

    def _transition(self, status, reason=None):
        self.state["status"], self.state["reason"] = status, reason
        self.state["transitions"].append(dict(status=status, reason=reason, monotonic_s=self.clock(),
                                             generation=self.state["generation"]))
        self.state["transitions"] = self.state["transitions"][-256:]

    def _invalidate(self, status, reason):
        self.state["generation"] = uuid.uuid4().hex
        self.latest, self.received, self.sequence = None, None, -1
        self._intent("stop_inhibit", reason)
        self._transition(status, reason)

    def _segment(self):
        segments = self.state.get("execution_plan", {}).get("segments", [])
        i = self.state["segment_index"]
        return segments[i] if i < len(segments) else None

    def snapshot(self):
        with self.lock:
            result = {k: copy.deepcopy(v) for k, v in self.state.items()
                      if k not in ("bundle", "requests", "execution_plan", "admission", "ledger", "interface_evidence", "target_binding",
                                   "region_bundles", "sequence_admission", "whole_export")}
            if 'region_sequence' in self.state:
                result['region_sequence'] = mission_regions.snapshot(self)
            result['interfaces'] = mission_evidence.view(self.state, self.clock(), self.policy['freshness_s'])
            metric = result.get('metric_progress')
            if metric and (metric['generation'] != self.state['generation'] or metric['attempt_id'] != self.state['attempt_id'] or self.clock()-metric['received_monotonic_s'] > metric['freshness_s']):
                metric.update(valid=False, reason='stale_attempt_or_timeout', interval_m=None)
            result.update(enabled=True, executor_available=True, hardware_adapter="not_installed",
                          current_segment=copy.deepcopy(self._segment()), observation_queue_depth=int(self.latest is not None))
            if "bundle" in self.state:
                b = self.state["bundle"]
                progress, _ = contract.progress(b["map"], b["config"], self.state["ledger"])
                for task_id, row in progress.items():
                    row['reviewed_record_count'] = len(row.pop('records'))
                    pending = [e['interval_m'] for e in self.state['ledger'].get('pending_reviews', []) if e['task_id'] == task_id]
                    row['pending_intervals_m'] = contract.subtract(contract.merge(pending), row['valid_intervals_m'] + row['rescan_intervals_m'])
                    row['pending_review_count'] = sum(e['task_id'] == task_id for e in self.state['ledger'].get('pending_reviews', []))
                    if task_id in self.state['ledger'].get('plan_blockers', {}):
                        row.update(copy.deepcopy(self.state['ledger']['plan_blockers'][task_id]))
                result["progress"] = progress
                for task_id, row in progress.items():
                    groups = {}
                    for e in self.state['ledger'].get('metric_observations', []):
                        if e.get('task_id') == task_id and e.get('valid') and e.get('interval_m'):
                            key = e['geometry_ref']['sha256']
                            group = groups.setdefault(key, dict(geometry_version=e['geometry_version'], reference_point=e['reference_point'], intervals_m=[]))
                            group['intervals_m'].append(e['interval_m'])
                    for group in groups.values(): group['intervals_m'] = contract.merge(group['intervals_m'])
                    row['traversed_by_geometry'] = groups
                    current = self.state.get('metric_progress', {}).get('geometry_ref', {}).get('sha256')
                    row['traversed_intervals_m'] = groups.get(current, {}).get('intervals_m', [])
                result['ledger_reference'] = 'execution.json#/ledger'
                result["plan_id"] = self.state["execution_plan"]["plan_id"]
                result["map_version"] = b["map"]["map_version"]
                result["configuration_version"] = b["config"]["configuration_version"]
                result["relationships"] = b["map"]["relationships"]
            return result

    def _admit(self, bundle, admission, *, allow_incomplete=False):
        require(bundle.get("schema_version") == "tank_mission_preview_v1", "B_preview_schema_required")
        m, c, p = bundle["map"], bundle["config"], bundle["plan"]
        require(p.get("schema_version") == contract.PLAN_SCHEMA, "plan_schema_incompatible")
        actual = contract.plan(m, c, p["region_id"], p["requested_task_ids"], p["strategy"],
                               bundle.get("progress"), p["start_node"])
        require(actual == p, "plan_content_or_id_mismatch")
        require(allow_incomplete or (p["complete"] and p["exit_path_exists"] and not p["search_exhausted"]),
                "incomplete_or_unreachable_plan")
        require(all(t["type"] == "weld_scan" for t in p["tasks"]), "unsupported_task_type")
        require(p["executable"] is False and p["execution_authorized"] is False, "unexpected_physical_authorization")
        require(admission.get("schema_version") == "tank_mission_admission_v1" and
                admission.get("preview_sha256") == contract.digest(bundle), "admission_preview_binding")
        require(admission.get("mode") == self.policy["mode"] and admission.get("physical_execution") is False,
                "admission_mode")
        require(contract.numbers([admission.get("issued_at"), admission.get("expires_at")], 2) and
                admission["issued_at"] <= self.wall() < admission["expires_at"], "plan_expired_or_not_yet_valid")
        require(admission.get("mission_id") and len(admission["mission_id"]) <= 128, "mission_identity_missing")
        require(admission.get("dependencies") == {"transit":"manual", "probe":"mock" if self.policy["mode"] == "mock" else "unconnected",
                "quality":"synthetic_review" if self.policy["mode"] == "mock" else "unconnected"}, "dependencies_incompatible")
        require(admission.get("relationships") == m["relationships"], "calibration_applicability_mismatch")
        for item in admission["runtime_files"]:
            # Runtime file list is created by the local prepare command, not a
            # WebSocket parameter. Verify actual model/config/source bytes.
            require(file_sha(item["path"]) == item["sha256"], "runtime_model_or_configuration_changed")
        require(len(admission["runtime_files"]) >= 2, "runtime_bindings_missing")
        if self.policy["mode"] == "mock":
            require(m["origin"] == "synthetic_fixture", "mock_cannot_claim_real_mission")

    def _evidence_ref(self, ref):
        require(isinstance(ref, dict), 'evidence_reference_required')
        path = (self.run_dir/'records'/ref.get('source_ref', '')).resolve()
        require(path.is_relative_to((self.run_dir/'records').resolve()) and path.is_file(), 'evidence_path_invalid')
        require(path.stat().st_size <= 2000000, 'use_small_evidence_manifest_not_full_bag')
        require(file_sha(path) == ref.get('sha256'), 'evidence_hash_mismatch')
        return copy.deepcopy(ref)

    def _audit(self, p):
        require(contract.label(p.get('reason')) and contract.label(p.get('session_id')), 'audit_reason_and_session_required')
        return dict(attempt_id=self.state['attempt_id'], generation=self.state['generation'],
                    mission_id=self.state['mission_id'], region_id=self.state['execution_plan']['region_id'],
                    map_sha256=self.state['ledger']['map_sha256'], config_sha256=self.state['ledger']['config_sha256'],
                    observed_monotonic_s=self.clock(), reason=p['reason'], session_id=p['session_id'],
                    evidence_ref=self._evidence_ref(p.get('evidence_ref')))

    def _fresh(self, *, scan=False):
        if self.latest is None or self.received is None or self.clock()-self.received > self.policy["freshness_s"]:
            return "observation_timeout"
        o = self.latest
        for key in ("authority_valid", "pose_valid", "acquisition_ready"):
            if o.get(key) is not True: return key+"_unavailable"
        if o.get("manual_takeover") is True: return "manual_takeover"
        if not contract.numbers(o.get("pose_sz_yaw"), 3): return "invalid_surface_pose"
        if self.policy["mode"] == "shadow":
            if any(v["status"] != "verified" for v in self.state["bundle"]["map"]["relationships"].values()):
                return "calibration_unverified"
            return "probe_and_quality_adapters_unconnected"
        if o.get("probe_feedback") != "mock": return "probe_feedback_unconnected"
        if scan:
            if o.get("line_valid") is not True or o.get("predicted_only") is not False: return "line_lost_or_predicted"
            if o.get("probe_contact_confirmed") is not True: return "probe_contact_unconfirmed"
            if o.get("quality_valid") is not True: return "acquisition_quality_insufficient"
            segment = self._segment()
            if not segment or o.get("weld_id") != self._task(segment)["weld_id"]: return "target_identity_lost"
            task = self._task(segment)
            start, end = task['path'][0]['start'], task['path'][0]['end']
            if contract.point_segment_distance(o['pose_sz_yaw'][:2], start, end) > self.policy['pose_tolerance_m']:
                return 'target_position_mismatch'
            heading = math.atan2(end[1]-start[1], end[0]-start[0]) + (math.pi if segment['direction'] == 'reverse' else 0)
            if abs(contract.angle_delta(o['pose_sz_yaw'][2], heading)) > self.policy['yaw_tolerance_rad']:
                return 'target_direction_mismatch'
        return None

    def _task(self, segment):
        return next(t for t in self.state["bundle"]["map"]["tasks"] if t["task_id"] == segment["task_id"])

    def _at_node(self, node):
        expected = self.state["bundle"]["map"]["nodes"][node]["pose_sz_yaw"]
        pose = self.latest["pose_sz_yaw"]
        require(math.dist(pose[:2], expected[:2]) <= self.policy["pose_tolerance_m"] and
                abs(contract.angle_delta(pose[2], expected[2])) <= self.policy["yaw_tolerance_rad"], "arrival_pose_or_direction_mismatch")

    def _advance(self):
        segment = self._segment()
        if segment is None:
            if 'region_sequence' in self.state:
                mission_regions.advance(self)
                return
            states, _ = contract.progress(self.state["bundle"]["map"], self.state["bundle"]["config"], self.state["ledger"])
            require(all(not states[t]["remaining_intervals_m"] for t in self.state["execution_plan"]["requested_task_ids"]), "uncompleted_intervals")
            require(self.state.get("confirmed_node") == self.state["execution_plan"]["exit_node"], "exit_not_confirmed")
            self.state["inspection_complete"] = True
            self._invalidate("completed", "synthetic_quality_and_exit_confirmed")
        elif segment["kind"] == "connection":
            self._transition("returning_exit" if segment.get("purpose") == "safe_exit" else "manual_transfer")
            self._intent("stop_inhibit", "manual_transfer_requires_existing_owner_handoff")
        else:
            self._transition("confirm_target")

    def handle(self, request):
        with self.lock:
            require(not self.closed, "executor_closed")
            action = request["action"]
            require(action in ACTIONS, "unsupported_mission_action")
            require(len(json.dumps(request, ensure_ascii=False, allow_nan=False).encode()) <= 200000,
                    'mission_request_size_limit')
            if action == "mission.status": return self.snapshot()
            ident, client = request.get("request_id"), request.get("client_id")
            require(contract.label(ident) and contract.label(client), "request_identity_required")
            key = json.dumps([client, ident])
            signature = contract.digest(request)
            previous = self.state["requests"].get(key)
            if previous:
                require(previous["signature"] == signature, "request_id_payload_conflict")
                return dict(self.snapshot(), duplicate=True, original_outcome=previous["outcome"])
            require(len(self.state["requests"]) < 10000, "request_limit_new_run_required")
            require(self.state["owner"] in (None, client), "mission_has_different_owner")
            parameters = request.get("parameters", {})
            require(isinstance(parameters, dict), "parameters_required")
            if action == 'mission.tracking':
                previous_telemetry = self.telemetry_requests.get(key)
                if previous_telemetry:
                    require(previous_telemetry == signature, 'request_id_payload_conflict')
                    return dict(self.snapshot(), duplicate=True)
                previous_status = self.state['status']
                self._dispatch(action, parameters)
                self.telemetry_requests[key] = signature
                if len(self.telemetry_requests) > 128:
                    self.telemetry_requests.pop(next(iter(self.telemetry_requests)))
                # Passive high-rate telemetry is replaceable, not inspection
                # progress. Stop transitions must still reach durable storage.
                if self.state['status'] != previous_status: self._save()
                return self.snapshot()
            before = copy.deepcopy(self.state)
            try:
                self._dispatch(action, parameters)
                self.state["owner"] = client
                self.state["requests"][key] = dict(signature=signature, outcome=self.state["status"])
                self._save()
            except Exception:
                # Ledger changes only survive a completed durable transaction.
                self.state = before
                raise
            return self.snapshot()

    def _dispatch(self, action, p):
        status = self.state["status"]
        if mission_regions.dispatch(self, action, p):
            return
        require(action != 'mission.shadow_step', 'synthetic_sequence_not_enabled')
        if action == "mission.load":
            require(status == "idle", "mission_already_loaded")
            require(not p, "load_uses_locally_configured_files_only")
            bundle, admission = contract.load(self.run_dir/"preview.json"), contract.load(self.run_dir/"admission.json")
            self._admit(bundle, admission)
            ledger = bundle.get("progress") or contract.new_ledger(bundle["map"], bundle["config"], admission["mission_id"])
            require(ledger["mission_id"] == admission["mission_id"], "mission_progress_identity_mismatch")
            self.state.update(bundle=bundle, admission=admission, mission_id=admission["mission_id"],
                              ledger=ledger, execution_plan=copy.deepcopy(bundle["plan"]), confirmed_node=None)
            if self.policy.get('synthetic_walkthrough') is True:
                require(self.policy['mode'] == 'shadow', 'synthetic_shadow_only')
                bundles = contract.load(self.run_dir/'region_previews.json')
                require(bundles[0] == bundle, 'initial_region_binding_mismatch')
                sequence_id = mission_regions.validate(bundles)
                if 'whole_export_sha256' in admission:
                    export = contract.load(self.run_dir/'whole_export.json')
                    require(contract.digest(export) == admission['whole_export_sha256'], 'whole_admission_binding')
                    self.state['whole_export'] = export
                    sequence_id = export['plan']['plan_id']
                    ledger['plan_blockers'] = {
                        t['task_id']: dict(blocked_intervals_m=t['remaining_intervals_m'],
                                           blocking_reasons=t['blocking_reasons'])
                        for b in bundles for t in b['plan']['tasks'] if t['blocking_reasons']}
                self.state.update(region_bundles=bundles, sequence_admission=copy.deepcopy(admission),
                                  region_sequence=dict(sequence_id=sequence_id, active_index=0, pending_transfer=None))
                mission_regions.revalidate(self)
            self._transition("loaded"); return
        require("bundle" in self.state, "load_plan_first")
        if action in ("mission.pause", "mission.cancel", "mission.stop"):
            if status in ('completed', 'cancelled', 'shadow_completed'):
                require(action in ('mission.stop', 'mission.cancel'), 'mission_terminal')
                self._intent('stop_inhibit', 'terminal_mission_remains_terminal'); return
            target = {"mission.pause":"paused", "mission.cancel":"cancelled", "mission.stop":"stopped"}[action]
            self._invalidate(target, action)
            return
        if action in ("mission.start", "mission.resume"):
            require(status in (("loaded",) if action == "mission.start" else ("paused", "stopped")), "invalid_start_resume_state")
            self._admit(self.state["bundle"], self.state["admission"])
            if action == "mission.resume":
                node = p.get("confirmed_start_node")
                require(node in self.state["bundle"]["map"]["nodes"], "resume_requires_confirmed_start_node")
                b, old = self.state["bundle"], self.state["execution_plan"]
                new = contract.plan(b["map"], b["config"], old["region_id"], old["requested_task_ids"],
                                    old["strategy"], self.state["ledger"], node)
                require(new["complete"] and new["exit_path_exists"], "no_safe_resume_plan")
                overlap = self.policy["position_error_m"]+self.policy["probe_coverage_m"]/2
                for seg in new["segments"]:
                    if seg["kind"] == "detection":
                        lo, hi = seg["scan_interval_m"]
                        seg["resume_intervals_m"] = contract.merge([
                            [max(lo, a-overlap), z] if seg["direction"] == "forward" else [a, min(hi, z+overlap)]
                            for a, z in seg["required_intervals_m"]])
                        seg["overlap_m"] = overlap
                self.state.update(execution_plan=new, segment_index=0)
            self.state["inspection_complete"] = False
            self._invalidate("waiting_ready", "fresh_authority_pose_target_and_acquisition_required")
            return
        require(p.get("generation") == self.state["generation"], "stale_attempt_callback")
        if action == 'mission.metric_progress':
            require(status not in ('paused', 'cancelled', 'completed', 'stopped'), 'metric_inactive')
            require(self.wall() < self.state['admission']['expires_at'], 'plan_expired')
            audit = self._audit(p)
            ref = self._evidence_ref(p.get('geometry_ref'))
            geometry = contract.load(self.run_dir/'records'/ref['source_ref'])
            relation = geometry.get('reference_relation', {})
            if relation.get('verified') is True:
                self._evidence_ref(relation.get('evidence_ref'))
            self._evidence_ref(p.get('validity_evidence'))
            binding = mission_evidence.view(self.state, self.clock(), self.policy['freshness_s'])['target_binding']
            previous = self.state.get('metric_progress')
            item = mission_evidence.metric_position(p, geometry, previous, binding, self.clock(), self.state['attempt_id'], self.state['generation'])
            if not binding or binding.get('geometry_ref') != ref:
                item.update(valid=False, reason='geometry_changed_rebind_required', interval_m=None)
            task = next((t for t in self.state['bundle']['map']['tasks'] if binding and t['task_id'] == binding['task_id']), None)
            if task and abs(sum((x-y)**2 for x,y in zip(geometry['start_m'], geometry['end_m']))**.5-task['length_m']) > 1e-7:
                item.update(valid=False, reason='geometry_task_length_mismatch', interval_m=None)
            events = self.state['ledger'].setdefault('metric_observations', [])
            require(len(events) < 10000, 'metric_event_limit')
            audit['audit_reason'] = audit.pop('reason')
            item.update(task_id=binding['task_id'] if binding else p.get('task_id'), **audit)
            if previous and item['reason'] == 'duplicate_or_old_source':
                # Preserve the high watermark, but break continuity on rejected observations.
                item['source_stamp_ns'] = previous['source_stamp_ns']
            events.append(copy.deepcopy(item))
            self.state['metric_progress'] = item
            return
        if action in ('mission.interface', 'mission.bind_target', 'mission.review_interval'):
            require(status not in ('cancelled', 'completed', 'stopped'), 'mission_terminal')
            require(self.wall() < self.state['admission']['expires_at'], 'plan_expired')
            if action == 'mission.interface':
                self._evidence_ref(p.get('evidence_ref'))
                evidence = self.state.setdefault('interface_evidence', {})
                name = p.get('channel')
                item = mission_evidence.adapt(p, evidence.get(name), self.clock(), self.state['attempt_id'], self.state['generation'])
                previous = evidence.get(name)
                evidence[name] = item
                if name == 'authority' and (item['facts']['ros_owner_observed'] is not True or
                        item['facts']['remote_rearm_required'] is not False or
                        (previous and previous['facts']['chassis_return_count'] != item['facts']['chassis_return_count'])):
                    self._invalidate('paused', 'observed_authority_requires_revalidation')
                elif name in ('tracking', 'lio_tracking') and status in ('scanning', 'verify_segment') and (
                        item['facts'].get('observation_valid', item['facts'].get('lio_tracking_observed')) is not True):
                    self._invalidate('paused', 'observed_tracking_unavailable')
                return
            task = next((t for t in self.state['bundle']['map']['tasks'] if t['task_id'] == p.get('task_id')), None)
            require(task is not None and task['type'] == 'weld_scan', 'unknown_review_task')
            audit = self._audit(p)
            segment = next((s for s in self.state['execution_plan']['segments'] if s.get('task_id') == task['task_id']), None)
            require(segment is not None, 'task_has_no_current_plan_segment')
            audit.update(task_id=task['task_id'], weld_id=task['weld_id'], segment_id=segment['segment_id'],
                         plan_id=self.state['execution_plan']['plan_id'])
            if action == 'mission.bind_target':
                require(p.get('source_kind') == 'manual' and contract.label(p.get('operator_id')) and
                        p.get('weld_id') == task['weld_id'] and contract.label(p.get('selection_id')), 'manual_binding_incomplete')
                if p.get('geometry_ref') is not None:
                    audit['geometry_ref'] = self._evidence_ref(p['geometry_ref'])
                self.state['target_binding'] = dict(audit, source_kind='manual', operator_id=p['operator_id'],
                    selection_id=p['selection_id'], automatic_identity_association=False,
                    pose_alignment_confirmed=False, acquisition_quality_confirmed=False)
                return
            require(p.get('source_kind') in ('manual', 'test_injection', 'historical_replay'), 'review_source_required')
            require(p.get('kind') in ('pending_scan', 'rescan_required'), 'review_cannot_approve_quality')
            iv = p.get('interval_m');lo, hi = task['scan_interval_m']
            require(contract.numbers(iv, 2) and lo <= iv[0] < iv[1] <= hi, 'progress_interval_outside_scan')
            require(contract.label(p.get('event_id')), 'event_identity_required')
            audit.update(kind=p['kind'], interval_m=iv, source_kind=p['source_kind'], event_id=p['event_id'])
            pending = self.state['ledger'].setdefault('pending_reviews', [])
            existing = self.state['ledger']['events'] + pending
            for old in existing:
                if old['event_id'] == audit['event_id']:
                    candidate = dict(audit, observed_monotonic_s=old.get('observed_monotonic_s'))
                    require(candidate == old, 'event_id_payload_conflict')
                    return
            if p['kind'] == 'pending_scan':
                require(len(pending) < 10000, 'pending_event_limit')
                pending.append(audit)
            else:
                self.state['ledger'] = contract.append_event(self.state['ledger'], audit)
                contract.progress(self.state['bundle']['map'], self.state['bundle']['config'], self.state['ledger'])
                self._invalidate('paused', 'review_requires_rescan')
            return
        if action == 'mission.tracking':
            require(self.policy['mode'] == 'shadow' and status not in ('cancelled', 'completed', 'stopped'), 'passive_shadow_only')
            require(p.get('source_kind', 'unspecified_offline') in ('historical_replay', 'test_injection', 'unspecified_offline'),
                    'live_transport_not_connected')
            result = p['result']
            source = result.get('source', {})
            require(isinstance(source, dict) and source.get('source', {}).get('session'), 'tracking_source_identity_missing')
            stamp = int(source['image_stamp_ns'])
            require(stamp > 0, 'invalid_tracking_source_stamp')
            previous = self.state.get('tracking_shadow')
            session = source['source']['session']
            require(not previous or previous['session_id'] != session or stamp > previous['source_stamp_ns'], 'duplicate_or_old_tracking_frame')
            measured = result.get('valid_2d') is True and result.get('predicted_only') is False
            self.state['tracking_shadow'] = dict(session_id=session, source_stamp_ns=stamp,
                received_monotonic_s=self.clock(), line_measured=measured, visual_state=result.get('state'),
                metric_valid=result.get('metric_valid') is True, target_identity_confirmed=False,
                surface_pose_available=False, source_kind=p.get('source_kind', 'unspecified_offline'), attempt_id=self.state['attempt_id'],
                generation=self.state['generation'], scope='saved_visual_input_only_not_spatiotemporal_fusion')
            if status in ('scanning', 'verify_segment') and not measured:
                self._invalidate('paused', 'line_lost_or_predicted')
            return
        require(status in ACTIVE, "mission_not_accepting_callbacks")
        require(self.wall() < self.state['admission']['expires_at'], 'plan_expired')
        if action == "mission.observe":
            o = copy.deepcopy(p["observation"])
            expected = "mock" if self.policy["mode"] == "mock" else "shadow"
            require(o.get("origin") == expected, "observation_origin_mismatch")
            require(type(o.get("sequence")) is int and o["sequence"] > self.sequence, "out_of_order_observation")
            require(type(o.get("source_stamp_ns")) is int and o["source_stamp_ns"] > 0 and
                    contract.label(o.get("session_id")), "source_identity_missing")
            self.latest, self.received, self.sequence = o, self.clock(), o["sequence"]
            issue = self._fresh(scan=status in ("scanning", "verify_segment"))
            if issue:
                self._invalidate("paused", issue)
            elif status == "waiting_ready":
                self._at_node(self.state["execution_plan"]["start_node"])
                self.state["confirmed_node"] = self.state["execution_plan"]["start_node"]
                self._advance()
            return
        issue = self._fresh(scan=status in ("scanning", "verify_segment"))
        require(issue is None, issue)
        seg = self._segment()
        if action == "mission.confirm_transfer":
            require(status in ("manual_transfer", "returning_exit"), "not_in_transfer")
            require(p.get("node") == seg["to_node"] and p.get("human_confirmed") is True and
                    p.get("cable_clear") is True and self.latest.get("probe_clear") is True, "transfer_confirmation_incomplete")
            self._at_node(seg["to_node"])
            self.state["confirmed_node"] = seg["to_node"]
            self.state["segment_index"] += 1
            self._advance()
        elif action == "mission.confirm_target":
            require(status == "confirm_target", "not_waiting_for_target")
            self._at_node(seg["from_node"])
            require(self.latest.get("weld_id") == self._task(seg)["weld_id"] and
                    self.latest.get("line_valid") is True and self.latest.get("predicted_only") is False and
                    contract.label(self.latest.get("selection_id")) and p.get("selection_id") == self.latest["selection_id"] and
                    p.get("human_confirmed") is True, "expected_weld_not_confirmed")
            require(self.latest.get("probe_contact_confirmed") is True and self.latest.get("quality_valid") is True,
                    "probe_or_quality_not_ready")
            self._intent("tracking_enable", "mock_expected_target_and_quality_confirmed")
            self._transition("scanning")
        elif action == "mission.quality":
            require(self.policy["mode"] == "mock" and status == "scanning", "quality_not_connected")
            event = copy.deepcopy(p["event"])
            require(event.get("task_id") == seg["task_id"] and event.get("kind") in ("valid_scan", "rescan_required"), "wrong_scan_event")
            event.update(attempt_id=self.state["attempt_id"], segment_id=seg["segment_id"], region_id=self.state["execution_plan"]["region_id"],
                         weld_id=self._task(seg)["weld_id"], observed_monotonic_s=self.clock())
            # Duplicate event IDs must preserve original stamped provenance.
            for old in self.state["ledger"]["events"]:
                if old["event_id"] == event.get("event_id"):
                    for key in ("attempt_id", "observed_monotonic_s"):
                        event[key] = old[key]
            for ref in event.get("record_refs", []):
                path = (self.run_dir/"records"/ref["source_ref"]).resolve()
                require(path.is_relative_to((self.run_dir/"records").resolve()) and path.is_file(), "raw_record_path_invalid")
                require(file_sha(path) == ref["sha256"] and ref["session_id"] == self.latest["session_id"], "raw_record_hash_or_session_mismatch")
            ledger = contract.append_event(self.state["ledger"], event)
            contract.progress(self.state["bundle"]["map"], self.state["bundle"]["config"], ledger)
            self.state["ledger"] = ledger
            if event["kind"] == "rescan_required": self._invalidate("paused", "quality_requires_rescan")
        elif action == "mission.finish_segment":
            require(status in ("scanning", "verify_segment"), "not_scanning")
            self._intent("stop_inhibit", "verify_scan_completion")
            self._transition("verify_segment")
            progress, _ = contract.progress(self.state["bundle"]["map"], self.state["bundle"]["config"], self.state["ledger"])
            if progress[seg["task_id"]]["remaining_intervals_m"]:
                self._invalidate('paused', 'scan_quality_intervals_incomplete'); return
            self._at_node(seg["to_node"])
            self.state["confirmed_node"] = seg["to_node"]
            self.state["segment_index"] += 1
            self._advance()

    def tick(self):
        with self.lock:
            if 'region_sequence' in self.state and not self.closed:
                if self.state['status'] in ACTIVE | {'waiting_region_transfer'} and self.wall() >= self.state['admission']['expires_at']:
                    self._invalidate('paused', 'plan_expired'); self._save()
                # Synthetic steps each require fresh, attempt-bound evidence;
                # they never consume the ordinary real-shadow readiness path.
                return
            if self.closed or self.state["status"] not in ACTIVE: return
            if self.wall() >= self.state["admission"]["expires_at"]:
                self._invalidate("paused", "plan_expired"); self._save(); return
            if self.state["status"] == "waiting_ready" and self.latest is None: return
            issue = self._fresh(scan=self.state["status"] in ("scanning", "verify_segment"))
            if issue:
                self._invalidate("paused", issue); self._save()

    def close(self):
        with self.lock:
            if self.closed: return
            if self.state["status"] not in ("completed", "cancelled", "idle", "stopped", "shadow_completed",
                                            "waiting_region_transfer", "region_blocked"):
                self._invalidate("paused", "executor_shutdown")
            else: self._intent("stop_inhibit", "executor_shutdown")
            self._save(); self.closed = True; self.owner_file.close()
