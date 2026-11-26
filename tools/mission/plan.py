#!/usr/bin/env python3
"""Offline planning / immutable progress snapshots using the existing Operations core."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import shutil
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'system_websocket/src'
CONFIG = ROOT / 'system_websocket/config'
if not (SOURCE / 'mission.py').exists():
    SOURCE = ROOT / 'packages/inspection_runtime/src/inspection_runtime'
    CONFIG = ROOT / 'config/mission'
sys.path.insert(0, str(SOURCE))
from tank_mission import (append_event, digest, load, new_ledger, plan, progress, save_new,
                     validate_contract)


def file_sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def attach_s4(source, out):
    """Read-only reuse of actual S4 snapshots; never edit or relabel source images."""
    source = source.resolve()
    manifest = load(source / 'viewer/manifest.json')
    if manifest.get('scope') != 'real_recording_offline_experiment':
        raise ValueError('verified real S4 snapshot manifest required')
    view = out / 'viewer'
    view.mkdir()
    fingerprints = {}
    for name in ['manifest.json', 'index.html']:
        p = source / 'viewer' / name
        fingerprints[name] = file_sha(p)
        shutil.copy2(p, view / name)
    for i in range(len(manifest['frames'])):
        name = f'frames/{i:03d}.png'
        fingerprints[name] = file_sha(source / 'viewer' / name)
    (view / 'frames').symlink_to(source / 'viewer/frames', target_is_directory=True)
    if (source / 'viewer/demo.mp4').exists():
        (view / 'demo.mp4').symlink_to(source / 'viewer/demo.mp4')
    return dict(source_run=str(source), mode=manifest['scope'], source_sha256=fingerprints,
                reuse='read-only original frames; separate task view, no map registration')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=['plan', 'progress'])
    parser.add_argument('--map', type=Path, default=CONFIG/'mission_synthetic.json')
    parser.add_argument('--config', type=Path, default=CONFIG/'mission_planner.json')
    parser.add_argument('--enable', action='store_true', help='explicitly enable offline planning, never execution')
    parser.add_argument('--region', default='R-SYN-1')
    parser.add_argument('--tasks', nargs='+')
    parser.add_argument('--strategy', choices=['fixed', 'feasible'], default='feasible')
    parser.add_argument('--ledger', type=Path)
    parser.add_argument('--start-node', help='explicit current docking node on resume; caller confirmation required')
    parser.add_argument('--event', type=Path)
    parser.add_argument('--mission-id', default='synthetic-mission')
    parser.add_argument('--output', type=Path, help='new progress snapshot file')
    parser.add_argument('--run', type=Path)
    parser.add_argument('--s4-run', type=Path, help='attach existing S4 snapshots without changing them')
    a = parser.parse_args()
    m, c = load(a.map), copy.deepcopy(load(a.config))
    c['enabled'] = bool(a.enable)
    ledger = load(a.ledger) if a.ledger else None
    if a.command == 'progress':
        if not a.enable or not a.event or not a.output:
            parser.error('progress requires --enable --event --output; output must be new')
        validate_contract(m, c)
        ledger = append_event(ledger or new_ledger(m, c, a.mission_id), load(a.event))
        progress(m, c, ledger)
        save_new(a.output, ledger)
        print(a.output.resolve())
        return 0
    out = (a.run or ROOT/'.runtime/offline/tank_mission_runs'/time.strftime('plan-%Y%m%d-%H%M%S')).resolve()
    out.mkdir(parents=True, exist_ok=False)
    (out/'logs').mkdir()
    result = plan(m, c, a.region, a.tasks, a.strategy, ledger, a.start_node)
    bundle = dict(schema_version='tank_mission_preview_v1', map=m, config=c, progress=ledger, plan=result)
    save_new(out/'map.json', m)
    save_new(out/'config.json', c)
    save_new(out/'plan.json', result)
    save_new(out/'preview.json', bundle)
    if ledger is not None:
        save_new(out/'progress.json', ledger)
    metadata = dict(task='TANK-MISSION-B', run_id=out.name, planning_origin=m.get('origin'),
                    core_sha256=file_sha(SOURCE/'tank_mission.py'),
                    input_sha256={str(a.map.resolve()):file_sha(a.map),str(a.config.resolve()):file_sha(a.config)},
                    effective_config_sha256=digest(c), execution_authorized=False, physical_devices_started=False,
                    xy_viewer=attach_s4(a.s4_run, out) if a.s4_run else {'status':'not_attached'})
    save_new(out/'result.json', metadata)
    print(json.dumps(dict(run=str(out), status=result['status'], complete=result['complete'],
                          executable=False, plan_id=result.get('plan_id')),ensure_ascii=False))
    return 0 if result['complete'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
