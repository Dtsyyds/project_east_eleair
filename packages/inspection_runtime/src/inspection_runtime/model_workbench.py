"""Optional dataset/model operations. No ROS publishers or device transports."""
from __future__ import annotations
import base64
import copy
from datetime import datetime
import hashlib
import fcntl
import json
import os
from pathlib import Path
import re
import random
import signal
import subprocess
import threading
import uuid

import yaml
from .paths import project_root, config_path, runtime_root
from .vision import write_json

ACTIONS = tuple('model.' + x for x in ('list', 'sample', 'label', 'train', 'cancel', 'activate', 'rollback'))


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''): h.update(block)
    return h.hexdigest()


def identifier(value, error='invalid_identifier'):
    if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,96}', value):
        raise ValueError(error)
    return value


def assign_random_splits(samples, seed):
    hashes = sorted({record['sha256'] for record in samples})
    if len(hashes) < 3:
        raise ValueError('three_distinct_samples_required')
    random.Random(seed).shuffle(hashes)
    held_out = max(1, round(len(hashes) * 0.15))
    assignments = dict.fromkeys(hashes, 'train')
    assignments.update(dict.fromkeys(hashes[:held_out], 'test'))
    assignments.update(dict.fromkeys(hashes[held_out:2 * held_out], 'val'))
    for record in samples:
        record['split'] = assignments[record['sha256']]


def job_name(directory):
    request_path = directory / 'request.json'
    request = json.loads(request_path.read_text()) if request_path.exists() else {}
    if request.get('display_name'):
        return request['display_name']
    timestamp = (request_path if request_path.exists() else directory).stat().st_mtime
    date = datetime.fromtimestamp(timestamp).strftime('%Y-%m-%d %H:%M:%S')
    return f"D405 焊缝 · {request.get('source_dataset', '历史训练')} · {date}"


def contained(root, path):
    root = Path(root).resolve(); path = (root / path).resolve()
    if not path.is_relative_to(root): raise ValueError('path_outside_managed_root')
    return path


def settings(config):
    return config.get('model_workbench', {})


def work_root(config):
    return Path(settings(config).get('root', runtime_root() / 'model_workbench')).resolve()


def selected_config(config, default):
    """Opt-in selection; old configs and capture-only commands keep their behavior."""
    if not settings(config).get('enabled', False): return Path(default)
    root = work_root(config)
    pointer = root / 'active.json'
    if not pointer.exists(): return Path(default)
    active = json.loads(pointer.read_text())
    if digest(default) != active['base_sha256']: raise ValueError('base_config_changed_revalidate_model')
    cfg = contained(root, active['config'])
    if digest(cfg) != active['config_sha256']: raise ValueError('active_config_hash_mismatch')
    return cfg


class ModelWorkbench:
    def __init__(self, config):
        self.config = config
        self.options = settings(config)
        self.root = work_root(config)
        self.datasets = Path(config['data_root']) / 'vision_experiments'
        self.base = Path(config_path(config.get('vision', {}).get('algorithm_config', 'd405/round1_a.yaml')))
        self.lock = threading.RLock()
        self.process = None
        self.log = None
        self.job = None
        self.root.mkdir(parents=True, exist_ok=True)
        self.owner = (self.root / 'owner.lock').open('a')
        try: fcntl.flock(self.owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self.owner.close()
            raise RuntimeError('model_workbench_already_owned')

    def snapshot(self):
        with self.lock:
            if self.process is not None and self.process.poll() is not None:
                path = self.root / 'jobs' / self.job / 'status.json'
                state = json.loads(path.read_text()) if path.exists() else {}
                if state.get('status') not in ('completed', 'failed', 'cancelled'):
                    write_json(path, {'status': 'failed', 'error': 'worker_exited_without_result'})
                self.process = None
                if self.log: self.log.close(); self.log = None
            status = {'enabled': True, 'running': self.process is not None, 'job_id': self.job}
            if self.job:
                p = self.root / 'jobs' / self.job / 'status.json'
                if p.exists(): status['job'] = json.loads(p.read_text())
                p = self.root / 'jobs' / self.job / 'model' / 'progress.json'
                if p.exists():
                    try: status['progress'] = json.loads(p.read_text())[-1]
                    except (ValueError, IndexError): pass
            active = self.root / 'active.json'
            status['active'] = json.loads(active.read_text()) if active.exists() else None
            return status

    def source(self, dataset):
        path = contained(self.datasets, identifier(dataset, 'invalid_dataset_id'))
        from d405_seam_tracking.dataset import load_index
        root, index = load_index(path / 'index.json')
        manifest = json.loads((path / 'samples/result_manifest.json').read_text())
        if manifest.get('complete') is not True: raise ValueError('stop_capture_and_seal_first')
        if not 0 < len(index['samples']) <= 300: raise ValueError('dataset_size_out_of_range')
        return root, index

    def labels(self, dataset):
        path = self.root / 'labels' / identifier(dataset, 'invalid_dataset_id') / 'current.json'
        return json.loads(path.read_text()) if path.exists() else {'revision': None, 'samples': {}}

    def listing(self):
        datasets = []
        for p in sorted(self.datasets.glob('VISION-*/index.json'), reverse=True)[:100]:
            try:
                _, index = self.source(p.parent.name)
                labels = self.labels(p.parent.name)
                datasets.append({'id': p.parent.name, 'count': len(index['samples']),
                                 'labelled': len(labels['samples']), 'synthetic': index.get('synthetic', False)})
            except (ValueError, OSError, KeyError): continue
        jobs = []
        for p in sorted((self.root / 'jobs').glob('*/status.json'), key=lambda p: p.stat().st_mtime, reverse=True)[:30]:
            state = json.loads(p.read_text())
            if state.get('status') in ('queued', 'running') and p.parent.name != self.job:
                state = dict(state, status='interrupted', error='owner_process_not_running; create_new_job')
            jobs.append(dict(state, id=p.parent.name, display_name=job_name(p.parent)))
        return {'datasets': datasets, 'jobs': jobs, 'supports_quality_override': True}

    def sample(self, p):
        import cv2
        from d405_seam_tracking.dataset import read_sample
        root, index = self.source(p['dataset'])
        number = p['number']
        if type(number) is not int or not 0 <= number < len(index['samples']): raise ValueError('invalid_sample_number')
        record = index['samples'][number]; frame = read_sample(root, record)
        image = frame.image
        if image.ndim == 3: image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        ok, png = cv2.imencode('.png', image)
        if not ok or png.nbytes > 2_000_000: raise ValueError('image_export_limit')
        encoded = base64.b64encode(png).decode()
        parts = (len(encoded) + 399999) // 400000
        part = p.get('part', 0)
        if type(part) is not int or not 0 <= part < parts: raise ValueError('invalid_image_part')
        source_hash = digest(root / 'index.json')
        if part and (p.get('raw_sha256') != record['sha256'] or p.get('source_sha256') != source_hash):
            raise ValueError('image_changed_during_transfer')
        labels = self.labels(p['dataset'])
        return {'dataset': p['dataset'], 'number': number, 'count': len(index['samples']),
                'source_sha256': digest(root / 'index.json'), 'raw_sha256': record['sha256'],
                'group': labels.get('group') or next((entry['group'] for entry in labels['samples'].values() if entry.get('group')), ''),
                'revision': labels['revision'], 'label': labels['samples'].get(str(number)),
                'image_chunk': encoded[part*400000:(part+1)*400000], 'part': part, 'image_parts': parts,
                'width': image.shape[1], 'height': image.shape[0]}

    def label(self, p):
        from d405_seam_tracking.dataset import read_sample
        from tools.vision.prepare_d405_review import validate_label
        root, index = self.source(p['dataset']); number = p['number']
        if type(number) is not int or not 0 <= number < len(index['samples']): raise ValueError('invalid_sample_number')
        if digest(root / 'index.json') != p['source_sha256']: raise ValueError('dataset_changed')
        rec = index['samples'][number]
        if rec['sha256'] != p['raw_sha256']: raise ValueError('sample_changed')
        label = p['annotation']
        if len(json.dumps(label)) > 100_000: raise ValueError('annotation_too_large')
        validate_label(label, read_sample(root, rec))
        group = p.get('group')
        group = group.strip() if isinstance(group, str) else ''
        if not group or len(group) > 96 or not group.isprintable():
            raise ValueError('invalid_scene_group')
        if p.get('split', 'unassigned') not in ('train', 'val', 'test', 'unassigned'): raise ValueError('invalid_split')
        with self.lock:
            labels = self.labels(p['dataset'])
            if labels['revision'] != p.get('revision'): raise ValueError('labels_changed_reload_sample')
            if 'split' not in p:
                labels['group'] = group
            labels['samples'][str(number)] = {'annotation': label, 'group': group, 'split': p.get('split', 'unassigned')}
            labels['source_sha256'] = p['source_sha256']
            labels['revision'] = uuid.uuid4().hex
            folder = self.root / 'labels' / p['dataset']; folder.mkdir(parents=True, exist_ok=True)
            write_json(folder / (labels['revision'] + '.json'), labels)
            write_json(folder / 'current.json', labels)
        return {'revision': labels['revision'], 'saved': True, 'labelled': len(labels['samples'])}

    def train(self, p):
        import shutil
        from d405_seam_tracking.dataset import read_sample, safe_path
        from d405_seam_tracking.learning import training_split_status
        from tools.vision.prepare_d405_review import validate_label
        if self.snapshot()['running']: raise ValueError('training_already_running')
        root, index = self.source(p['dataset']); labels = self.labels(p['dataset'])
        if labels.get('source_sha256') != digest(root / 'index.json'): raise ValueError('labels_stale_or_missing')
        if len(labels['samples']) != len(index['samples']): raise ValueError('annotate_all_samples_first')
        name = p.get('display_name', '')
        if not isinstance(name, str) or len(name.strip()) > 80 or (name.strip() and not name.strip().isprintable()):
            raise ValueError('invalid_model_name')
        epochs = p.get('epochs', 24)
        if type(epochs) is not int or not 1 <= epochs <= 100: raise ValueError('epochs_must_be_1_to_100')
        if index.get('synthetic'): raise ValueError('synthetic_training_not_allowed_from_console')
        split_group = p.get('split_group', 'capture_segment')
        if split_group not in ('sha256', 'capture_segment'):
            raise ValueError('unsupported_training_split_group')
        frozen = copy.deepcopy(index)
        for i, rec in enumerate(frozen['samples']):
            entry = labels['samples'][str(i)]
            rec.update(annotation=entry['annotation'], split=entry['split'], capture_segment=labels.get('group', entry['group']) if split_group == 'sha256' else entry['group'])
            validate_label(rec['annotation'], read_sample(root, rec))
        if split_group == 'sha256':
            assign_random_splits(frozen['samples'], labels['source_sha256'])
        training_split_status(frozen['samples'], split_group)
        raw_splits = {}
        for rec in frozen['samples']:
            if raw_splits.setdefault(rec['sha256'], rec['split']) != rec['split']:
                raise ValueError('same_raw_sample_leaks_across_splits')
        if {r['split'] for r in frozen['samples']} != {'train', 'val', 'test'}: raise ValueError('train_val_test_groups_required')
        python = project_root() / self.options['python']
        encoder = project_root() / self.options['encoder']
        if not python.is_file() or digest(encoder) != self.options['encoder_sha256']: raise ValueError('training_dependencies_missing_or_changed')
        base = selected_config(self.config, self.base)
        cfg = yaml.safe_load(base.read_text()); weights = project_root() / cfg['checkpoint']
        if digest(weights) != cfg['checkpoint_sha256']: raise ValueError('baseline_weight_mismatch')
        job = uuid.uuid4().hex; out = self.root / 'jobs' / job
        out.mkdir(parents=True); (out / 'dataset').mkdir()
        for i, rec in enumerate(frozen['samples']):
            target = out / 'dataset' / f'{i:04d}.npz'
            shutil.copyfile(safe_path(root, rec['sample']), target)
            if digest(target) != rec['sha256']: raise ValueError('snapshot_copy_mismatch')
            rec['sample'] = target.name
        write_json(out / 'dataset/index.json', frozen)
        shutil.copyfile(encoder, out / 'encoder.safetensors')
        shutil.copyfile(weights, out / 'baseline.pt')
        cfg.update(checkpoint=str(out / 'baseline.pt'))
        (out / 'baseline.yaml').write_text(yaml.safe_dump(cfg))
        write_json(out / 'request.json', {'schema': 'model_training_v1', 'epochs': epochs,
                   'display_name': name.strip(), 'split_group': split_group, 'source_dataset': p['dataset'], 'source_sha256': digest(root / 'index.json'),
                   'labels_revision': labels['revision'], 'base_sha256': digest(self.base),
                   'runtime_mode': self.config.get('vision', {}).get('runtime_mode', 'a'),
                   'dataset_sha256': digest(out / 'dataset/index.json'), 'encoder_sha256': digest(out / 'encoder.safetensors')})
        write_json(out / 'status.json', {'status': 'queued'})
        self.log = (out / 'worker.log').open('wb'); self.job = job
        env = dict(os.environ, HF_HUB_OFFLINE='1', CUDA_VISIBLE_DEVICES='', OMP_NUM_THREADS='2')
        try:
            self.process = subprocess.Popen([str(python), '-m', 'inspection_runtime.model_training', str(out), str(os.getpid())],
                                            cwd=project_root(), env=env, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        except Exception as error:
            self.log.close(); self.log = None
            write_json(out / 'status.json', {'status': 'failed', 'error': str(error)}); raise
        return {'job_id': job, 'display_name': job_name(out)}

    def cancel(self, p):
        with self.lock:
            if p.get('job_id') != self.job: raise ValueError('job_id_mismatch')
            process = self.process
            if process and process.poll() is None:
                try: os.killpg(process.pid, signal.SIGTERM)
                except ProcessLookupError: pass
                try: process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=5)
                write_json(self.root / 'jobs' / self.job / 'status.json', {'status': 'cancelled'})
            self.snapshot()
        return {'cancelled': True}

    def configured_name(self):
        pointer = self.root / 'active.json'
        if not pointer.exists():
            return 'D405 焊缝 · 默认模型'
        active = json.loads(pointer.read_text())
        if active.get('display_name'):
            return active['display_name']
        if active.get('job_id'):
            directory = contained(self.root / 'jobs', identifier(active['job_id']))
            if directory.is_dir():
                return job_name(directory)
        return 'D405 焊缝 · 历史配置'

    def activate(self, p):
        """Select the verified artifact for the next explicit start."""
        if self.snapshot()['running']: raise ValueError('stop_training_first')
        job = identifier(p['job_id']); out = contained(self.root / 'jobs', job)
        status = json.loads((out / 'status.json').read_text())
        if status.get('status') != 'completed':
            raise ValueError('candidate_not_eligible')
        override = status.get('eligible') is False and p.get('confirm_quality_override') is True
        if status.get('eligible') is not True and not override:
            raise ValueError('candidate_not_eligible')
        report = json.loads((out / 'verification.json').read_text())
        if digest(out / 'verification.json') != status['verification_sha256']: raise ValueError('verification_changed')
        if digest(self.base) != report['base_sha256']: raise ValueError('baseline_config_changed')
        if report.get('runtime_mode', 'a') != self.config.get('vision', {}).get('runtime_mode', 'a'): raise ValueError('runtime_mode_changed')
        candidate = out / 'candidate.yaml'
        if digest(candidate) != report['config_sha256'] or digest(out / 'model/checkpoint.pt') != report['model_sha256']:
            raise ValueError('candidate_changed')
        # The existing default is always retained as a verified fallback before selection.
        previous = self.root / 'active.json'
        current = selected_config(self.config, self.base)
        cfg = yaml.safe_load(current.read_text()); weight = project_root() / cfg['checkpoint']
        if digest(weight) != cfg['checkpoint_sha256']: raise ValueError('rollback_weight_missing_or_changed')
        baseline = yaml.safe_load((out / 'baseline.yaml').read_text())
        if cfg['checkpoint_sha256'] != baseline['checkpoint_sha256']: raise ValueError('active_model_changed_retrain_or_revalidate')
        if p.get('expected_active_sha256') != cfg['checkpoint_sha256']: raise ValueError('active_model_changed_refresh')
        import shutil
        revision = self.root / 'activations' / uuid.uuid4().hex; revision.mkdir(parents=True)
        shutil.copyfile(weight, revision / 'previous.pt')
        cfg['checkpoint'] = str(revision / 'previous.pt')
        (revision / 'previous.yaml').write_text(yaml.safe_dump(cfg))
        old = {'config': str((revision / 'previous.yaml').relative_to(self.root)),
               'config_sha256': digest(revision / 'previous.yaml'), 'base_sha256': digest(self.base),
               'model_sha256': cfg['checkpoint_sha256'], 'display_name': self.configured_name()}
        active = {'job_id': job, 'display_name': job_name(out), 'config': str(candidate.relative_to(self.root)), 'config_sha256': digest(candidate),
                  'base_sha256': digest(self.base), 'model_sha256': report['model_sha256'], 'previous': old}
        if override:
            active.update(quality_override=True, blocking_reasons=report['blocking_reasons'])
        write_json(revision / 'selection.json', active)
        write_json(previous, active)
        return {'configured_for_next_start': True, 'model_sha256': active['model_sha256']}

    def rollback(self, p):
        pointer = self.root / 'active.json'; current = json.loads(pointer.read_text())
        if p.get('expected_active_sha256') != current['model_sha256']: raise ValueError('active_model_changed_refresh')
        old = current.get('previous')
        if not old: raise ValueError('no_previous_selection')
        cfg_path = contained(self.root, old['config'])
        if digest(cfg_path) != old['config_sha256'] or digest(self.base) != old['base_sha256']: raise ValueError('rollback_config_changed')
        cfg = yaml.safe_load(cfg_path.read_text())
        if digest(cfg['checkpoint']) != cfg['checkpoint_sha256']: raise ValueError('rollback_weight_changed')
        write_json(pointer, old)
        return {'configured_for_next_start': True, 'model_sha256': old['model_sha256']}

    def execute(self, action, parameters):
        with self.lock:
            if action == 'model.list':
                cfg = yaml.safe_load(selected_config(self.config, self.base).read_text())
                return dict(self.listing(), configured_model_name=self.configured_name(), configured_model_sha256=cfg.get('checkpoint_sha256'))
            return getattr(self, action.split('.')[1])(parameters)

    def close(self):
        if self.job: self.cancel({'job_id': self.job})
        self.owner.close()
