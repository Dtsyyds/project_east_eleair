"""Isolated lifecycle fixtures: no camera, ROS or actuator processes."""
import copy
import json
from pathlib import Path
import pytest
import yaml

from inspection_runtime.model_workbench import ModelWorkbench, digest, selected_config
from inspection_runtime.model_training import eligible
from d405_seam_tracking.cli import synthetic_frame
from d405_seam_tracking.dataset import save_sample
from test_operations import controller, request, wait_result


@pytest.fixture
def workbench(tmp_path):
    cfg = tmp_path / 'stable.yaml'; weight = tmp_path / 'original.pt'; weight.write_bytes(b'fixture-old')
    cfg.write_text(yaml.safe_dump({'algorithm': 'round1_a', 'checkpoint': str(weight), 'checkpoint_sha256': digest(weight), 'probability_threshold': .55}))
    config = {'data_root': str(tmp_path), 'vision': {'algorithm_config': str(cfg)},
              'model_workbench': {'enabled': True, 'root': str(tmp_path / 'managed')}}
    w = ModelWorkbench(config)
    root = tmp_path / 'vision_experiments/VISION-fixture'; root.mkdir(parents=True)
    frame = synthetic_frame(); rec = save_sample(root, frame, 'frame', 'synthetic_fixture', annotation=None)
    (root / 'index.json').write_text(json.dumps({'schema': 'd405_dataset_v1', 'synthetic': True, 'samples': [rec]}))
    (root / 'samples').mkdir(); (root / 'samples/result_manifest.json').write_text('{"complete":true}')
    yield w
    w.close()


def label_request(w):
    s = w.sample({'dataset': 'VISION-fixture', 'number': 0})
    return {k: s[k] for k in ('dataset','number','source_sha256','raw_sha256','revision')} | {
        'group': 'physical-A', 'split': 'train', 'annotation': {'origin': 'human', 'status': 'approved', 'author': 'fixture',
        'no_seam': False, 'left_xy': [[60,y] for y in range(10,70,10)], 'right_xy': [[80,y] for y in range(10,70,10)]}}


def test_raw_preserved_versioned_labels_and_concurrent_edit(workbench):
    w = workbench; source = w.datasets / 'VISION-fixture/index.json'; before = source.read_bytes()
    p = label_request(w); result = w.label(p)
    assert source.read_bytes() == before
    assert w.sample({'dataset': 'VISION-fixture', 'number': 0})['label']['group'] == 'physical-A'
    with pytest.raises(ValueError, match='labels_changed'): w.label(p)
    assert (w.root/'labels/VISION-fixture'/ (result['revision']+'.json')).is_file()
    with pytest.raises(ValueError, match='synthetic_training'): w.train({'dataset':'VISION-fixture'})


@pytest.mark.parametrize('name', ['../escape','/tmp','a/b','..',''])
def test_dataset_traversal(workbench, name):
    with pytest.raises(ValueError): workbench.source(name)


def test_symlink_and_unsealed_rejected(workbench, tmp_path):
    w=workbench;(w.datasets/'VISION-link').symlink_to(tmp_path)
    with pytest.raises(ValueError,match='outside'):w.source('VISION-link')
    (w.datasets/'VISION-fixture/samples/result_manifest.json').write_text('{"complete":false}')
    with pytest.raises(ValueError,match='seal'):w.source('VISION-fixture')


def test_invalid_annotation_and_stale_raw(workbench):
    p=label_request(workbench);p['annotation']['left_xy'][1][0]=90
    with pytest.raises(ValueError,match='crossing'):workbench.label(p)
    p=label_request(workbench);p['raw_sha256']='wrong'
    with pytest.raises(ValueError,match='sample_changed'):workbench.label(p)


def make_candidate(w):
    out=w.root/'jobs/candidate';(out/'model').mkdir(parents=True)
    (out/'model/checkpoint.pt').write_bytes(b'fixture-new')
    cfg=yaml.safe_load(w.base.read_text());(out/'baseline.yaml').write_text(yaml.safe_dump(cfg))
    cfg.update(checkpoint=str(out/'model/checkpoint.pt'),checkpoint_sha256=digest(out/'model/checkpoint.pt'))
    (out/'candidate.yaml').write_text(yaml.safe_dump(cfg))
    report={'base_sha256':digest(w.base),'config_sha256':digest(out/'candidate.yaml'),'model_sha256':digest(out/'model/checkpoint.pt')}
    (out/'verification.json').write_text(json.dumps(report))
    (out/'status.json').write_text(json.dumps({'status':'completed','eligible':True,'verification_sha256':digest(out/'verification.json')}))
    return out


def test_selection_and_verified_rollback_preserve_stable_config(workbench):
    w=workbench;make_candidate(w);before=w.base.read_bytes();old=yaml.safe_load(before)['checkpoint_sha256']
    w.activate({'job_id':'candidate','expected_active_sha256':old})
    assert yaml.safe_load(selected_config(w.config,w.base).read_text())['checkpoint_sha256'] != old
    assert selected_config({},w.base)==w.base  # feature off ignores all selection files
    active=w.snapshot()['active'];previous=w.root/active['previous']['config']
    assert Path(yaml.safe_load(previous.read_text())['checkpoint']).is_file()
    w.rollback({'expected_active_sha256':active['model_sha256']})
    assert yaml.safe_load(selected_config(w.config,w.base).read_text())['checkpoint_sha256']==old
    assert w.base.read_bytes()==before


def test_quality_override_requires_confirmation_and_preserves_names(workbench):
    w = workbench
    out = make_candidate(w)
    (out / 'request.json').write_text(json.dumps({'display_name': '薄板直缝 第2版'}))
    reasons = ['covered_fraction_regressed_or_missing']
    report = json.loads((out / 'verification.json').read_text())
    (out / 'verification.json').write_text(json.dumps(dict(report, blocking_reasons=reasons)))
    status = dict(status='completed', eligible=False, blocking_reasons=reasons,
                  verification_sha256=digest(out / 'verification.json'))
    (out / 'status.json').write_text(json.dumps(status))
    listing = w.execute('model.list', {})
    assert listing['jobs'][0]['display_name'] == '薄板直缝 第2版'
    selection = dict(job_id='candidate', expected_active_sha256=listing['configured_model_sha256'])
    with pytest.raises(ValueError, match='not_eligible'):
        w.activate(selection)
    w.activate(dict(selection, confirm_quality_override=True))
    active = w.snapshot()['active']
    assert active['quality_override'] and active['blocking_reasons'] == reasons
    assert w.execute('model.list', {})['configured_model_name'] == '薄板直缝 第2版'
    w.rollback({'expected_active_sha256': active['model_sha256']})
    assert w.execute('model.list', {})['configured_model_name'] == listing['configured_model_name']


def test_tampered_candidate_and_baseline_rejected(workbench):
    w=workbench;out=make_candidate(w);(out/'model/checkpoint.pt').write_bytes(b'tampered')
    with pytest.raises(ValueError,match='candidate_changed'): w.activate({'job_id':'candidate'})
    assert not (w.root/'active.json').exists()


def test_failed_training_is_not_deployable(workbench):
    w=workbench;out=make_candidate(w);(out/'status.json').write_text('{"status":"failed"}')
    with pytest.raises(ValueError,match='not_eligible'):w.activate({'job_id':'candidate'})


def test_missing_and_regressed_metrics_block():
    s={'positive_frames':1,'negative_frames':1,'covered_fraction':.8,'center_row_recall':{'5':.7},
       'both_boundaries_row_recall':{'5':.6},'errors_on_covered_rows':{'center':2.},'negative_false_positive_rate':0.}
    assert eligible(s,s)==[]
    worse=copy.deepcopy(s);worse['center_row_recall']['5']=.6
    assert eligible(worse,s)
    worse=copy.deepcopy(s);worse['negative_frames']=0;worse['negative_false_positive_rate']=None
    assert eligible(worse,s)


def test_old_operations_do_not_advertise_new_capabilities(controller):
    ops,events,_=controller
    assert not any(x.startswith('model.') for x in ops.snapshot()['capabilities']['operations'])
    ops.handle(request('model.list','disabled'))
    assert wait_result(events,'disabled')['status']=='failed'


def test_operations_interlock_and_request_dedup(controller, workbench):
    ops,events,_=controller;ops.models=workbench
    ops.task={'status':'recording'}
    ops.handle(request('model.activate','busy',job_id='candidate'))
    assert wait_result(events,'busy')['status']=='failed'
    ops.task={'status':'idle'}
    req=request('model.list','listing');ops.handle(req)
    assert wait_result(events,'listing')['model_result']['datasets'][0]['id']=='VISION-fixture'
    ops.handle(req)
    assert events[-1]['payload']['status']=='completed'


def test_single_owner_and_offline_host_cannot_dispatch_hardware(workbench, controller, tmp_path):
    with pytest.raises(RuntimeError, match='already_owned'): ModelWorkbench(workbench.config)
    from inspection_runtime.model_workbench_server import OfflineOperations
    config=copy.deepcopy(controller[0].config)
    config['model_workbench']={'enabled':True,'root':str(tmp_path/'offline-owner')}
    events=[];ops=OfflineOperations(config,events.append)
    try:
        assert set(ops.snapshot()['capabilities']['operations']) == set(__import__('inspection_runtime.model_workbench',fromlist=['ACTIONS']).ACTIONS)
        for action in ('collection.start','vision.start','vision.capture_start','replay.start','emat.measure','chassis.move','probe.move'):
            ops.handle(request(action))
        assert not events and ops.recorder is None and ops.task['status']=='idle'
    finally:ops.close()


def test_original_image_chunking_preserves_existing_wire_limit(workbench, monkeypatch):
    import numpy as np
    import base64
    import cv2
    png=np.arange(1_300_000,dtype=np.uint8)
    monkeypatch.setattr(cv2,'imencode',lambda *a:(True,png))
    p={'dataset':'VISION-fixture','number':0}
    first=workbench.sample(p);chunks=[first['image_chunk']]
    assert len(json.dumps(first)) < 500_000
    for part in range(1,first['image_parts']):
        result=workbench.sample(dict(p,part=part,raw_sha256=first['raw_sha256'],source_sha256=first['source_sha256']))
        assert len(json.dumps(result)) < 500_000
        chunks.append(result['image_chunk'])
    assert base64.b64decode(''.join(chunks))==png.tobytes()
    with pytest.raises(ValueError,match='image_changed'):
        workbench.sample(dict(p,part=1,raw_sha256='wrong',source_sha256=first['source_sha256']))


def test_random_training_snapshot_uses_existing_single_group_labels(workbench, monkeypatch):
    import sys
    from unittest.mock import Mock
    from inspection_runtime.model_workbench import assign_random_splits
    from d405_seam_tracking.learning import training_split_status

    w = workbench
    root, index = w.source('VISION-fixture')
    index['synthetic'] = False  # Exercise the production snapshot path with a stub worker.
    for i in range(1, 20):
        index['samples'].append(save_sample(root, synthetic_frame(sequence=i), str(i), 'same-session'))
    index['samples'].append(dict(index['samples'][0]))
    (root / 'index.json').write_text(json.dumps(index))
    label = label_request(w)
    for number, record in enumerate(index['samples']):
        result = w.label(dict(label, number=number, raw_sha256=record['sha256']))
        label['revision'] = result['revision']

    w.options.update(python=sys.executable, encoder=str(w.base), encoder_sha256=digest(w.base))
    worker = Mock()
    worker.poll.return_value = 0
    monkeypatch.setattr('subprocess.Popen', lambda *args, **kwargs: worker)
    job = w.train({'dataset': 'VISION-fixture', 'split_group': 'sha256'})
    out = w.root / 'jobs' / job['job_id']
    records = json.loads((out / 'dataset/index.json').read_text())['samples']
    request = json.loads((out / 'request.json').read_text())
    assert training_split_status(records, request['split_group'])['group_count'] == 20
    assert {row['capture_segment'] for row in records} == {'physical-A'}
    assert sorted([r['split'] for r in records[:-1]]) == sorted(['train'] * 14 + ['val'] * 3 + ['test'] * 3)
    assert records[0]['split'] == records[-1]['split']
    repeated = copy.deepcopy(index['samples'])
    assign_random_splits(repeated, request['source_sha256'])
    assert [r['split'] for r in repeated] == [r['split'] for r in records]
    with pytest.raises(ValueError, match='three_distinct_samples_required'):
        assign_random_splits(records[:2], request['source_sha256'])
