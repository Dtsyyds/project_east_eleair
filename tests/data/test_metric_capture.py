import json
from pathlib import Path
import pytest
import yaml
from inspection_runtime.data.metric_capture import ROOT,snapshot_capture,event,digest


def fixture(tmp_path):
    run=tmp_path/'WS-synthetic';run.mkdir()
    c=yaml.safe_load((ROOT/'config/collection/metric_capture.yaml').read_text())
    c['metric_capture'].update(origin='synthetic',benchmark_path=str(ROOT/'config/collection/metric_benchmark.template.json'))
    snapshot_capture(run,c);return run,c


def test_snapshot_preserves_unknowns_and_session(tmp_path):
    run,c=fixture(tmp_path);m=json.loads((run/'capture/manifest.json').read_text())
    assert m['session_id']==run.name and m['origin']=='synthetic'
    assert all(digest(run/f['file'])==f['sha256'] for f in m['files'])
    b=json.loads((run/'capture/benchmark.json').read_text());assert b['physical_reference'] is None and not b['verified']
    e=event(run,'stationary','test-operator','synthetic only')
    assert e['session_id']==run.name and not e['physical_state_confirmed']
    with pytest.raises(ValueError):event(run,'enable','test','no commands')
    with pytest.raises(ValueError):event(run,'target_binding','test','missing identity')


def test_old_defaults_and_explicit_profile():
    old=yaml.safe_load((ROOT/'config/communication/d405_experiment.yaml').read_text())
    assert 'metric_capture' not in old and 'record_qos_path' not in old
    c=yaml.safe_load((ROOT/'config/collection/metric_capture.yaml').read_text())
    assert not any(c['hardware'].values())
    assert all('command' not in t and 'cmd_vel' not in t for t in c['record_topics'])
    assert '/aft_mapped_in_map' in c['required_topics']
    qos=yaml.safe_load(Path(c['record_qos_path']).read_text())
    assert qos['/tf_static']['durability']=='transient_local'
    assert qos['/fast_livo2/tracking_valid']['durability']=='transient_local'
