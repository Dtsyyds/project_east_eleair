"""Local synthetic sequence binding and ordinary single-region isolation."""
import copy
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'tools/mission'))
from execute import prepare, contract
from multiregion_check import fixture
from inspection_runtime.mission_execution import MissionExecutor
from inspection_runtime.mission_regions import validate
from test_mission_execution import Harness


@pytest.fixture
def region_inputs(tmp_path):
    return fixture(tmp_path/'inputs')


@pytest.mark.parametrize('mutation,error', [
    ('id', 'plan_content_or_id_mismatch'),
    ('version', 'region_map_config_or_progress_mismatch'),
    ('duplicate', 'duplicate_region'),
    ('schema', 'B_preview_schema_required'),
    ('real', 'server_export_contract_required'),
])
def test_local_sequence_rejects_tampered_or_nonfixture_inputs(region_inputs, mutation, error):
    bundles = [contract.load(p) for p in region_inputs]
    if mutation == 'id': bundles[1]['plan']['plan_id'] = 'wrong'
    elif mutation == 'version': bundles[1]['map']['map_version'] = 'wrong'
    elif mutation == 'duplicate': bundles[1] = copy.deepcopy(bundles[0])
    elif mutation == 'schema': bundles[1]['schema_version'] = 'unrecognized_server_export'
    elif mutation == 'real': bundles[0]['map']['origin'] = 'real_recording'
    with pytest.raises(ValueError, match=error): validate(bundles)


def test_sequence_order_has_distinct_local_binding(region_inputs):
    bundles = [contract.load(p) for p in region_inputs]
    assert validate(bundles) != validate(list(reversed(bundles)))


def test_reimport_is_idempotent_and_changed_files_do_not_reset_ledger(region_inputs, tmp_path):
    run = tmp_path/'run'
    prepare(run, region_inputs[0], 'shadow', 3600, region_inputs[1:])
    e = MissionExecutor(run, contract.load(run/'policy.json'))
    def request(action, ident):
        return e.handle(dict(action='mission.'+action, request_id=ident, client_id='test', parameters={}))
    try:
        request('load','first');request('start','start')
        before = copy.deepcopy(e.state)
        request('load','again')
        assert e.state['ledger'] == before['ledger']
        assert e.state['generation'] == before['generation']
        bundles = contract.load(run/'region_previews.json');bundles.reverse()
        (run/'region_previews.json').write_text(__import__('json').dumps(bundles))
        with pytest.raises(ValueError, match='reimport_content_changed'): request('load','changed')
        assert e.state['ledger'] == before['ledger']
        assert e.state['execution_plan']['region_id'] == 'R-SYN-A'
    finally:
        e.close()


def test_ordinary_shadow_does_not_allow_synthetic_steps(tmp_path):
    h = Harness(tmp_path, 'shadow')
    try:
        h.command('load');h.command('start')
        with pytest.raises(ValueError, match='synthetic_sequence_not_enabled'):
            h.command('shadow_step')
        h.observe('entry')
        assert h.e.state['reason'] == 'calibration_unverified'
        assert not h.e.state['ledger']['events']
    finally:
        h.e.close()


def test_default_config_and_production_adapter_stay_disabled():
    assert contract.load(ROOT/'config/mission/execution_offline.json')['enabled'] is False
    source = (ROOT/'ros2_ws/src/functions/communication/inspection_operations/inspection_operations/operations_node.py').read_text()
    assert 'MissionExecutor(' not in source
