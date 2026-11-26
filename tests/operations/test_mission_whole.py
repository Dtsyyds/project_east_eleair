"""Delivery binding rejects changed originals and inconsistent whole envelopes."""
import copy
import hashlib
import json
import shutil
from pathlib import Path

import pytest

from test_mission_regions import ROOT, prepare, contract, MissionExecutor
from inspection_runtime.mission_whole import load_export


@pytest.fixture
def delivery(tmp_path):
    source = ROOT/'.runtime/offline/tank-whole-inputs-20261117'
    dest = tmp_path/'delivery'
    shutil.copytree(source, dest)
    return dest


def test_exact_embedded_children_and_provenance(delivery):
    for scenario in ('open', 'closed'):
        path = delivery/scenario/'plan.json'
        export, bundles = load_export(path)
        assert export['provenance']['source_path'] == str(path)
        assert export['provenance']['sha256'] == hashlib.sha256(path.read_bytes()).hexdigest()
        assert export['plan']['region_plans'] == [b['plan'] for b in bundles]
        assert export['plan']['region_order'] == ['A', 'B']


@pytest.mark.parametrize('mutation,error', [
    ('id', 'whole_plan_id'), ('order', 'whole_region_order'),
    ('endpoint', 'whole_transfer_endpoint:to_entry_node'),
    ('embedded', 'whole_child_ref'), ('version', 'whole_map_version'),
])
def test_even_rechecksummed_inconsistent_envelopes_are_rejected(delivery, mutation, error):
    path = delivery/'open/plan.json'
    p = contract.load(path)
    if mutation == 'id': p['plan_id'] = 'twm-wrong'
    if mutation == 'order': p['region_order'].reverse()
    if mutation == 'endpoint': p['manual_transfers'][0]['to_entry_node'] = 'B-l-in'
    if mutation == 'embedded': p['region_plans'][1]['plan_id'] = 'tm-wrong'
    if mutation == 'version': p['map_version'] = 'wrong'
    preview = contract.load(path.with_name('preview.json'));preview['plan'] = p
    path.write_text(json.dumps(p));path.with_name('preview.json').write_text(json.dumps(preview))
    checksums = delivery/'SHA256SUMS'
    checksums.write_text('\n'.join(hashlib.sha256((delivery/name).read_bytes()).hexdigest()+'  '+name
        for _,name in (line.split('  ',1) for line in checksums.read_text().splitlines()))+'\n')
    with pytest.raises(ValueError, match=error): load_export(path)


def test_original_change_cannot_start_or_reset_loaded_run(delivery, tmp_path):
    run = tmp_path/'run';path = delivery/'open/plan.json'
    prepare(run, None, 'shadow', 3600, whole_plan=path)
    executor = MissionExecutor(run, contract.load(run/'policy.json'))
    def command(action):
        return executor.handle(dict(action='mission.'+action, request_id=action, client_id='test', parameters={}))
    try:
        command('load')
        before = copy.deepcopy(executor.state)
        path.write_text(path.read_text()+'\n')
        with pytest.raises(ValueError, match='delivery_sha256_mismatch:open/plan.json'): command('start')
        assert executor.state == before
    finally:
        executor.close()
