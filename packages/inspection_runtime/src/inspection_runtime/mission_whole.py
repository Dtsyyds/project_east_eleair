"""Read the delivered whole-plan originals; adapt only their preview envelope.

The whole ID is verified against the checksummed delivery manifest. The shipped
single-region core revalidates every embedded child; no replacement plan is used.
"""
import hashlib
import json
from pathlib import Path

from . import tank_mission as contract
from .mission_regions import require, validate


def load_export(source):
    source = Path(source).resolve()
    root = source.parent.parent
    files = {}
    checksums = {}
    for line in (root/'SHA256SUMS').read_text().splitlines():
        sha, name = line.split('  ', 1)
        require(name not in checksums, 'duplicate_delivery_checksum')
        checksums[name] = sha

    def read(path):
        path = Path(path)
        require(not path.is_symlink() and path.resolve().is_relative_to(root), 'delivery_path_escape')
        name = str(path.relative_to(root))
        raw = path.read_bytes()
        sha = hashlib.sha256(raw).hexdigest()
        require(checksums.get(name) == sha, 'delivery_sha256_mismatch:'+name)
        files[name] = dict(path=str(path), sha256=sha)
        return json.loads(raw)

    manifest = read(root/'delivery.json')
    require(manifest['schema_version'] == 'tank_whole_rdk_input_delivery_v1', 'delivery_schema')
    cases = [c for c in manifest['cases'].values() if root/c['plan_file'] == source]
    require(len(cases) == 1, 'whole_plan_not_in_delivery')
    case = cases[0]
    whole = read(source)  # Mandatory actual read of the requested plan.json.
    m, c = read(root/case['map_file']), read(root/case['config_file'])
    require(whole['schema_version'] == 'tank_whole_mission_plan_v1', 'whole_plan_schema')
    require(whole['origin'] == m['origin'] == 'synthetic_fixture', 'synthetic_shadow_only')
    require(whole['plan_id'] == case['plan_id'] and whole['plan_id'].startswith('twm-'), 'whole_plan_id')
    require(whole['map_version'] == case['map_version'] == m['map_version'] == c['map_version'], 'whole_map_version')
    for field, value in [('map_sha256', m), ('config_sha256', c), ('progress_sha256', None)]:
        require(whole[field] == contract.digest(value), 'whole_'+field)
    require(read(source.with_name('preview.json')) == dict(schema_version='tank_whole_mission_preview_v1',
            map=m, config=c, progress=None, plan=whole), 'whole_preview_binding')
    require(whole['executable'] is False and whole['execution_authorized'] is False and
            whole['inspection_complete'] is False, 'unexpected_whole_authorization')
    children = whole['region_plans']
    require(whole['region_order'] == [p['region_id'] for p in children], 'whole_region_order')
    require(len(children) == len(whole['region_plan_refs']) == len(case['region_plan_refs']), 'whole_region_refs')
    bundles = []
    for p, ref, mapping in zip(children, whole['region_plan_refs'], case['region_plan_refs']):
        require(ref == {k:p[k] for k in ('region_id', 'plan_id', 'map_version', 'map_sha256')}, 'whole_child_ref')
        require(mapping['region_id'] == p['region_id'] and mapping['plan_id'] == p['plan_id'], 'delivery_child_ref')
        path = root/mapping['file']
        require(read(path) == p, 'embedded_child_mismatch')
        bundle = read(path.with_name('preview.json'))
        require(bundle == dict(schema_version='tank_mission_preview_v1', map=m, config=c, progress=None, plan=p),
                'embedded_child_preview_mismatch')
        bundles.append(bundle)
    validate(bundles)
    transfers = whole['manual_transfers']
    require(len(transfers) == len(children)-1, 'whole_transfer_count')
    for transfer, a, b in zip(transfers, children, children[1:]):
        for field, value in dict(from_region=a['region_id'], to_region=b['region_id'],
                from_exit_node=a['exit_node'], to_entry_node=b['start_node'],
                from_pose_sz_yaw=m['nodes'][a['exit_node']]['pose_sz_yaw'],
                to_pose_sz_yaw=m['nodes'][b['start_node']]['pose_sz_yaw']).items():
            require(transfer[field] == value, 'whole_transfer_endpoint:'+field)
        require(transfer['confirmation_required'] is True and transfer['confirmation_state'] == 'pending' and
                transfer['execution_authorized'] is False and transfer['geometry_policy'] == 'endpoints_only_no_robot_path_no_distance'
                and not any(k in transfer for k in ('path', 'path_sz_yaw', 'primitives', 'distance_m')), 'whole_transfer_policy')
    coverage = whole['coverage']
    requested = sum(b-a for p in children for t in p['tasks'] for a,b in t['remaining_intervals_m'])
    planned = sum(b-a for p in children for s in p['segments'] if s['kind'] == 'detection' for a,b in s['required_intervals_m'])
    for key, expected in [('required_length_m', requested), ('planned_length_m', planned),
                          ('blocked_length_m', requested-planned), ('valid_length_m', 0.0)]:
        require(abs(coverage[key]-expected) < 1e-7, 'whole_coverage:'+key)
    for item in manifest['copies']:
        if item['file'] in files:
            require(item['sha256'] == files[item['file']]['sha256'], 'delivery_original_bytes:'+item['file'])
    provenance = dict(source_path=str(source), sha256=files[str(source.relative_to(root))]['sha256'],
                      whole_plan_id=whole['plan_id'], files=list(files.values()),
                      id_verification='checksummed_delivery_manifest; child_plans_recomputed_by_original_core')
    return dict(plan=whole, provenance=provenance), bundles


def revalidate(export, bundles):
    current, originals = load_export(export['provenance']['source_path'])
    require(current == export and originals == bundles, 'whole_export_changed_new_run_required')
