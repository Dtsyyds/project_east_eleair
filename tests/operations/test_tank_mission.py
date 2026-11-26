"""Portable stdlib test vectors for the same server/RDK planning source."""
import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'system_websocket/src'
CONFIG = ROOT / 'system_websocket/config'
if not (SOURCE / 'mission.py').exists():
    SOURCE = ROOT / 'packages/inspection_runtime/src/inspection_runtime'
    CONFIG = ROOT / 'config/mission'
sys.path.insert(0, str(SOURCE))
from tank_mission import (ContractError, append_event, digest, load, new_ledger, plan, progress,
                     save_new, validate_contract)


def fixtures():
    m = load(CONFIG / 'mission_synthetic.json')
    c = load(CONFIG / 'mission_planner.json')
    c['enabled'] = True
    return m, c


def valid_event(ident='e1', interval=None, task='W-L1'):
    return dict(event_id=ident, kind='valid_scan', task_id=task, interval_m=interval or [0., 1.5],
                reason='synthetic quality review',
                quality=dict(target_confirmed=True, pose_valid=True, probe_contact_confirmed=True,
                             acquisition_valid=True, review_approved=True, predicate_ref='synthetic:quality-v1'),
                record_refs=[dict(run_id='synthetic-run', session_id='synthetic-session',
                                  origin='synthetic_fixture', source_ref='synthetic:raw-fixture', sha256='1'*64,
                                  source_start_ns=1792377528700204544, source_end_ns=1792377529700204544)])


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.m, self.c = fixtures()

    def run_plan(self, **kwargs):
        return plan(self.m, self.c, 'R-SYN-1', **kwargs)

    def test_three_welds_complete_exit_and_deterministic(self):
        a, b = self.run_plan(), self.run_plan()
        self.assertEqual(a, b)
        self.assertTrue(a['complete'])
        self.assertEqual(a['task_sequence'], ['W-L1', 'W-L2', 'W-R1'])
        self.assertEqual(a['exit_node'], 'exit')
        self.assertFalse(a['executable'])
        self.assertFalse(a['inspection_complete'])
        scans = [s for s in a['segments'] if s['kind'] == 'detection']
        self.assertEqual([s['required_intervals_m'] for s in scans], [[[0., 3.]]]*3)
        self.assertAlmostEqual(sum(s['length_m'] for s in scans), 9.)
        for first, second in zip(a['segments'], a['segments'][1:]):
            self.assertEqual(first['to_node'], second['from_node'])
        self.assertEqual(a['segments'][-1]['purpose'], 'safe_exit')
        self.assertTrue(all(s['mode'] == 'manual_transfer' for s in a['segments'] if s['kind'] == 'connection'))
        # Independent length of entry, two docks, 2+1/2 turns, straight sections and exit.
        self.assertAlmostEqual(a['metrics']['distance_m'], 19 + 2.5*math.pi)

    def test_fixed_order_baseline_and_reordering(self):
        order = ['W-R1', 'W-L2', 'W-L1']
        fixed = self.run_plan(task_ids=order, strategy='fixed')
        feasible = self.run_plan(task_ids=order)
        self.assertFalse(fixed['complete'])
        self.assertTrue(feasible['complete'])
        self.assertEqual(feasible['task_sequence'], ['W-L1', 'W-L2', 'W-R1'])
        self.assertEqual(self.run_plan(strategy='fixed')['task_sequence'], feasible['task_sequence'])

    def test_unreachable_preserved_with_partial_exit(self):
        self.m['connections'][1]['permitted'] = False
        p = self.run_plan()
        self.assertEqual(p['status'], 'partial')
        self.assertEqual(p['task_sequence'], ['W-L1'])
        self.assertEqual(p['exit_node'], 'exit-early')
        self.assertEqual(len(p['tasks']), 3)
        self.assertEqual(p['tasks'][1]['remaining_intervals_m'], [[0., 3.]])
        self.assertTrue(p['tasks'][1]['blocking_reasons'])

    def test_no_exit_rejects_complete_route(self):
        self.m['regions'][0]['exit_nodes'] = ['exit']
        self.m['connections'] = [e for e in self.m['connections'] if e['edge_id'] != 'C-exit']
        p = self.run_plan()
        self.assertFalse(p['complete'])
        self.assertFalse(p['exit_path_exists'])
        self.assertIn('no_safe_exit_path', p['blockers'])

    def test_obstacle_thinner_than_sampling_step_cannot_be_missed(self):
        for state in ('forbidden', 'unknown'):
            with self.subTest(state=state):
                self.setUp()
                self.m['regions'][0]['zones'].append(dict(zone_id='thin', state=state,
                    bounds_sz_m=[1.8, 3.023, 2.2, 3.024], source_ref='synthetic:thin-block'))
                p = self.run_plan()
                self.assertFalse(p['complete'])
                self.assertIn('footprint_intersects_'+state, ' '.join(p['tasks'][0]['blocking_reasons']))

    def test_unconfirmed_hits_do_not_grant_transit(self):
        z = self.m['regions'][0]['zones'][0]
        z['evidence']['status'] = 'unverified'
        z['pointcloud_hits'] = 100000
        self.assertFalse(self.run_plan()['complete'])

    def test_vehicle_and_probe_envelopes_checked(self):
        for key in ('body', 'probe'):
            with self.subTest(key=key):
                self.setUp()
                self.c['robot'][key]['size_m'] = [4., 4.]
                self.assertIn('start_footprint_invalid', self.run_plan()['blockers'])

    def test_arc_space_and_minimum_radius(self):
        self.m['regions'][0]['zones'].append(dict(zone_id='turn-obstacle', state='forbidden',
            bounds_sz_m=[2.25, 5.55, 2.5, 5.85], source_ref='synthetic:turn-space'))
        p = self.run_plan()
        self.assertFalse(p['complete'])
        self.assertTrue(any('turn-obstacle' in e.get('reason', '') for e in p['edge_validation']))
        self.setUp()
        self.c['motion']['min_turn_radius_m'] = 1.1
        self.assertTrue(any('turn_radius' in e.get('reason', '') for e in self.run_plan()['edge_validation']))

    def test_sharp_corner_is_not_a_turn(self):
        self.m['connections'][1]['path'] = [dict(kind='line', start=[2,5], end=[2,6]),
                                                   dict(kind='line', start=[2,6], end=[6,6]),
                                                   dict(kind='line', start=[6,6], end=[6,2])]
        p = self.run_plan()
        e = next(e for e in p['edge_validation'] if e['edge_id'] == 'C-12')
        self.assertFalse(e['valid'])
        self.assertEqual(e['reason'], 'alignment_or_sharp_corner')

    def test_exit_orientation_not_inferred_from_position(self):
        self.m['nodes']['w2-in']['pose_sz_yaw'][2] = 0.
        self.assertFalse(self.run_plan()['complete'])

    def test_reverse_not_implicitly_allowed(self):
        self.m['tasks'][0]['allowed_directions'] = ['reverse']
        p = self.run_plan()
        self.assertFalse(p['complete'])
        self.assertIn('reverse_scan_not_verified', p['tasks'][0]['blocking_reasons'])

    def test_unverified_turn_and_cable_are_manual(self):
        self.c['actions']['arc_forward']['status'] = 'unverified'
        p = self.run_plan()
        self.assertTrue(p['complete'])
        self.assertFalse(p['executable'])
        transit = next(s for s in p['segments'] if s['segment_id'] == 'C-12')
        self.assertIn('arc_forward_unverified', transit['manual_reasons'])
        self.assertIn('cable_management_unverified', transit['manual_reasons'])

    def test_unverified_cross_weld_requires_manual(self):
        t = copy.deepcopy(self.m['tasks'][0])
        t.update(task_id='crossed', weld_id='crossed', **{'from':'cross-in','to':'cross-out'})
        t['path'] = [dict(kind='line', start=[5,5], end=[5,8])]
        self.m['nodes']['cross-in'] = dict(region_id='R-SYN-1', pose_sz_yaw=[5,5,math.pi/2])
        self.m['nodes']['cross-out'] = dict(region_id='R-SYN-1', pose_sz_yaw=[5,8,math.pi/2])
        self.m['tasks'].append(t)
        p = self.run_plan(task_ids=['W-L1','W-L2','W-R1'])
        e = next(e for e in p['edge_validation'] if e['edge_id'] == 'C-12')
        self.assertIn('cross_weld_unverified:crossed', e['manual_reasons'])

    def test_cut_geometry_never_grants_access_even_with_portal(self):
        self.m['cut']['portals'] = [dict(from_s=0, to_s=8*math.pi, permitted=True, region_id='R-SYN-1')]
        self.m['connections'][1]['crosses_cut'] = True
        p = self.run_plan()
        e = next(e for e in p['edge_validation'] if e['edge_id'] == 'C-12')
        self.assertEqual(e['reason'], 'cut_crossing_requires_manual_replan')
        self.assertFalse(p['complete'])

    def test_partition_boundary_not_connected(self):
        other = copy.deepcopy(self.m['regions'][0]);other['region_id'] = 'R-other'
        other['entry_node'] = 'w2-in';other['exit_nodes'] = ['w2-in']
        self.m['regions'].append(other)
        self.m['nodes']['w2-in']['region_id'] = 'R-other'
        p = self.run_plan()
        self.assertTrue(any(e.get('reason') == 'partition_boundary_not_permitted' for e in p['edge_validation']))
        self.assertFalse(p['complete'])

    def test_version_units_sources_and_required_dimensions(self):
        cases = [('schema_version', 'future'), ('map_version', 'future'), ('coordinate_system', 'local_XY')]
        for key, value in cases:
            with self.subTest(key=key):
                self.setUp();self.m[key] = value
                self.assertEqual(self.run_plan()['status'], 'blocked')
        for key, value in [('unit','mm'), ('parameter_source',''), ('radius_m',None), ('axis',None)]:
            with self.subTest(key=key):
                self.setUp();self.m['asset'][key] = value
                p = self.run_plan();self.assertFalse(p['complete']);self.assertTrue(p['blockers'])

    def test_real_map_cannot_borrow_synthetic_geometry(self):
        self.m['origin'] = self.m['asset']['origin'] = 'real_recording'
        self.assertIn('geometry_unverified', self.run_plan()['blockers'])

    def test_unsupported_types_preserved(self):
        for kind in ('thickness_point', 'surface_coverage', 'future_type'):
            with self.subTest(kind=kind):
                self.setUp();self.m['tasks'][1]['type'] = kind
                p = self.run_plan()
                self.assertFalse(p['complete'])
                self.assertEqual(p['supported_task_types'], ['weld_scan'])
                self.assertIn('unsupported_task_type:'+kind, p['tasks'][1]['blocking_reasons'])

    def test_feature_default_off(self):
        self.c['enabled'] = False
        self.assertIn('feature_disabled', self.run_plan()['blockers'])

    def test_plate_identity_and_extent_are_not_guessed(self):
        self.m['tasks'][0]['plate_id'] = 'missing'
        self.assertIn('unknown_task_plate', self.run_plan()['blockers'])
        self.setUp();self.m['asset']['plates'][0]['range_m'] = [0., 5.]
        self.assertIn('scan_outside_declared_plate', self.run_plan()['blockers'])

    def test_shortest_approved_corridor_and_tie_are_deterministic(self):
        longer = copy.deepcopy(self.m['connections'][0]);longer['edge_id'] = 'A-longer'
        longer['path'] = [dict(kind='arc', center=[2.6,1.], radius_m=.6, start_angle_rad=math.pi, sweep_rad=-math.pi),
                          dict(kind='arc', center=[2.6,1.], radius_m=.6, start_angle_rad=0., sweep_rad=-math.pi),
                          dict(kind='line', start=[2.,1.], end=[2.,2.])]
        self.m['connections'].append(longer)
        p = self.run_plan()
        self.assertTrue(p['complete'])
        self.assertEqual(p['segments'][0]['segment_id'], 'C-entry')
        same = copy.deepcopy(self.m['connections'][0]);same['edge_id'] = 'B-equal'
        self.m['connections'].append(same)
        self.assertEqual(self.run_plan()['segments'][0]['segment_id'], 'B-equal')
        self.assertAlmostEqual(p['metrics_by_kind']['detection']['distance_m'], 9.)

    def test_malformed_contract_returns_blocked(self):
        for bad in (None, [], 'not a map'):
            self.assertFalse(plan(bad,self.c,'R-SYN-1')['complete'])
        for key in ('asset','regions','tasks','nodes'):
            with self.subTest(key=key):
                self.setUp();self.m[key] = None
                p = self.run_plan();self.assertEqual(p['status'],'blocked');self.assertTrue(p['blockers'])

    def test_bounded_search_reports_limit(self):
        self.c['search_limit'] = 1
        p = self.run_plan()
        self.assertTrue(p['search_exhausted'])
        self.assertIn('search_limit_reached', p['blockers'])
        self.assertFalse(p['complete'])

    def test_plan_identity_includes_content_not_only_version_labels(self):
        first = self.run_plan()['plan_id']
        self.c['weights']['time_s'] = .2
        self.assertNotEqual(first, self.run_plan()['plan_id'])
        second = self.run_plan()['plan_id'];self.m['source_ref'] += '-amended'
        self.assertNotEqual(second, self.run_plan()['plan_id'])

    def test_valid_partial_rescan_and_pause_resume_survive_roundtrip(self):
        ledger = new_ledger(self.m, self.c, 'mission-test')
        ledger = append_event(ledger, valid_event())
        ledger = append_event(ledger, dict(event_id='e2', kind='rescan_required', task_id='W-L1',
                                          interval_m=[1.,2.], reason='synthetic:quality-rejected'))
        ledger = append_event(ledger, dict(event_id='pause', kind='pause'))
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)/'progress.json';save_new(p, ledger);ledger = load(p)
        a = self.run_plan(ledger=ledger, start_node='entry')
        self.assertEqual(a['status'], 'paused')
        self.assertEqual(a['tasks'][0]['valid_intervals_m'], [[0.,1.]])
        self.assertEqual(a['tasks'][0]['remaining_intervals_m'], [[1.,3.]])
        self.assertEqual(a['tasks'][0]['rescan_intervals_m'], [[1.,2.]])
        ledger = append_event(ledger, dict(event_id='resume', kind='resume'))
        b = self.run_plan(ledger=ledger, start_node='entry')
        self.assertEqual(a['tasks'], b['tasks'])
        self.assertEqual(b['tasks'][0]['records'][0]['record_refs'][0]['source_start_ns'], 1792377528700204544)
        self.assertNotEqual(a['plan_id'], b['plan_id'])
        self.assertIn('resume_requires_confirmed_start_node', self.run_plan(ledger=ledger)['blockers'])

    def test_completed_scan_is_not_scheduled_again(self):
        ledger = append_event(new_ledger(self.m,self.c,'test'), valid_event(interval=[0.,3.]))
        p = self.run_plan(ledger=ledger,start_node='w1-out')
        self.assertTrue(p['complete'])
        self.assertEqual(p['task_sequence'], ['W-L2','W-R1'])
        self.assertEqual(p['tasks'][0]['remaining_intervals_m'], [])

    def test_motion_pwm_and_travel_never_complete_scan(self):
        ledger = new_ledger(self.m,self.c,'test')
        for key in ('target_confirmed','pose_valid','probe_contact_confirmed','acquisition_valid','review_approved'):
            with self.subTest(key=key):
                e = valid_event();e['quality'][key] = False;e['applied_duty'] = 1000;e['traveled_m'] = 3.
                with self.assertRaisesRegex(ContractError, 'scan_quality'):
                    progress(self.m,self.c,append_event(ledger,e))
        e = valid_event();e['record_refs'] = []
        with self.assertRaisesRegex(ContractError, 'raw_record'):
            progress(self.m,self.c,append_event(ledger,e))

    def test_idempotency_and_changed_map_binding(self):
        e = valid_event();a = append_event(new_ledger(self.m,self.c,'test'),e)
        self.assertEqual(append_event(a,e),a)
        e['reason'] += 'different'
        with self.assertRaisesRegex(ContractError,'event_id_payload_conflict'):
            append_event(a,e)
        self.m['map_version'] = self.c['map_version'] = 'new-version'
        with self.assertRaisesRegex(ContractError,'progress_binding_mismatch'):
            progress(self.m,self.c,a)

    def test_interval_repair_does_not_remove_unrelated_valid_coverage(self):
        a = append_event(new_ledger(self.m,self.c,'test'),valid_event(interval=[0.,3.]))
        a = append_event(a,dict(event_id='r',kind='rescan_required',task_id='W-L1',interval_m=[1.,2.],reason='reject'))
        a = append_event(a,valid_event('repair',[1.25,1.75]))
        s,_ = progress(self.m,self.c,a)
        self.assertEqual(s['W-L1']['valid_intervals_m'],[[0.,1.],[1.25,1.75],[2.,3.]])
        self.assertEqual(s['W-L1']['rescan_intervals_m'],[[1.,1.25],[1.75,2.]])

    def test_file_guards_and_nonfinite_input(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)/'f.json';save_new(p,{'a':1})
            with self.assertRaises(FileExistsError): save_new(p,{'a':2})
            p.write_text('{"a":1,"a":2}')
            with self.assertRaisesRegex(ContractError,'duplicate_json_key'):load(p)
            p.write_text('{"a":NaN}')
            with self.assertRaisesRegex(ContractError,'nonfinite_json'):load(p)


if __name__ == '__main__':
    unittest.main()
