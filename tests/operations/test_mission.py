"""Formal planning core with synthetic geometry; no ROS or hardware transports."""
import copy
import json
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "packages/inspection_runtime/src"))
from inspection_runtime.mission import ContractError, digest, ledger_state, plan


@pytest.fixture
def scene():
    return json.loads((ROOT / "config/mission/synthetic_region_v1.json").read_text())


def run(scene, **kwargs):
    return plan(scene, enabled=True, **kwargs)


def event(ident="e1", status="valid", span=None):
    return dict(id=ident, task_id="L1", status=status, interval_m=span or [0, 2],
                reviewer="synthetic-review-fixture", quality_basis="synthetic quality vector, not real acquisition",
                evidence_trust="synthetic", raw=dict(run_id="synthetic-raw-1", record_uri="fixture://scan",
                sha256="a"*64, source_time_ns=[100, 200]))


def ledger(scene, *events):
    return dict(schema="tank_mission_ledger_v1", binding=digest(scene), events=list(events))


def test_default_disabled_never_requires_map():
    assert plan(None) == dict(enabled=False, status="disabled", executable=False)


def test_two_longitudinal_and_one_ring_coverage_exit_deterministic(scene):
    result = run(scene)
    assert result == run(copy.deepcopy(scene))
    assert result["coverage_planned"] and result["exit_reachable"]
    assert result["task_order"] == ["L1", "L2", "R1"]
    assert sum(e["length_m"] for e in result["segments"] if e["kind"] == "scan") == 10
    assert result["exit_path"][-1]["to"] == scene["exit"]
    assert not result["executable"]
    assert all(p["remaining"] for p in result["progress"].values())
    assert run(scene, strategy="fixed")["task_order"] == result["task_order"]


def test_feasible_search_recovers_from_bad_fixed_order(scene):
    scene["fixed_order"] = ["R1", "L2", "L1"]
    assert not run(scene, strategy="fixed")["coverage_planned"]
    assert run(scene)["task_order"] == ["L1", "L2", "R1"]


@pytest.mark.parametrize("state", ["forbidden", "unknown"])
def test_occupancy_blocks_and_preserves_all_tasks(scene, state):
    scene["zones"].append(dict(box=[1.9, 3, 2.1, 4], state=state, source="fixture"))
    result = run(scene)
    assert not result["coverage_planned"]
    assert result["unplanned_tasks"]["L1"] == "forbidden_or_unknown_occupancy"
    assert len(result["progress"]) == 3


def test_probe_occupancy_not_only_centerline(scene):
    scene["zones"].append(dict(box=[2.20, 3, 2.25, 4], state="forbidden", source="fixture"))
    assert run(scene)["edge_rejections"]["scan_l1"] == "forbidden_or_unknown_occupancy"


def test_no_observation_is_not_permission(scene):
    scene["zones"] = []
    result = run(scene)
    assert result["status"] == "blocked"
    assert set(result["edge_rejections"].values()) == {"unconfirmed_occupancy"}


@pytest.mark.parametrize("field,value,reason", [
    ("permission", "unknown", "edge_unknown"),
    ("crosses_cut", True, "cut_crossing_requires_split_chart"),
    ("crosses_weld", True, "cross_weld_unverified"),
    ("manual_reorientation_confirmed", False, "turn_action_unverified"),
])
def test_transit_permissions(scene, field, value, reason):
    scene["edges"][2][field] = value
    assert run(scene)["edge_rejections"]["c12a"] == reason


def test_reverse_not_implicitly_allowed(scene):
    scene["tasks"][0]["direction"] = "reverse"
    result = run(scene)
    assert result["unplanned_tasks"]["L1"] == "scan_direction_not_allowed"


def test_even_listed_reverse_needs_confirmation(scene):
    scene["tasks"][0].update(direction="reverse", allowed_directions=["forward", "reverse"])
    assert run(scene)["unplanned_tasks"]["L1"] == "scan_direction_not_allowed"


def test_turn_space_and_alignment(scene):
    scene["motion"]["turn_radius_m"] = 3
    assert "turn_space_insufficient" in run(scene)["edge_rejections"].values()
    scene["nodes"]["l1_in"]["pose"][2] = 0
    assert run(scene)["edge_rejections"]["scan_l1"] == "scan_alignment_mismatch"


def test_safe_partial_keeps_unplanned_and_exit(scene):
    scene["edges"].append(dict(scene["edges"][-1], id="early_exit", manual_crossing_confirmed=True,
                               **{"from":"l1_out", "to":"exit"}))
    scene["edges"][2]["permission"] = "forbidden"
    result = run(scene)
    assert result["task_order"] == ["L1"]
    assert result["status"] == "partial" and result["exit_reachable"]
    assert set(result["unplanned_tasks"]) == {"L2", "R1"}


def test_no_exit_never_claims_coverage(scene):
    scene["edges"][-1]["permission"] = "forbidden"
    result = run(scene)
    assert not result["coverage_planned"] and not result["exit_reachable"]
    assert len(result["unplanned_tasks"]) == 3


def test_undeclared_geometric_weld_crossing_is_rejected(scene):
    scene["edges"].append(dict(scene["edges"][-1], id="unsafe_shortcut", **{"from":"l1_out", "to":"exit"}))
    assert run(scene)["edge_rejections"]["unsafe_shortcut"] == "geometric_cross_weld_unverified"


@pytest.mark.parametrize("mutate,reason", [
    (lambda s: s.update(schema="v9"), "schema_incompatible"),
    (lambda s: s.update(map_version=2), "map_version_incompatible"),
    (lambda s: s["surface"].pop("units"), "malformed_contract"),
    (lambda s: s["surface"].update(geometry_source=""), "surface_geometry_source"),
    (lambda s: s["surface"].update(radius_m=None), "radius_unknown"),
    (lambda s: s["tasks"][0].update(type="thickness_point"), "unsupported_task_type"),
    (lambda s: s["tasks"][0].update(type="surface_coverage"), "unsupported_task_type"),
    (lambda s: s["nodes"]["exit"].update(region_id="other"), "partition_boundary"),
    (lambda s: s["surface"].update(radius_m=float("nan")), "radius_unknown"),
    (lambda s: s["nodes"]["exit"].update(pose=[math.inf, 1, 0]), "node_pose"),
    (lambda s: s.update(fixed_order=["L1", "L1", "R1"]), "fixed_order"),
])
def test_bad_contract_fails_closed(scene, mutate, reason):
    mutate(scene)
    with pytest.raises(ContractError, match=reason):
        run(scene)


def test_cut_neighbours_are_not_connected_implicitly(scene):
    scene["nodes"]["entry"]["pose"] = [11, 1, math.pi/2]
    scene["edges"][0]["permission"] = "forbidden"
    assert not run(scene)["coverage_planned"]
    assert run(scene)["task_order"] == []


def test_progress_review_rescan_resume_preserves_confirmed_intervals(scene):
    history = ledger(scene, event(), event("e2", "rescan", [1, 3]))
    before = copy.deepcopy(history)
    first = run(scene, ledger=history)
    row = first["progress"]["L1"]
    assert row["valid"] == [[0, 1]] and row["rescan"] == [[1, 3]]
    assert row["remaining"] == [[1, 4]]
    restored = json.loads(json.dumps(first["ledger"]))
    second = run(scene, ledger=restored, start_node="l1_in")
    assert second["progress"] == first["progress"] and history == before
    assert next(e for e in second["segments"] if e["kind"] == "scan")["requested_intervals_m"] == [[1, 4]]
    assert first["plan_id"] != second["plan_id"]


def test_completed_tasks_not_reset_on_resume(scene):
    history = ledger(scene, event(span=[0, 4]))
    result = run(scene, ledger=history, start_node="l1_out")
    assert result["coverage_planned"] and result["task_order"] == ["L2", "R1"]
    assert result["progress"]["L1"]["remaining"] == []


def test_duplicate_conflicting_events_and_map_binding(scene):
    assert ledger_state(scene, ledger(scene, event(), event()))[0]["L1"]["valid"] == [[0, 2]]
    with pytest.raises(ContractError, match="event_id_conflict"):
        run(scene, ledger=ledger(scene, event(), event(span=[0, 3])))
    history = ledger(scene, event())
    scene["config_version"] = "changed"
    with pytest.raises(ContractError, match="ledger_map_config_mismatch"):
        run(scene, ledger=history)


def test_walked_never_means_scan_complete(scene):
    with pytest.raises(ContractError, match="not_scan_quality_evidence"):
        run(scene, ledger=ledger(scene, event(status="walked")))
    item = event(); item.pop("quality_basis")
    with pytest.raises(ContractError, match="quality_review_missing"):
        run(scene, ledger=ledger(scene, item))


def test_real_evidence_cannot_borrow_synthetic_quality_predicate(scene):
    scene["surface"]["trust"] = "verified"
    item = event(); item["evidence_trust"] = "verified"
    with pytest.raises(ContractError, match="production_quality_predicate_unverified"):
        run(scene, ledger=ledger(scene, item))


def test_plan_id_changes_when_geometry_or_cost_changes(scene):
    original = run(scene)["plan_id"]
    scene["weights"]["turn"] += 1
    assert run(scene)["plan_id"] != original
