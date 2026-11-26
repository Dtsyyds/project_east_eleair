"""Offline region planning in a surface chart; never a navigation/TF publisher.

V1 deliberately uses explicitly permitted straight corridors and manual transfers.
Conservative swept boxes (including probe) can reject a feasible narrow passage;
they cannot certify unobserved space. No implicit wrap-around or reverse edges.
"""
from __future__ import annotations

import copy
import hashlib
import heapq
import json
import math


SCHEMA = "tank_region_mission_v1"
EPS = 1e-8


class ContractError(ValueError):
    pass


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"),
                                     allow_nan=False).encode()).hexdigest()


def require(condition, message):
    if not condition:
        raise ContractError(message)


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def box(value):
    return (isinstance(value, list) and len(value) == 4 and all(map(number, value))
            and value[0] < value[2] and value[1] < value[3])


def contains(outer, inner):
    return outer[0] <= inner[0] and outer[1] <= inner[1] and outer[2] >= inner[2] and outer[3] >= inner[3]


def overlaps(a, b):
    return a[0] <= b[2] and a[2] >= b[0] and a[1] <= b[3] and a[3] >= b[1]


def angle(a, b):
    return abs(math.atan2(math.sin(a-b), math.cos(a-b)))


def validate(scene):
    """Reject incompatible/incomplete contracts before any graph is constructed."""
    require(isinstance(scene, dict) and scene.get("schema") == SCHEMA, "schema_incompatible")
    try:
        require(scene["map_version"] == 1, "map_version_incompatible")
        for name in ("tank_id", "region_id", "map_id", "config_version", "source"):
            require(isinstance(scene[name], str) and bool(scene[name].strip()), "missing_"+name)
        surface = scene["surface"]
        require(surface["coordinates"] == "s,z" and surface["units"] == "m", "surface_units_or_coordinates")
        require(surface["trust"] in ("synthetic", "unverified", "verified"), "surface_trust")
        for name in ("origin", "s_axis", "z_axis", "geometry_source"):
            require(isinstance(surface[name], str) and bool(surface[name].strip()), "surface_"+name)
        require(number(surface["radius_m"]) and surface["radius_m"] > 0, "radius_unknown")
        require(number(surface["cut_s_m"]), "cut_unknown")
        require(surface["parameterization"] == "cylinder_chart_not_tf", "not_a_rigid_tf")
        for relation in ("map_to_tank", "imu_to_body", "body_to_probe"):
            require(scene["relationships"][relation] in ("unverified", "verified", "synthetic"), "relationship_status")
        require(box(scene["boundary"]), "boundary_unknown")
        require(scene["boundary"][0] >= surface["cut_s_m"] and
                scene["boundary"][2] <= surface["cut_s_m"]+2*math.pi*surface["radius_m"], "chart_boundary")
        for zone in scene["zones"]:
            require(box(zone["box"]) and zone["state"] in ("permitted", "forbidden", "unknown"), "zone_invalid")
            require(bool(zone["source"]), "zone_source")
        for name in ("body_radius_m", "probe_radius_m", "probe_offset_m", "turn_radius_m", "speed_mps"):
            require(number(scene["motion"][name]) and scene["motion"][name] >= 0, "motion_"+name)
        require(scene["motion"]["body_radius_m"] > 0 and scene["motion"]["speed_mps"] > 0, "motion_size_speed")
        for name in ("distance", "time", "turn", "probe_action"):
            require(number(scene["weights"][name]) and scene["weights"][name] >= 0, "cost_weight")
        require(bool(scene["weights"]["basis"]), "cost_basis")
        nodes = scene["nodes"]
        require(bool(nodes), "nodes_missing")
        for node in nodes.values():
            require(len(node["pose"]) == 3 and all(map(number, node["pose"])), "node_pose")
            require(node["region_id"] == scene["region_id"], "partition_boundary")
        require(scene["entry"] in nodes and scene["exit"] in nodes, "entry_exit_missing")
        ids = set()
        for edge in scene["edges"]:
            require(edge["id"] not in ids, "duplicate_edge")
            ids.add(edge["id"])
            require(edge["from"] in nodes and edge["to"] in nodes, "edge_node_missing")
            require(edge["kind"] in ("scan", "connection"), "edge_kind")
            require(edge["permission"] in ("permitted", "forbidden", "unknown"), "edge_permission")
            require(bool(edge["source"]), "edge_source")
            require(edge["region_id"] == scene["region_id"], "partition_boundary")
            # Cut adjacency is metadata, never an inferred passage. V1 refuses
            # even explicitly permitted cross-chart edges until chart splitting exists.
            require(type(edge["crosses_cut"]) is bool, "cut_permission_missing")
            require(type(edge["crosses_weld"]) is bool, "crossing_permission_missing")
            require(edge["mode"] == ("weld_scan" if edge["kind"] == "scan" else "manual_transfer"), "unsupported_motion_mode")
        tasks = scene["tasks"]
        require(0 < len(tasks) <= 8, "task_count_limit_1_to_8")
        require(len({t["id"] for t in tasks}) == len(tasks), "duplicate_task")
        edge_map = {e["id"]: e for e in scene["edges"]}
        used = set()
        for task in tasks:
            require(task["type"] == "weld", "unsupported_task_type:"+str(task["type"]))
            require(task["region_id"] == scene["region_id"], "task_region")
            require(bool(task["plate_id"]) and bool(task["weld_id"]), "asset_identity")
            require(task["edge"] in edge_map and edge_map[task["edge"]]["kind"] == "scan", "task_scan_edge")
            require(task["edge"] not in used, "duplicate_scan_assignment")
            used.add(task["edge"])
            require(task["direction"] in ("forward", "reverse"), "scan_direction")
            require(set(task["allowed_directions"]) <= {"forward", "reverse"}, "allowed_directions")
            interval = task["interval_m"]
            require(len(interval) == 2 and all(map(number, interval)) and 0 <= interval[0] < interval[1], "scan_interval")
            e = edge_map[task["edge"]]
            length = math.dist(nodes[e["from"]]["pose"][:2], nodes[e["to"]]["pose"][:2])
            require(abs(interval[1]-interval[0]-length) < EPS, "interval_path_length")
        require(set(scene["fixed_order"]) == {t["id"] for t in tasks} and len(scene["fixed_order"]) == len(tasks), "fixed_order")
        # Reject NaN and other non-JSON values in optional fields too.
        digest(scene)
    except (KeyError, TypeError, IndexError, ValueError) as error:
        if isinstance(error, ContractError):
            raise
        raise ContractError("malformed_contract:"+str(error)) from error


def clearance(scene, bounds):
    if not contains(scene["boundary"], bounds):
        return "outside_region_boundary"
    if any(z["state"] != "permitted" and overlaps(z["box"], bounds) for z in scene["zones"]):
        return "forbidden_or_unknown_occupancy"
    # Require one confirmed zone to contain the entire swept box. Conservative,
    # exact and deterministic; no sampling gaps or inferred traversability.
    if not any(z["state"] == "permitted" and contains(z["box"], bounds) for z in scene["zones"]):
        return "unconfirmed_occupancy"
    return None


def crosses_segment(a, b, c, d):
    """Interior crossing/collinear overlap, excluding isolated shared endpoints."""
    def cross(u, v):
        return u[0]*v[1]-u[1]*v[0]
    r, s, q = [b[i]-a[i] for i in (0, 1)], [d[i]-c[i] for i in (0, 1)], [c[i]-a[i] for i in (0, 1)]
    denom = cross(r, s)
    if abs(denom) > EPS:
        t, u = cross(q, s)/denom, cross(q, r)/denom
        return -EPS <= t <= 1+EPS and -EPS <= u <= 1+EPS and (EPS < t < 1-EPS or EPS < u < 1-EPS)
    if abs(cross(q, r)) > EPS:
        return False
    norm = sum(v*v for v in r)
    if norm <= EPS:
        return False
    t = sum(q[i]*r[i] for i in (0, 1))/norm
    u = t+sum(s[i]*r[i] for i in (0, 1))/norm
    return min(1, max(t, u))-max(0, min(t, u)) > EPS


def edge_check(scene, edge):
    if edge["permission"] != "permitted":
        return None, "edge_"+edge["permission"]
    if edge["crosses_cut"]:
        return None, "cut_crossing_requires_split_chart"
    if edge["crosses_weld"] and edge.get("manual_crossing_confirmed") is not True:
        return None, "cross_weld_unverified"
    a, b = [scene["nodes"][edge[k]]["pose"] for k in ("from", "to")]
    for weld in scene["edges"]:
        if weld["kind"] == "scan" and weld["id"] != edge["id"]:
            c, d = [scene["nodes"][weld[k]]["pose"] for k in ("from", "to")]
            if crosses_segment(a, b, c, d) and (edge["kind"] != "connection" or
                    edge.get("manual_crossing_confirmed") is not True):
                return None, "geometric_cross_weld_unverified"
    length = math.dist(a[:2], b[:2])
    if length <= EPS:
        return None, "zero_length_edge"
    heading = math.atan2(b[1]-a[1], b[0]-a[0])
    turns = sum(angle(p[2], heading) > EPS for p in (a, b))
    motion = scene["motion"]
    radius = max(motion["body_radius_m"], motion["probe_offset_m"]+motion["probe_radius_m"])
    bounds = [min(a[0], b[0])-radius, min(a[1], b[1])-radius,
              max(a[0], b[0])+radius, max(a[1], b[1])+radius]
    issue = clearance(scene, bounds)
    if issue:
        return None, issue
    if edge["kind"] == "scan" and turns:
        return None, "scan_alignment_mismatch"
    if turns:
        if edge.get("manual_reorientation_confirmed") is not True:
            return None, "turn_action_unverified"
        r = radius + motion["turn_radius_m"]
        for p in (a, b):
            if angle(p[2], heading) > EPS and clearance(scene, [p[0]-r, p[1]-r, p[0]+r, p[1]+r]):
                return None, "turn_space_insufficient"
    actions = 2 if edge["kind"] == "scan" else 0
    seconds = length/motion["speed_mps"]
    w = scene["weights"]
    cost = w["distance"]*length + w["time"]*seconds + w["turn"]*turns + w["probe_action"]*actions
    return dict(edge, path_sz=[a[:2], b[:2]], entry_pose=a, exit_pose=b,
                length_m=length, estimated_motion_seconds=seconds, turns=turns,
                probe_actions=actions, cost=cost, validation="conservative_geometry_pass",
                completion_condition=("reviewed_quality_intervals_with_raw_references" if edge["kind"] == "scan"
                                      else "manual_arrival_alignment_probe_and_cable_confirmation")), None


def shortest(edges, start, end):
    """Dijkstra on explicit permitted connection edges only; ID tie breaking."""
    queue = [(0.0, (), start)]
    visited = set()
    by_id = {e["id"]: e for e in edges}
    while queue:
        cost, path, node = heapq.heappop(queue)
        if node in visited:
            continue
        visited.add(node)
        if node == end:
            return [by_id[e] for e in path]
        for edge in sorted(edges, key=lambda e: e["id"]):
            if edge["from"] == node and edge["to"] not in visited:
                heapq.heappush(queue, (cost+edge["cost"], path+(edge["id"],), edge["to"]))
    return None


def merge(intervals):
    result = []
    for a, b in sorted(intervals):
        if result and a <= result[-1][1]:
            result[-1][1] = max(b, result[-1][1])
        else:
            result.append([a, b])
    return result


def subtract(intervals, removed):
    result = copy.deepcopy(intervals)
    for a, b in removed:
        next_result = []
        for x, y in result:
            if b <= x or a >= y:
                next_result.append([x, y])
            else:
                if x < a:
                    next_result.append([x, a])
                if b < y:
                    next_result.append([b, y])
        result = next_result
    return result


def ledger_state(scene, ledger=None):
    """Ordered review events; travel/recording events cannot establish completion.

    The caller persists the ledger, not a lossy rendering of interval unions.
    Repeated identical event IDs are idempotent; conflicting IDs fail closed.
    """
    binding = digest(scene)
    ledger = copy.deepcopy(ledger) if ledger is not None else {
        "schema": "tank_mission_ledger_v1", "binding": binding, "events": []}
    require(ledger.get("schema") == "tank_mission_ledger_v1" and ledger.get("binding") == binding,
            "ledger_map_config_mismatch")
    state = {t["id"]: {"valid": [], "rescan": [], "records": []} for t in scene["tasks"]}
    tasks = {t["id"]: t for t in scene["tasks"]}
    seen = {}
    for event in ledger["events"]:
        require(isinstance(event.get("id"), str) and bool(event["id"]), "event_id_missing")
        if event["id"] in seen:
            require(seen[event["id"]] == event, "event_id_conflict")
            continue
        seen[event["id"]] = event
        require(event.get("task_id") in tasks, "event_task_unknown")
        task, row = tasks[event["task_id"]], state[event["task_id"]]
        require(event.get("status") in ("valid", "rescan"), "not_scan_quality_evidence")
        span = event.get("interval_m", [])
        require(isinstance(span, list) and len(span) == 2 and all(map(number, span)) and
                task["interval_m"][0] <= span[0] < span[1] <= task["interval_m"][1], "event_interval")
        require(bool(event.get("reviewer")) and bool(event.get("quality_basis")), "quality_review_missing")
        raw = event.get("raw", {})
        require(all(raw.get(k) for k in ("run_id", "record_uri", "sha256")), "raw_reference_missing")
        require(isinstance(raw["sha256"], str) and len(raw["sha256"]) == 64 and
                all(c in "0123456789abcdef" for c in raw["sha256"]), "raw_sha256")
        stamps = raw.get("source_time_ns", [])
        require(len(stamps) == 2 and all(type(x) is int for x in stamps) and 0 <= stamps[0] <= stamps[1], "raw_source_time")
        require(event.get("evidence_trust") == scene["surface"]["trust"], "evidence_trust_mismatch")
        # No approved production quality predicate is available from A.
        require(event["evidence_trust"] == "synthetic" or event["status"] == "rescan",
                "production_quality_predicate_unverified")
        other = "rescan" if event["status"] == "valid" else "valid"
        row[other] = subtract(row[other], [span])
        row[event["status"]] = merge(row[event["status"]]+[span])
        row["records"].append(copy.deepcopy(event))
    for task in scene["tasks"]:
        row = state[task["id"]]
        row["remaining"] = subtract([task["interval_m"]], row["valid"])
        row["status"] = "rescan" if row["rescan"] else "valid" if not row["remaining"] else "undetected"
    return state, ledger


def plan(scene, *, enabled=False, strategy="feasible", ledger=None, start_node=None):
    """Compute an advisory plan only. Feature activation must always be explicit."""
    if not enabled:
        return {"enabled": False, "status": "disabled", "executable": False}
    validate(scene)
    require(strategy in ("fixed", "feasible"), "strategy_unknown")
    start = scene["entry"] if start_node is None else start_node
    require(start in scene["nodes"], "resume_pose_requires_confirmed_graph_node")
    progress, preserved_ledger = ledger_state(scene, ledger)
    checked, rejected = {}, {}
    for edge in scene["edges"]:
        item, reason = edge_check(scene, edge)
        if reason:
            rejected[edge["id"]] = reason
        else:
            checked[edge["id"]] = item
    tasks = {t["id"]: t for t in scene["tasks"]}
    for task in tasks.values():
        if task["direction"] not in task["allowed_directions"] or (task["direction"] == "reverse" and
                scene["motion"].get("reverse_scan_confirmed") is not True):
            rejected[task["edge"]] = "scan_direction_not_allowed"
            checked.pop(task["edge"], None)
    connections = [e for e in checked.values() if e["kind"] == "connection"]
    remaining = tuple(t for t in scene["fixed_order"] if progress[t]["remaining"])
    best_partial = ([], [], None)

    def search(node, todo, segments, order):
        nonlocal best_partial
        escape = shortest(connections, node, scene["exit"])
        if escape is not None and len(order) > len(best_partial[1]):
            best_partial = (segments, order, escape)
        if not todo:
            return (segments, order, escape) if escape is not None else None
        candidates = []
        for tid in (todo[:1] if strategy == "fixed" else todo):
            scan = checked.get(tasks[tid]["edge"])
            if scan is None:
                continue
            path = shortest(connections, node, scan["from"])
            if path is not None:
                candidates.append((sum(e["cost"] for e in path)+scan["cost"], tid, path, scan))
        for _, tid, path, scan in sorted(candidates, key=lambda c: (c[0], c[1])):
            result = search(scan["to"], tuple(t for t in todo if t != tid),
                            segments+path+[dict(scan, task_id=tid, direction=tasks[tid]["direction"],
                                               requested_intervals_m=progress[tid]["remaining"])], order+[tid])
            if result is not None:
                return result
        return None

    result = search(start, remaining, [], [])
    if result is None:
        result = best_partial
    segments, order, escape = result
    if escape is None:
        escape = shortest(connections, start, scene["exit"])
    omitted = [tid for tid in remaining if tid not in order]
    reasons = {tid: rejected.get(tasks[tid]["edge"], "no_connected_order_with_exit") for tid in omitted}
    for tid, reason in reasons.items():
        progress[tid]["status"] = "blocked"
        progress[tid]["blocked_reason"] = reason
    complete = not omitted and escape is not None
    route = segments+(escape or [])
    return {"schema": "tank_mission_plan_v1", "enabled": True,
            "plan_id": digest({"scene": scene, "strategy": strategy, "start_node": start,
                               "ledger": preserved_ledger}), "binding": digest(scene),
            "map_id": scene["map_id"], "map_version": scene["map_version"],
            "config_version": scene["config_version"], "source": scene["source"],
            "trust": scene["surface"]["trust"], "surface": copy.deepcopy(scene["surface"]),
            "status": "planned_with_manual_transfers" if complete else "partial" if order else "blocked",
            "coverage_planned": complete, "executable": False,
            "execution_blocks": ["offline_advisory_only", "manual_transfer_and_cable_confirmation",
                                 "map_tank_and_vehicle_probe_relationships_require_acceptance",
                                 "production_scan_quality_predicate_unverified"],
            "strategy": strategy, "strategy_claim": "deterministic_first_feasible_cost_ordered_search_not_global_optimum",
            "start_node": start, "task_order": order, "segments": segments,
            "exit_path": escape, "exit_reachable": escape is not None,
            "unplanned_tasks": reasons, "edge_rejections": rejected,
            "metrics": {k: sum(e[k] for e in route) for k in
                        ("length_m", "estimated_motion_seconds", "turns", "probe_actions", "cost")},
            "progress": progress, "ledger": preserved_ledger,
            "scene": copy.deepcopy(scene)}
