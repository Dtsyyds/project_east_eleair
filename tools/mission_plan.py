#!/usr/bin/env python3
"""Explicit offline entry; writes a fresh run under the existing runtime root."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "packages/inspection_runtime/src"))
from inspection_runtime.mission import ContractError, plan
from inspection_runtime.paths import config_path, runtime_root


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--enable", action="store_true", help="explicitly enable offline planning")
    parser.add_argument("--scene", type=Path, default=config_path("mission/synthetic_region_v1.json"))
    parser.add_argument("--strategy", choices=("fixed", "feasible"), default="feasible")
    parser.add_argument("--ledger", type=Path, help="resume immutable review ledger from a previous run")
    parser.add_argument("--start-node", help="explicitly confirmed graph node for resumption")
    args = parser.parse_args()
    if not args.enable:
        print(json.dumps(plan({}, enabled=False)))
        return 0
    try:
        scene = json.loads(args.scene.read_text())
        ledger = json.loads(args.ledger.read_text()) if args.ledger else None
        result = plan(scene, enabled=True, strategy=args.strategy, ledger=ledger, start_node=args.start_node)
    except (OSError, ValueError, ContractError) as error:
        print(json.dumps({"status": "blocked", "reason": str(error), "executable": False}))
        return 2
    run_id = "TANK-MISSION-B-"+datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")+"-"+uuid.uuid4().hex[:8]
    output = runtime_root()/"missions"/run_id
    output.mkdir(parents=True, exist_ok=False)
    for name, value in (("plan.json", result), ("ledger.json", result["ledger"]), ("scene.json", scene)):
        (output/name).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+"\n")
    print(json.dumps({"run_id": run_id, "path": str(output), "status": result["status"],
                      "executable": False}, ensure_ascii=False))
    return 0 if result["coverage_planned"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
