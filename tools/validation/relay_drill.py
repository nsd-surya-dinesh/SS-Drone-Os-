"""Relay handoff drill evidence run (pure software simulation).

Runs a lone scout beyond radio range so the RelayManager must deploy a relay,
records the two-phase handoff transitions, recovery time, packet metrics and
audit integrity, and writes JSON evidence.

    python tools/validation/relay_drill.py
"""

from __future__ import annotations

import asyncio
import json
import os
from pathlib import Path

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.observability.audit_log import AuditLog

EVIDENCE = Path(os.environ.get("SS_EVIDENCE_DIR", "docs/evidence/validation"))


async def flow() -> dict:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    audit_path = EVIDENCE / "relay_drill_audit.jsonl"
    if audit_path.exists():
        audit_path.unlink()
    app = load_app_config("configs/default.yaml", "scenarios/relay_drill.yaml")
    ctrl = SwarmController(app, audit_path=audit_path)
    phases: list[dict] = []
    last_state = "unset"
    max_queued = 0
    await ctrl.start()
    try:
        for t in range(1, 901):
            await ctrl.tick(float(t), 1.0)
            max_queued = max(max_queued, ctrl.mesh.queued)
            handoff = ctrl.relays.handoff
            state = (
                "none"
                if handoff is None
                else f"{handoff.relay_id}:{handoff.phase}"
            )
            if state != last_state:
                phases.append(
                    {
                        "t_s": t,
                        "handoff": state,
                        "target": None if handoff is None else handoff.target.to_dict(),
                        "recovery_times_s": list(ctrl.relays.recovery_times_s),
                    }
                )
                last_state = state
            if ctrl.finalized and ctrl.all_grounded():
                break
    finally:
        await ctrl.shutdown()

    log = AuditLog(audit_path)
    audit_ok, errors = log.verify()
    log.close()

    metrics = ctrl.metrics.to_dict()
    mesh = ctrl.mesh.summary()
    relays = ctrl.relays.summary()
    checks = {
        "handoff_phases_observed": any("prepare" in p["handoff"] for p in phases)
        and any("commit" in p["handoff"] for p in phases),
        "recovery_recorded": bool(relays["recovery_times_s"]),
        "pdr_measured": metrics.get("packet_delivery_ratio") is not None,
        "latency_measured": metrics.get("e2e_latency_mean_s") is not None,
        "store_and_forward_used": max_queued > 0,
        "audit_ok": audit_ok,
    }
    return {
        "kind": "pure software simulation (RF mesh is modeled, not measured radio)",
        "result": "PASS" if all(checks.values()) else "FAIL",
        "checks": checks,
        "phases": phases,
        "relays": relays,
        "mesh": mesh,
        "metrics": metrics,
        "max_queued_packets": max_queued,
        "audit": {"ok": audit_ok, "errors": errors},
    }


def main() -> int:
    report = asyncio.run(flow())
    (EVIDENCE / "relay_drill.json").write_text(
        json.dumps(report, indent=2, default=str), encoding="utf-8"
    )
    print(json.dumps({k: report[k] for k in ("result", "checks", "relays", "mesh")}, indent=2))
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

