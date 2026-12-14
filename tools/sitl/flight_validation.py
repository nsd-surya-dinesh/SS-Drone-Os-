"""Asserting, bounded ArduPilot SITL flight validation.

Operator-arms at t=60 s, flies the mission PoI, completes and returns to land.
Asserts arming, airborne climb, PoI observation, mission completion, landing and
audit integrity.  Writes JSON evidence and exits non-zero on failure.

    /opt/ss-drone-venv/bin/python tools/sitl/flight_validation.py
"""

from __future__ import annotations

import asyncio
import json
import os
from pathlib import Path

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.core.models import MissionStatus
from drone_os.observability.audit_log import AuditLog

EVIDENCE = Path(os.environ.get("SS_EVIDENCE_DIR", "docs/evidence/ardupilot_sitl/flight"))


async def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    audit_path = EVIDENCE / "audit.jsonl"
    if audit_path.exists():
        audit_path.unlink()
    app = load_app_config("configs/default.yaml", "scenarios/sitl_flight.yaml")
    ctrl = SwarmController(app, audit_path=audit_path)
    max_alt = 0.0
    armed_at = None
    airborne_at = None
    completion_at = None
    await ctrl.start()
    try:
        for t in range(1, 241):
            await ctrl.tick(float(t), 1.0)
            await asyncio.sleep(1.0)
            if t == 60:
                await ctrl.arm_all("flight-validation")
            uav = ctrl.fleet.uav("sitl-01")
            if uav.armed and armed_at is None:
                armed_at = t
            max_alt = max(max_alt, uav.position.z)
            if uav.position.z > 2.0 and airborne_at is None:
                airborne_at = t
            if ctrl.mission.status == MissionStatus.COMPLETED and completion_at is None:
                completion_at = t
            if ctrl.finalized and ctrl.all_grounded():
                break
        grounded = ctrl.all_grounded()
        mission_status = ctrl.mission.status.value
        observed = len(ctrl.mission.observed)
        final_info = ctrl.hal.vehicle_info()["sitl-01"]
        metrics = ctrl.metrics.to_dict()
    finally:
        await ctrl.shutdown()

    log = AuditLog(audit_path)
    audit_ok, audit_errors = log.verify()
    log.close()

    checks = {
        "armed": armed_at is not None,
        "airborne": airborne_at is not None and max_alt >= 20.0,
        "poi_observed": observed >= 1,
        "mission_completed": mission_status == "completed",
        "landed": grounded,
        "audit_ok": audit_ok,
    }
    report = {
        "result": "PASS" if all(checks.values()) else "FAIL",
        "checks": checks,
        "armed_at_s": armed_at,
        "airborne_at_s": airborne_at,
        "mission_completed_at_s": completion_at,
        "max_altitude_m": round(max_alt, 2),
        "mission_status": mission_status,
        "pois_observed": observed,
        "final_vehicle_info": final_info,
        "metrics": metrics,
        "audit_errors": audit_errors,
    }
    (EVIDENCE / "flight_validation.json").write_text(
        json.dumps(report, indent=2, default=str), encoding="utf-8"
    )
    print(json.dumps(report, indent=2, default=str))
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))

