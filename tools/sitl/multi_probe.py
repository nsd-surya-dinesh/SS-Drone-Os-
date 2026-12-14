"""Four-vehicle ArduPilot SITL identity and isolation probe.

Verifies four genuine MAVLink connections map to four distinct FleetState
entries, system ids are unique, and a command addressed to one vehicle changes
only that vehicle's mode.  Exits non-zero if an expectation fails.

    /opt/ss-drone-venv/bin/python tools/sitl/multi_probe.py
"""

from __future__ import annotations

import asyncio
import json
import os
from pathlib import Path

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.core.models import CommandKind, FlightCommand
from drone_os.safety.authorization import autonomy_authorization, operator_authorization

EVIDENCE = Path(os.environ.get("SS_EVIDENCE_DIR", "docs/evidence/ardupilot_sitl"))
UUIDS = ["sitl-01", "sitl-02", "sitl-03", "sitl-04"]


async def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    app = load_app_config("configs/default.yaml", "scenarios/sitl_multi.yaml")
    ctrl = SwarmController(app, audit_path=EVIDENCE / "multi_audit.jsonl")
    report: dict = {}
    failures: list[str] = []
    try:
        await ctrl.start()
        for t in range(1, 31):
            await ctrl.tick(float(t), 1.0)
            await asyncio.sleep(1.0)

        info = ctrl.hal.vehicle_info()
        report["vehicles"] = info
        system_ids = [info[uid]["system_id"] for uid in UUIDS]
        report["system_ids"] = system_ids
        if len(set(system_ids)) != len(UUIDS) or 0 in system_ids:
            failures.append(f"system ids are not unique/valid: {system_ids}")
        for uid in UUIDS:
            if not info[uid]["connected"]:
                failures.append(f"{uid} not connected")
            if not ctrl.fleet.uav(uid).armed and info[uid]["armed"]:
                failures.append(f"{uid} state mismatch")
            if ctrl.fleet.uav(uid).last_telemetry_s < 0:
                failures.append(f"{uid} produced no genuine telemetry")

        modes_before = {uid: info[uid]["mode"] for uid in UUIDS}
        now = ctrl.time_s
        hold = FlightCommand(
            command_id="multi-hold-1",
            uav_id="sitl-01",
            kind=CommandKind.HOLD,
            issued_at_s=now,
            expires_at_s=now + app.safety.command_ttl_s,
            authorization=operator_authorization("multi-probe", now),
            speed_mps=0.0,
            reason="multi-vehicle isolation probe",
        )
        verdict = ctrl.safety.validate_command(hold, now)
        ack = await ctrl.hal.send_command(hold) if verdict.approved else None
        for _ in range(3):
            await ctrl.tick(ctrl.time_s + 1.0, 1.0)
            await asyncio.sleep(0.5)
        info_after = ctrl.hal.vehicle_info()
        modes_after = {uid: info_after[uid]["mode"] for uid in UUIDS}
        report["isolation"] = {
            "command": "HOLD sitl-01",
            "approved": verdict.approved,
            "ack": None if ack is None else {"accepted": ack.accepted, "reason": ack.reason},
            "modes_before": modes_before,
            "modes_after": modes_after,
        }
        if not verdict.approved or ack is None or not ack.accepted:
            failures.append("HOLD to sitl-01 was not accepted")
        if modes_after["sitl-01"] != "LOITER":
            failures.append(f"sitl-01 did not enter LOITER: {modes_after['sitl-01']}")
        for uid in UUIDS[1:]:
            if modes_after[uid] != modes_before[uid]:
                failures.append(f"cross-vehicle leakage: {uid} mode changed")

        arm = FlightCommand(
            command_id="multi-arm-1",
            uav_id="sitl-02",
            kind=CommandKind.ARM,
            issued_at_s=ctrl.time_s,
            expires_at_s=ctrl.time_s + app.safety.command_ttl_s,
            authorization=autonomy_authorization(ctrl.time_s),
            speed_mps=0.0,
            reason="unauthorized arming probe",
        )
        arm_verdict = ctrl.safety.validate_command(arm, ctrl.time_s)
        report["unauthorized_arm"] = {
            "approved": arm_verdict.approved,
            "reasons": arm_verdict.reasons,
        }
        if arm_verdict.approved:
            failures.append("autonomy ARM was approved on SITL")

        report["fleet"] = ctrl.fleet.snapshot()
        report["failures"] = failures
        report["result"] = "PASS" if not failures else "FAIL"
    finally:
        await ctrl.shutdown()

    (EVIDENCE / "multi_uav.json").write_text(
        json.dumps(report, indent=2, default=str), encoding="utf-8"
    )
    print(json.dumps(report, indent=2, default=str))
    return 0 if report.get("result") == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))

