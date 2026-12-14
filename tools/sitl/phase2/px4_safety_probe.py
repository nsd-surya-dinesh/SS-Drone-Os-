"""PX4 SITL safety validation: emergency HOLD, OFFBOARD loss, resume and RTL.

Commands are issued through the SwarmController operator interface so every one
passes the SafetyKernel. Real PX4 mode transitions and altitude are recorded.
Evidence is written to docs/evidence/phase2/safety/.

    /opt/ss-drone-venv/bin/python tools/sitl/phase2/px4_safety_probe.py
"""

from __future__ import annotations

import asyncio
import json
from pathlib import Path

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.observability.audit_log import AuditLog

EVIDENCE = Path("docs/evidence/phase2/safety")
UID = "px4-01"
DT = 0.1


async def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    audit_path = EVIDENCE / "px4_safety_audit.jsonl"
    if audit_path.exists():
        audit_path.unlink()
    app = load_app_config("configs/default.yaml", "scenarios/px4_single.yaml")
    ctrl = SwarmController(app, audit_path=audit_path)
    report: dict = {"backend": "px4"}
    failures: list[str] = []
    events: list[dict] = []

    async def ticks(n: int) -> None:
        for _ in range(n):
            await ctrl.tick(ctrl.time_s + DT, DT)
            await asyncio.sleep(DT)
            info = ctrl.hal.vehicle_info()[UID]
            events.append(
                {
                    "t_s": round(ctrl.time_s, 2),
                    "mode": info["mode"],
                    "armed": info["armed"],
                    "alt_m": round(ctrl.fleet.uav(UID).position.z, 3),
                    "offboard_losses": info["offboard_losses"],
                    "battery_pct": round(ctrl.fleet.uav(UID).battery.pct, 2),
                    "mission": ctrl.mission.status.value,
                }
            )

    try:
        await ctrl.start()
        await ticks(60)
        await ctrl.arm_all("px4-safety-probe")
        for _ in range(100):
            await ticks(1)
            if ctrl.fleet.uav(UID).armed:
                break
        for _ in range(120):
            await ticks(1)
            info = ctrl.hal.vehicle_info()[UID]
            if "OFFBOARD" in info["mode"].upper() and ctrl.fleet.uav(UID).position.z > 2.0:
                break
        if "OFFBOARD" not in ctrl.hal.vehicle_info()[UID]["mode"].upper():
            failures.append("vehicle did not enter OFFBOARD before HOLD")
        if not ctrl.fleet.uav(UID).is_airborne:
            failures.append("vehicle was not airborne before HOLD")

        results = await ctrl.emergency_hold("px4-safety-probe")
        report["hold"] = {
            "accepted": results,
            "mission_status": ctrl.mission.status.value,
        }
        if not results or not all(results):
            failures.append("emergency HOLD was not accepted")
        await ticks(20)
        after_hold = ctrl.hal.vehicle_info()[UID]
        report["hold"]["mode_after"] = after_hold["mode"]
        report["hold"]["offboard_losses"] = after_hold["offboard_losses"]
        if "OFFBOARD" in after_hold["mode"].upper():
            failures.append("vehicle remained in OFFBOARD after emergency HOLD")
        if after_hold["offboard_losses"] < 1:
            failures.append("OFFBOARD loss was not detected")

        ctrl.resume_mission(ctrl.time_s)
        reentered = False
        for _ in range(120):
            await ticks(1)
            if "OFFBOARD" in ctrl.hal.vehicle_info()[UID]["mode"].upper():
                reentered = True
                break
        report["resume"] = {
            "offboard_reentered": reentered,
            "mission_status": ctrl.mission.status.value,
        }
        if not reentered:
            failures.append("vehicle did not re-enter OFFBOARD after resume")

        for _ in range(600):
            await ticks(1)
            if ctrl.mission.status.value in ("completed", "aborted"):
                break
        for _ in range(900):
            await ticks(1)
            info = ctrl.hal.vehicle_info()[UID]
            if not info["armed"]:
                break
        report["final"] = ctrl.hal.vehicle_info()[UID]
        report["mission"] = ctrl.mission.summary()
        if ctrl.mission.status.value != "completed":
            failures.append("mission did not complete after resume")
        if report["final"]["armed"]:
            failures.append("vehicle did not disarm")
    finally:
        await ctrl.shutdown()

    log = AuditLog(audit_path)
    audit_ok, errors = log.verify()
    log.close()

    records = [json.loads(line) for line in audit_path.read_text(encoding="utf-8").splitlines()]
    approved = {
        r["payload"]["command"]["command_id"]
        for r in records
        if r["kind"] == "safety.verdict" and r["payload"].get("approved")
        and r["payload"].get("command")
    }
    acks = [r for r in records if r["kind"] in ("hal.command_ack", "hal.setpoint_ack")]
    bypasses = [
        r["payload"]["command_id"] for r in acks
        if r["payload"]["command_id"] not in approved
    ]
    report["audit"] = {
        "ok": audit_ok,
        "errors": errors,
        "acks": len(acks),
        "bypasses": bypasses,
    }
    if not audit_ok or bypasses:
        failures.append("audit chain invalid or command bypass detected")
    report["timeline"] = events[::20]
    report["failures"] = failures
    report["result"] = "PASS" if not failures else "FAIL"
    (EVIDENCE / "px4_safety.json").write_text(
        json.dumps(report, indent=2, default=str), encoding="utf-8"
    )
    print(
        json.dumps(
            {
                k: report[k]
                for k in ("result", "failures", "hold", "resume", "audit")
            },
            indent=2,
            default=str,
        )
    )
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))
