"""Live PX4 SITL probe: telemetry, safety, OFFBOARD warmup, bounded flight.

PX4 streams several Mbit/s of MAVLink, so the control loop runs at 10 Hz
(PX4HAL.max_tick_dt_s = 0.1).  OFFBOARD is requested only after position
setpoints have been streamed, matching PX4's requirement.  Exits non-zero if an
expectation fails.

    /opt/ss-drone-venv/bin/python tools/sitl/px4_probe.py
"""

from __future__ import annotations

import asyncio
import json
from pathlib import Path

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.core.geo import enu_to_geodetic, geodetic_to_enu
from drone_os.core.models import (
    CommandKind,
    FlightCommand,
    PoseSetpoint,
    Vec3,
)
from drone_os.observability.audit_log import AuditLog
from drone_os.safety.authorization import autonomy_authorization, operator_authorization

EVIDENCE = Path("docs/evidence/px4_sitl")
UID = "px4-01"
DT = 0.1


async def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    audit_path = EVIDENCE / "probe_audit.jsonl"
    if audit_path.exists():
        audit_path.unlink()
    app = load_app_config("configs/default.yaml", "scenarios/px4_single.yaml")
    ctrl = SwarmController(app, audit_path=audit_path)
    assert ctrl.dt_s == DT
    report: dict = {"backend": "px4", "dt_s": DT}
    failures: list[str] = []
    cases: dict[str, dict] = {}
    max_alt = 0.0
    armed_seen = False
    rtl_seen = False

    async def run_ticks(n: int) -> None:
        for _ in range(n):
            await ctrl.tick(ctrl.time_s + DT, DT)
            await asyncio.sleep(DT)

    def command(kind, scope, target=None, speed=0.0, expires_in=None):
        now = ctrl.time_s
        auth = (
            operator_authorization("px4-probe", now)
            if scope == "operator"
            else autonomy_authorization(now)
        )
        ttl = app.safety.command_ttl_s if expires_in is None else expires_in
        return FlightCommand(
            f"px4-{kind.value}-{int(now * 1000)}",
            UID,
            kind,
            now,
            now + ttl,
            auth,
            target=target,
            speed_mps=speed,
            reason=f"px4 probe {kind.value}",
        )

    try:
        await ctrl.start()
        await run_ticks(100)  # 10 s of genuine telemetry

        uav = ctrl.fleet.uav(UID)
        geo = enu_to_geodetic(uav.position, ctrl.origin)
        back = geodetic_to_enu(geo, ctrl.origin)
        info = ctrl.hal.vehicle_info()[UID]
        report["vehicle_info"] = info
        report["telemetry"] = {
            "position_enu": uav.position.to_dict(),
            "geodetic": geo.model_dump(),
            "roundtrip_error_m": back.distance_to(uav.position),
            "battery_pct": uav.battery.pct,
            "gps_valid": info["gps_valid"],
            "satellites": info["satellites"],
            "mode": info["mode"],
            "armed": info["armed"],
            "system_id": info["system_id"],
            "heartbeats": info["message_counts"].get("HEARTBEAT", 0),
            "reconnects": info["reconnects"],
        }
        for required in ("HEARTBEAT", "GLOBAL_POSITION_INT", "GPS_RAW_INT", "ATTITUDE", "SYS_STATUS"):
            if info["message_counts"].get(required, 0) == 0:
                failures.append(f"missing MAVLink message {required}")
        if info["system_id"] != 1:
            failures.append(f"unexpected system id {info['system_id']}")
        if report["telemetry"]["roundtrip_error_m"] > 0.5:
            failures.append("WGS84/ENU round-trip error > 0.5 m")
        if info["home_enu"] is None or abs(info["home_enu"]["e"]) > 2.0:
            failures.append(f"PX4 home not aligned with mission origin: {info['home_enu']}")
        if info["reconnects"] > 0:
            failures.append("MAVLink link reconnected: controller tick too slow for PX4")

        now = ctrl.time_s
        arm_auto = command(CommandKind.ARM, "autonomy")
        v = ctrl.safety.validate_command(arm_auto, now)
        cases["unauthorized_arm"] = {"approved": v.approved, "reasons": v.reasons}
        if v.approved:
            failures.append("autonomy ARM was approved")

        expired = command(CommandKind.HOLD, "operator", expires_in=-1.0)
        v = ctrl.safety.validate_command(expired, now)
        cases["expired"] = {"approved": v.approved, "reasons": v.reasons}
        if v.approved:
            failures.append("expired command was approved")

        nan = command(CommandKind.GOTO, "operator", target=Vec3(float("nan"), 0, 20), speed=5)
        v = ctrl.safety.validate_command(nan, now)
        cases["nan"] = {"approved": v.approved, "reasons": v.reasons}
        if v.approved:
            failures.append("NaN target was approved")

        far = command(
            CommandKind.GOTO, "operator",
            target=Vec3(ctrl.fleet.geofence_radius_m + 100, 0, 20), speed=5,
        )
        v = ctrl.safety.validate_command(far, now)
        cases["geofence"] = {"approved": v.approved, "reasons": v.reasons}
        if v.approved:
            failures.append("out-of-geofence target was approved")

        arm = command(CommandKind.ARM, "operator")
        v = ctrl.safety.validate_command(arm, now)
        cases["operator_arm"] = {"approved": v.approved, "reasons": v.reasons}
        if not v.approved:
            failures.append(f"operator ARM not approved by kernel: {v.reasons}")
        else:
            ack = await ctrl.hal.send_command(arm)
            cases["operator_arm"]["ack"] = {"accepted": ack.accepted, "reason": ack.reason}
            for _ in range(80):
                await run_ticks(1)
                if ctrl.fleet.uav(UID).armed:
                    armed_seen = True
                    break
        if not armed_seen:
            failures.append("PX4 vehicle did not report armed")

        if armed_seen:
            target = ctrl.fleet.uav(UID).position + Vec3(20, 0, 15)
            sent = 0
            offboard_seen = False
            offboard_at = -1
            for i in range(240):
                await run_ticks(1)
                now = ctrl.time_s
                sp = PoseSetpoint(
                    UID, target, 5.0, now, now + 2.0,
                    operator_authorization("px4-probe", now),
                )
                verdict = ctrl.safety.validate_setpoint(sp, now)
                if verdict.approved:
                    ack = await ctrl.hal.send_setpoint(sp)
                    sent += int(ack.accepted)
                u = ctrl.fleet.uav(UID)
                max_alt = max(max_alt, u.position.z)
                if ctrl.hal.vehicle_info()[UID]["mode"].upper() == "OFFBOARD":
                    if not offboard_seen:
                        offboard_seen = True
                        offboard_at = i
                if offboard_seen and i - offboard_at >= 100:
                    break
            info = ctrl.hal.vehicle_info()[UID]
            report["offboard"] = {
                "setpoints_accepted": sent,
                "offboard_setpoints": info["offboard_setpoints"],
                "mode": info["mode"],
                "max_altitude_m": round(max_alt, 2),
                "command_acks": info["command_acks"],
            }
            if info["offboard_setpoints"] < 5:
                failures.append("OFFBOARD warmup did not receive enough setpoints")
            if max_alt < 2.0:
                failures.append(f"vehicle did not climb (max altitude {max_alt:.2f} m)")

            rtl = command(CommandKind.RTL, "operator")
            v = ctrl.safety.validate_command(rtl, ctrl.time_s)
            cases["rtl"] = {"approved": v.approved, "reasons": v.reasons}
            if v.approved:
                ack = await ctrl.hal.send_command(rtl)
                cases["rtl"]["ack"] = {"accepted": ack.accepted, "reason": ack.reason}
                for _ in range(150):
                    await run_ticks(1)
                    if "RTL" in ctrl.hal.vehicle_info()[UID]["mode"].upper():
                        rtl_seen = True
                        break
            if not rtl_seen:
                failures.append("PX4 did not enter RTL")

        report["cases"] = cases
        report["final_vehicle_info"] = ctrl.hal.vehicle_info()[UID]
        report["audit_records_before_close"] = ctrl.audit.count
    finally:
        await ctrl.shutdown()

    log = AuditLog(audit_path)
    audit_ok, audit_errors = log.verify()
    log.close()
    report["audit"] = {"ok": audit_ok, "errors": audit_errors}
    if not audit_ok:
        failures.append("audit chain verification failed")
    report["failures"] = failures
    report["result"] = "PASS" if not failures else "FAIL"
    (EVIDENCE / "probe.json").write_text(
        json.dumps(report, indent=2, default=str), encoding="utf-8"
    )
    print(json.dumps(report, indent=2, default=str))
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))
