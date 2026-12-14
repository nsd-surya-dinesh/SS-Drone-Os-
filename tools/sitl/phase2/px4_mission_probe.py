"""Mission-driven PX4 SITL flight validation (Phase 2).

Uses the same SwarmController mission interface as every other backend: the
task allocator assigns a PoI, the path planner produces waypoints, the
SafetyKernel validates setpoints, and the HAL streams them to PX4.  The operator
arms explicitly; the mission completes, finalizes with RTL, lands and disarms.
All thresholds are measured from genuine PX4 MAVLink telemetry.

    /opt/ss-drone-venv/bin/python tools/sitl/phase2/px4_mission_probe.py
"""

from __future__ import annotations

import asyncio
import json
import time
from pathlib import Path

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.core.geo import enu_to_geodetic, geodetic_to_enu
from drone_os.core.models import (
    AuthorizationScope,
    CommandKind,
    FlightCommand,
    PoseSetpoint,
    Vec3,
)
from drone_os.observability.audit_log import AuditLog
from drone_os.safety.authorization import autonomy_authorization, operator_authorization

EVIDENCE = Path("docs/evidence/phase2/px4")
UID = "px4-01"
DT = 0.1


async def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    audit_path = EVIDENCE / "mission_audit.jsonl"
    if audit_path.exists():
        audit_path.unlink()
    app = load_app_config("configs/default.yaml", "scenarios/px4_single.yaml")
    ctrl = SwarmController(app, audit_path=audit_path)
    report: dict = {
        "backend": "px4",
        "controller_dt_s": ctrl.dt_s,
        "mission_id": app.mission.id if app.mission else None,
    }
    failures: list[str] = []
    timeline: list[dict] = []
    cases: dict[str, dict] = {}
    max_alt = 0.0
    started = time.time()
    armed_at = None
    offboard_at = None
    rtl_at = None
    landed_at = None

    async def ticks(n: int) -> None:
        for _ in range(n):
            await ctrl.tick(ctrl.time_s + DT, DT)
            await asyncio.sleep(DT)
            uav = ctrl.fleet.uav(UID)
            max_alt_local = uav.position.z
            nonlocal max_alt
            max_alt = max(max_alt, max_alt_local)
            info = ctrl.hal.vehicle_info()[UID]
            mode = info["mode"]
            if (
                not timeline
                or abs(timeline[-1]["t_s"] - ctrl.time_s) >= 1.0
                or timeline[-1]["mode"] != mode
                or timeline[-1]["armed"] != info["armed"]
            ):
                timeline.append(
                    {
                        "t_s": round(ctrl.time_s, 2),
                        "mode": mode,
                        "armed": info["armed"],
                        "alt_m": round(uav.position.z, 3),
                        "battery_pct": round(uav.battery.pct, 2),
                        "gps": info["gps_valid"],
                        "sats": info["satellites"],
                        "offboard_setpoints": info["offboard_setpoints"],
                        "assigned_poi": uav.assigned_poi,
                        "mission": ctrl.mission.status.value,
                    }
                )

    try:
        await ctrl.start()
        await ticks(60)  # 6 s: estimator and position validity

        uav = ctrl.fleet.uav(UID)
        geo = enu_to_geodetic(uav.position, ctrl.origin)
        back = geodetic_to_enu(geo, ctrl.origin)
        info = ctrl.hal.vehicle_info()[UID]
        report["preflight"] = {
            "system_id": info["system_id"],
            "component_id": info["component_id"],
            "autopilot": info["autopilot"],
            "firmware": info["firmware"],
            "home_enu": info["home_enu"],
            "gps_valid": info["gps_valid"],
            "satellites": info["satellites"],
            "position_enu": uav.position.to_dict(),
            "geodetic": geo.model_dump(),
            "roundtrip_error_m": back.distance_to(uav.position),
            "heartbeats": info["message_counts"].get("HEARTBEAT", 0),
            "armed": info["armed"],
        }
        for message in ("HEARTBEAT", "GLOBAL_POSITION_INT", "GPS_RAW_INT", "ATTITUDE", "SYS_STATUS"):
            if info["message_counts"].get(message, 0) == 0:
                failures.append(f"missing MAVLink message {message}")
        if info["system_id"] != 1:
            failures.append(f"unexpected system id {info['system_id']}")
        if back.distance_to(uav.position) > 0.5:
            failures.append("WGS84/ENU round-trip error > 0.5 m")
        if info["home_enu"] is None or abs(info["home_enu"]["e"]) > 2.0:
            failures.append("PX4 home not aligned with mission origin")

        # SafetyKernel cases, all before arming.
        now = ctrl.time_s
        unauthorized_arm = FlightCommand(
            "px4-unauth-arm", UID, CommandKind.ARM, now, now + 3.0,
            autonomy_authorization(now), speed_mps=0.0,
        )
        v = ctrl.safety.validate_command(unauthorized_arm, now)
        cases["unauthorized_arm"] = {"approved": v.approved, "reasons": v.reasons}
        if v.approved:
            failures.append("autonomy ARM was approved")

        expired = FlightCommand(
            "px4-expired", UID, CommandKind.HOLD, now, now - 1.0,
            operator_authorization("px4-probe", now), speed_mps=0.0,
        )
        v = ctrl.safety.validate_command(expired, now)
        cases["expired"] = {"approved": v.approved, "reasons": v.reasons}
        if v.approved:
            failures.append("expired command was approved")

        nan = FlightCommand(
            "px4-nan", UID, CommandKind.GOTO, now, now + 3.0,
            operator_authorization("px4-probe", now),
            target=Vec3(float("nan"), 0, 20), speed_mps=5,
        )
        v = ctrl.safety.validate_command(nan, now)
        cases["nan"] = {"approved": v.approved, "reasons": v.reasons}
        if v.approved:
            failures.append("NaN target was approved")

        far = FlightCommand(
            "px4-far", UID, CommandKind.GOTO, now, now + 3.0,
            operator_authorization("px4-probe", now),
            target=Vec3(ctrl.fleet.geofence_radius_m + 100, 0, 20), speed_mps=5,
        )
        v = ctrl.safety.validate_command(far, now)
        cases["geofence"] = {"approved": v.approved, "reasons": v.reasons}
        if v.approved:
            failures.append("out-of-geofence target was approved")

        # Explicit authorized arming through the normal operator path.
        arm_results = await ctrl.arm_all("px4-mission-probe")
        cases["operator_arm"] = {"results": arm_results}
        if not any(arm_results):
            failures.append(f"operator ARM not sent: {arm_results}")

        for _ in range(100):
            await ticks(1)
            if ctrl.fleet.uav(UID).armed:
                armed_at = ctrl.time_s
                break
        if armed_at is None:
            failures.append("PX4 did not report armed")
        report["armed_at_s"] = armed_at

        # Mission-driven flight: allocator -> planner -> SafetyKernel -> HAL.
        for _ in range(600):  # up to 60 s of flight
            await ticks(1)
            info = ctrl.hal.vehicle_info()[UID]
            if offboard_at is None and "OFFBOARD" in info["mode"].upper():
                offboard_at = ctrl.time_s
            if rtl_at is None and "RTL" in info["mode"].upper():
                rtl_at = ctrl.time_s
            if ctrl.mission.status.value in ("completed", "aborted"):
                break
        report["offboard_at_s"] = offboard_at
        if offboard_at is None:
            failures.append("PX4 never entered OFFBOARD")
        if max_alt < 5.0:
            failures.append(f"no measurable climb (max {max_alt:.2f} m)")
        report["mission"] = ctrl.mission.summary()

        # Wait for RTL -> landing -> disarm.
        for _ in range(600):
            await ticks(1)
            info = ctrl.hal.vehicle_info()[UID]
            if rtl_at is None and "RTL" in info["mode"].upper():
                rtl_at = ctrl.time_s
            if not info["armed"] and ctrl.mission.status.value in ("completed", "aborted"):
                landed_at = ctrl.time_s
                break
        report["rtl_at_s"] = rtl_at
        if rtl_at is None:
            failures.append("PX4 did not enter RTL")
        if landed_at is None:
            failures.append("PX4 did not land/disarm")

        final_info = ctrl.hal.vehicle_info()[UID]
        report["final"] = {
            "mode": final_info["mode"],
            "armed": final_info["armed"],
            "landed_state": final_info["landed_state"],
            "altitude_m": round(ctrl.fleet.uav(UID).position.z, 3),
            "battery_pct": round(ctrl.fleet.uav(UID).battery.pct, 2),
            "mode_transitions": final_info["mode_transitions"],
            "ack_records": final_info["ack_records"][-40:],
            "offboard_setpoints": final_info["offboard_setpoints"],
            "offboard_losses": final_info["offboard_losses"],
            "command_acks": final_info["command_acks"],
            "reconnects": final_info["reconnects"],
        }
        report["max_altitude_m"] = round(max_alt, 3)
        report["cases"] = cases
        report["metrics"] = ctrl.metrics.to_dict()
    finally:
        await ctrl.shutdown()

    log = AuditLog(audit_path)
    audit_ok, audit_errors = log.verify()
    log.close()
    report["audit"] = {"ok": audit_ok, "errors": audit_errors}
    if not audit_ok:
        failures.append("audit chain verification failed")
    report["timeline"] = timeline
    report["failures"] = failures
    report["wall_time_s"] = round(time.time() - started, 2)
    report["result"] = "PASS" if not failures else "FAIL"
    (EVIDENCE / "px4_mission.json").write_text(
        json.dumps(report, indent=2, default=str), encoding="utf-8"
    )
    print(
        json.dumps(
            {
                k: report[k]
                for k in ("result", "failures", "preflight", "armed_at_s",
                          "offboard_at_s", "rtl_at_s", "max_altitude_m", "mission")
            },
            indent=2,
            default=str,
        )
    )
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))
