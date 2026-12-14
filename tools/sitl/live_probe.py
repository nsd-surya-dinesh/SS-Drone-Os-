"""Live ArduPilot SITL validation probe.

Connects the real SwarmController stack to a running ArduCopter SITL instance,
records genuine telemetry and firmware identity, validates coordinate
conversions against the actual vehicle position, and exercises the SafetyKernel
with safe and unsafe commands.  Exits non-zero if an expectation fails.

    /opt/ss-drone-venv/bin/python tools/sitl/live_probe.py
"""

from __future__ import annotations

import asyncio
import json
import os
from dataclasses import replace
from pathlib import Path

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.core.geo import enu_to_geodetic, enu_to_ned, geodetic_to_enu, ned_to_enu
from drone_os.core.models import (
    Authorization,
    AuthorizationScope,
    CommandKind,
    FlightCommand,
    PoseSetpoint,
    Vec3,
)
from drone_os.safety.authorization import autonomy_authorization, operator_authorization

EVIDENCE = Path(os.environ.get("SS_EVIDENCE_DIR", "docs/evidence/ardupilot_sitl"))
REQUIRED_MESSAGES = (
    "HEARTBEAT",
    "GLOBAL_POSITION_INT",
    "GPS_RAW_INT",
    "ATTITUDE",
    "SYS_STATUS",
)


class Probe:
    def __init__(self, ctrl: SwarmController) -> None:
        self.ctrl = ctrl
        self.cases: dict[str, dict] = {}
        self.failures: list[str] = []

    def command(
        self,
        kind: CommandKind,
        scope: AuthorizationScope | str,
        target: Vec3 | None = None,
        speed: float = 0.0,
        expires_in: float | None = None,
        auth_expires_in: float | None = None,
    ) -> FlightCommand:
        now = self.ctrl.time_s
        if scope == "operator":
            auth = operator_authorization("sitl-probe", now)
        elif scope == AuthorizationScope.OPERATOR:
            auth = operator_authorization("sitl-probe", now)
        elif scope == AuthorizationScope.NONE:
            auth = Authorization(scope=AuthorizationScope.NONE)
        else:
            auth = autonomy_authorization(now)
        if auth_expires_in is not None:
            auth = replace(auth, expires_at_s=now + auth_expires_in)
        ttl = self.ctrl.app.safety.command_ttl_s if expires_in is None else expires_in
        return FlightCommand(
            command_id=f"probe-{kind.value}-{len(self.cases)}-{int(now * 1000)}",
            uav_id="sitl-01",
            kind=kind,
            issued_at_s=now,
            expires_at_s=now + ttl,
            authorization=auth,
            target=target,
            speed_mps=speed,
            reason=f"sitl probe {kind.value}",
        )

    async def check_command(
        self,
        name: str,
        command: FlightCommand,
        at_s: float | None = None,
        send: bool = False,
        expect_approved: bool | None = None,
        expect_reason: str | None = None,
    ) -> dict:
        now = self.ctrl.time_s if at_s is None else at_s
        verdict = self.ctrl.safety.validate_command(command, now)
        entry: dict = {
            "approved": verdict.approved,
            "reasons": verdict.reasons,
            "checks": verdict.checks,
        }
        if send and verdict.approved:
            ack = await self.ctrl.hal.send_command(command)
            entry["ack"] = {"accepted": ack.accepted, "reason": ack.reason}
        self.cases[name] = entry
        if expect_approved is not None and verdict.approved != expect_approved:
            self.failures.append(f"{name}: approved={verdict.approved}, expected {expect_approved}")
        if expect_reason is not None and not any(
            r.startswith(expect_reason) for r in verdict.reasons
        ):
            self.failures.append(f"{name}: missing reason {expect_reason} in {verdict.reasons}")
        return entry

    async def check_setpoint(self, name: str) -> dict:
        now = self.ctrl.time_s
        sp = PoseSetpoint(
            uav_id="sitl-01",
            position_enu=Vec3(50, 0, 30),
            speed_mps=8.0,
            issued_at_s=now - 10,
            expires_at_s=now - 5,
            authorization=operator_authorization("sitl-probe", now),
            command_id="probe-expired-setpoint",
        )
        verdict = self.ctrl.safety.validate_setpoint(sp, now)
        self.cases[name] = {
            "approved": verdict.approved,
            "reasons": verdict.reasons,
            "checks": verdict.checks,
        }
        if verdict.approved:
            self.failures.append(f"{name}: expired setpoint was approved")
        if not any(r.startswith("not_expired") for r in verdict.reasons):
            self.failures.append(f"{name}: missing not_expired reason")
        return self.cases[name]


async def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    app = load_app_config("configs/default.yaml", "scenarios/sitl_single.yaml")
    ctrl = SwarmController(app, audit_path=EVIDENCE / "audit.jsonl")
    report: dict = {"backend": app.backend.type}
    samples: list[dict] = []
    try:
        await ctrl.start()
        probe = Probe(ctrl)
        for t in range(1, 16):
            await ctrl.tick(float(t), 1.0)
            await asyncio.sleep(1.0)  # real SITL runs in real time
            uav = ctrl.fleet.uav("sitl-01")
            samples.append(
                {
                    "t_s": t,
                    "position_enu": uav.position.to_dict(),
                    "battery_pct": round(uav.battery.pct, 2),
                    "mode": uav.mode.value,
                    "armed": uav.armed,
                    "link_quality": round(uav.link_quality, 3),
                }
            )
        report["telemetry_samples"] = samples

        uav = ctrl.fleet.uav("sitl-01")
        geo = enu_to_geodetic(uav.position, ctrl.origin)
        back = geodetic_to_enu(geo, ctrl.origin)
        ned = enu_to_ned(uav.position)
        enu_again = ned_to_enu(ned)
        report["telemetry"] = {
            "position_enu": uav.position.to_dict(),
            "geodetic": geo.model_dump(),
            "roundtrip_error_m": back.distance_to(uav.position),
            "ned": {"n": ned.x, "e": ned.y, "d": ned.z},
            "ned_roundtrip_error_m": enu_again.distance_to(uav.position),
            "altitude_enu_m": uav.position.z,
            "battery_pct": uav.battery.pct,
            "armed": uav.armed,
            "mode": uav.mode.value,
            "last_telemetry_s": uav.last_telemetry_s,
            "last_heartbeat_s": uav.last_heartbeat_s,
        }
        if report["telemetry"]["roundtrip_error_m"] > 0.5:
            probe.failures.append("WGS84/ENU round-trip error exceeds 0.5 m")
        if report["telemetry"]["ned_roundtrip_error_m"] > 1e-9:
            probe.failures.append("ENU/NED round-trip error exceeds 1e-9 m")

        info = ctrl.hal.vehicle_info()["sitl-01"]
        report["vehicle_info"] = info
        report["message_coverage"] = info.get("message_counts", {})
        for message in REQUIRED_MESSAGES:
            if report["message_coverage"].get(message, 0) == 0:
                probe.failures.append(f"required MAVLink message not received: {message}")
        if info["system_id"] <= 0:
            probe.failures.append("invalid MAVLink system id")
        if info["armed"]:
            probe.failures.append("SITL vehicle unexpectedly armed")
        if not info["gps_valid"]:
            probe.failures.append("GPS not valid in SITL telemetry")

        now = ctrl.time_s
        # A safe, non-flight command that is still mediated by the SafetyKernel.
        await probe.check_command(
            "safe_hold_authorized",
            probe.command(CommandKind.HOLD, "operator"),
            send=True,
            expect_approved=True,
        )
        for _ in range(3):
            await ctrl.tick(ctrl.time_s + 1.0, 1.0)
            await asyncio.sleep(1.0)
        report["mode_after_hold"] = ctrl.hal.vehicle_info()["sitl-01"]["mode"]

        await probe.check_command(
            "expired_command",
            probe.command(CommandKind.HOLD, "operator", expires_in=-1.0),
            expect_approved=False,
            expect_reason="not_expired",
        )
        await probe.check_command(
            "expired_authorization",
            probe.command(CommandKind.HOLD, "operator", auth_expires_in=-1.0),
            expect_approved=False,
            expect_reason="authorization",
        )
        await probe.check_command(
            "unauthorized_mode_change",
            probe.command(CommandKind.HOLD, AuthorizationScope.NONE),
            expect_approved=False,
            expect_reason="authorization",
        )
        await probe.check_command(
            "nan_target",
            probe.command(CommandKind.GOTO, "operator", target=Vec3(float("nan"), 0, 30), speed=8),
            expect_approved=False,
            expect_reason="finite",
        )
        await probe.check_command(
            "inf_target",
            probe.command(CommandKind.GOTO, "operator", target=Vec3(float("inf"), 0, 30), speed=8),
            expect_approved=False,
            expect_reason="finite",
        )
        await probe.check_command(
            "geofence_violation",
            probe.command(
                CommandKind.GOTO, "operator",
                target=Vec3(ctrl.fleet.geofence_radius_m + 500, 0, 30), speed=8,
            ),
            expect_approved=False,
            expect_reason="geofence",
        )
        await probe.check_command(
            "altitude_violation",
            probe.command(CommandKind.GOTO, "operator", target=Vec3(50, 0, 300), speed=8),
            expect_approved=False,
            expect_reason="altitude_limits",
        )
        await probe.check_command(
            "speed_violation",
            probe.command(CommandKind.GOTO, "operator", target=Vec3(50, 0, 30), speed=99),
            expect_approved=False,
            expect_reason="velocity_limit",
        )
        await probe.check_command(
            "stale_telemetry",
            probe.command(CommandKind.GOTO, "operator", target=Vec3(50, 0, 30), speed=8, expires_in=120),
            at_s=now + app.safety.telemetry_stale_s + 10,
            expect_approved=False,
            expect_reason="telemetry_fresh",
        )
        await probe.check_command(
            "unauthorized_arming_autonomy",
            probe.command(CommandKind.ARM, "autonomy"),
            expect_approved=False,
            expect_reason="authorization",
        )
        await probe.check_command(
            "operator_arming_refused_by_hal",
            probe.command(CommandKind.ARM, "operator"),
            send=True,
            expect_approved=True,
        )
        if probe.cases["operator_arming_refused_by_hal"].get("ack", {}).get("accepted"):
            probe.failures.append("HAL accepted an ARM command while allow_arming=false")
        await probe.check_setpoint("expired_setpoint")

        # These checks need an airborne vehicle or a depleted battery; with a
        # disarmed SITL they cannot be exercised without fabricating telemetry.
        report["not_live_testable"] = {
            "separation": "requires two airborne vehicles",
            "battery_reserve": "requires a depleted airborne battery",
            "note": "both are covered by tests/unit/test_safety.py",
        }

        report["mesh"] = ctrl.mesh.summary()
        report["faults"] = ctrl.faults.summary()
        report["setpoint_refresh_s"] = ctrl.hal.setpoint_refresh_s
        report["cases"] = probe.cases
        report["failures"] = probe.failures
        report["result"] = "PASS" if not probe.failures else "FAIL"
    finally:
        await ctrl.shutdown()

    (EVIDENCE / "live_probe.json").write_text(
        json.dumps(report, indent=2, default=str), encoding="utf-8"
    )
    print(json.dumps(report, indent=2, default=str))
    return 0 if report.get("result") == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))

