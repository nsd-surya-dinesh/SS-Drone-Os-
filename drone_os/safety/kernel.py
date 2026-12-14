"""SafetyKernel - the only path from a decision to an autopilot.

Every command and setpoint is validated here before transmission.  The kernel
checks authorization, expiry, freshness, finiteness, geofence, altitude,
velocity, separation, hazard volumes and battery reserve.  Emergency actions
(HOLD / RTL ALL) are also validated, with the movement-specific checks relaxed
but authorization, expiry and finiteness still enforced.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Protocol

from ..config import SafetyConfig
from ..core.fleet_state import FleetState
from ..core.models import (
    Authorization,
    AuthorizationScope,
    CommandKind,
    FlightCommand,
    PoseSetpoint,
    Severity,
    UAVState,
    Vec3,
)
from .authorization import AuthorizationPolicy


class AuditSink(Protocol):
    def append(
        self, kind: str, payload: dict, at_s: float, actor: str = "system"
    ) -> int: ...


@dataclass
class SafetyVerdict:
    approved: bool
    at_s: float
    reasons: list[str] = field(default_factory=list)
    checks: dict[str, str] = field(default_factory=dict)
    command: Optional[FlightCommand] = None
    setpoint: Optional[PoseSetpoint] = None

    def to_dict(self) -> dict:
        return {
            "approved": self.approved,
            "at_s": self.at_s,
            "reasons": self.reasons,
            "checks": self.checks,
            "command": self.command.to_dict() if self.command else None,
            "setpoint": self.setpoint.to_dict() if self.setpoint else None,
        }


@dataclass
class SafetyAlert:
    kind: str
    uav_id: str
    severity: Severity
    detail: str
    at_s: float

    @property
    def key(self) -> tuple[str, str, str]:
        return (self.kind, self.uav_id, self.detail)


_NAV_KINDS = frozenset({CommandKind.GOTO, CommandKind.TAKEOFF, CommandKind.ARM})
_MOVING_KINDS = frozenset({CommandKind.GOTO, CommandKind.TAKEOFF})


class SafetyKernel:
    def __init__(
        self,
        config: SafetyConfig,
        fleet: FleetState,
        audit: Optional[AuditSink] = None,
        hardware_backend: bool = False,
        hardware_confirmed: bool = False,
        allow_autonomous_arming: bool = False,
    ) -> None:
        self._cfg = config
        self._fleet = fleet
        self._audit = audit
        self._policy = AuthorizationPolicy(
            autonomy_enabled=config.autonomy_enabled,
            allow_autonomous_arming=allow_autonomous_arming,
            hardware_backend=hardware_backend,
            hardware_confirmed=hardware_confirmed,
        )
        self._active_alerts: set[tuple[str, str, str]] = set()

    @property
    def policy(self) -> AuthorizationPolicy:
        return self._policy

    # -- public API -------------------------------------------------------

    def validate_command(self, command: FlightCommand, now_s: float) -> SafetyVerdict:
        verdict = self._check_command(command, now_s)
        self._record(verdict)
        return verdict

    def validate_setpoint(self, setpoint: PoseSetpoint, now_s: float) -> SafetyVerdict:
        command = FlightCommand(
            command_id=setpoint.command_id or f"sp-{setpoint.uav_id}",
            uav_id=setpoint.uav_id,
            kind=CommandKind.GOTO,
            issued_at_s=setpoint.issued_at_s,
            expires_at_s=setpoint.expires_at_s,
            authorization=setpoint.authorization,
            target=setpoint.position_enu,
            speed_mps=setpoint.speed_mps,
            reason="setpoint",
        )
        verdict = self._check_command(command, now_s, is_setpoint=True)
        verdict.setpoint = setpoint
        self._record(verdict)
        return verdict

    def emergency_hold(self, now_s: float, auth: Authorization) -> list[SafetyVerdict]:
        verdicts = []
        for uav in sorted(self._fleet.airborne(), key=lambda u: u.uav_id):
            command = FlightCommand(
                command_id=f"hold-{uav.uav_id}-{int(now_s * 1000)}",
                uav_id=uav.uav_id,
                kind=CommandKind.HOLD,
                issued_at_s=now_s,
                expires_at_s=now_s + self._cfg.command_ttl_s,
                authorization=auth,
                target=uav.position,
                speed_mps=0.0,
                reason="emergency hold",
            )
            verdicts.append(self.validate_command(command, now_s))
        return verdicts

    def request_rtl_all(self, now_s: float, auth: Authorization) -> list[SafetyVerdict]:
        verdicts = []
        for uav in sorted(self._fleet.uavs.values(), key=lambda u: u.uav_id):
            if uav.mode.value in ("standby", "charging"):
                continue
            command = FlightCommand(
                command_id=f"rtl-{uav.uav_id}-{int(now_s * 1000)}",
                uav_id=uav.uav_id,
                kind=CommandKind.RTL,
                issued_at_s=now_s,
                expires_at_s=now_s + self._cfg.command_ttl_s,
                authorization=auth,
                target=uav.home,
                speed_mps=uav.spec.cruise_speed_mps,
                reason="RTL ALL request",
            )
            verdicts.append(self.validate_command(command, now_s))
        return verdicts

    def validate_visual_event(
        self, event, now_s: float, require_operator_review: bool = True
    ) -> SafetyVerdict:
        """Validate a CV-derived mission proposal.

        This does not authorize flight by itself: any resulting mission command
        still goes through :meth:`validate_command` / :meth:`validate_setpoint`.
        It only decides whether a visual event may influence task allocation.
        """
        checks: dict[str, str] = {}
        reasons: list[str] = []

        def check(name: str, ok: bool, reason: str = "") -> bool:
            checks[name] = "pass" if ok else "fail"
            if not ok:
                reasons.append(f"{name}: {reason}" if reason else name)
            return ok

        confidence = getattr(event, "confidence", float("nan"))
        capture_ts = getattr(event, "capture_timestamp", float("nan"))
        process_ts = getattr(event, "processing_timestamp", float("nan"))
        check("finite_values", all(map(math.isfinite, (confidence, capture_ts, process_ts))))
        check("confidence", 0.0 <= confidence <= 1.0, "confidence outside [0,1]")
        check("not_stale", now_s - capture_ts <= self._cfg.telemetry_stale_s,
              f"capture {now_s - capture_ts:.1f}s old")
        check("location_valid", getattr(event, "location", None) is not None,
              "no valid, timestamp-aligned telemetry location")
        review = str(getattr(getattr(event, "operator_review_status", None), "value", ""))
        check(
            "operator_review",
            not require_operator_review or review == "CONFIRMED",
            f"review status {review or 'unknown'}",
        )
        source = str(getattr(getattr(event, "source_type", None), "value", ""))
        check("source_type_known", source in ("RECORDED_VIDEO", "PHYSICAL_CAMERA", "SIMULATED"),
              f"unknown source {source}")

        verdict = SafetyVerdict(
            approved=not reasons, at_s=now_s, reasons=reasons, checks=checks
        )
        self._append_audit(
            "safety.visual_event_verdict",
            {"event_id": getattr(event, "event_id", ""), "verdict": verdict.to_dict()},
            now_s,
            actor="safety-kernel",
        )
        return verdict

    def monitor(self, now_s: float) -> list[SafetyAlert]:
        """Detect active constraint violations; returns only newly raised alerts."""
        alerts: list[SafetyAlert] = []
        cfg = self._cfg
        for uav in sorted(self._fleet.uavs.values(), key=lambda u: u.uav_id):
            if not uav.is_airborne:
                continue
            if now_s - uav.last_telemetry_s > cfg.telemetry_stale_s:
                alerts.append(
                    SafetyAlert(
                        "telemetry_stale", uav.uav_id, Severity.CRITICAL,
                        f"no telemetry for {now_s - uav.last_telemetry_s:.1f}s",
                        now_s,
                    )
                )
            if not self._fleet.inside_geofence(uav.position):
                alerts.append(
                    SafetyAlert(
                        "geofence_breach", uav.uav_id, Severity.CRITICAL,
                        f"position {uav.position.to_dict()} outside geofence",
                        now_s,
                    )
                )
            if uav.position.z > min(cfg.max_altitude_m, uav.spec.max_altitude_m) + 0.5:
                alerts.append(
                    SafetyAlert(
                        "altitude_breach", uav.uav_id, Severity.CRITICAL,
                        f"altitude {uav.position.z:.1f} m above limit",
                        now_s,
                    )
                )
            if uav.battery.remaining_wh <= uav.reserve_wh():
                alerts.append(
                    SafetyAlert(
                        "battery_reserve", uav.uav_id, Severity.WARNING,
                        f"{uav.battery.pct:.1f}% at/below reserve",
                        now_s,
                    )
                )

        airborne = [u for u in self._fleet.uavs.values() if u.is_airborne]
        for i in range(len(airborne)):
            for j in range(i + 1, len(airborne)):
                a, b = airborne[i], airborne[j]
                dist = a.position.distance_to(b.position)
                if dist < cfg.min_separation_m:
                    alerts.append(
                        SafetyAlert(
                            "separation_breach", f"{a.uav_id},{b.uav_id}", Severity.CRITICAL,
                            f"{dist:.2f} m < {cfg.min_separation_m:.1f} m",
                            now_s,
                        )
                    )

        current = {a.key for a in alerts}
        new_alerts = [a for a in alerts if a.key not in self._active_alerts]
        self._active_alerts = current
        for alert in new_alerts:
            self._append_audit(
                "safety.alert",
                {
                    "kind": alert.kind,
                    "uav_id": alert.uav_id,
                    "severity": alert.severity.value,
                    "detail": alert.detail,
                },
                now_s,
                actor="safety-kernel",
            )
        return new_alerts

    # -- validation -------------------------------------------------------

    def _check_command(
        self, command: FlightCommand, now_s: float, is_setpoint: bool = False
    ) -> SafetyVerdict:
        checks: dict[str, str] = {}
        reasons: list[str] = []
        uav = self._fleet.uavs.get(command.uav_id)

        def check(name: str, ok: bool, reason: str = "", applicable: bool = True) -> bool:
            if not applicable:
                checks[name] = "skipped"
                return True
            checks[name] = "pass" if ok else "fail"
            if not ok:
                reasons.append(f"{name}: {reason}" if reason else name)
            return ok

        check("uav_exists", uav is not None, f"unknown UAV {command.uav_id}")
        if uav is None:
            return SafetyVerdict(False, now_s, reasons, checks, command=command)

        # Authorization must be current and allowed for this command kind.
        auth = command.authorization
        check(
            "authorization",
            auth.valid_at(now_s) and self._policy.allowed(command.kind, auth.scope),
            f"scope {auth.scope.value} not allowed for {command.kind.value}",
        )
        check(
            "not_expired",
            not command.is_expired(now_s) and command.expires_at_s > command.issued_at_s,
            f"command expired at {command.expires_at_s:.1f}s (now {now_s:.1f}s)",
        )
        target = command.target
        check(
            "finite",
            (target is None or target.is_finite())
            and math.isfinite(command.speed_mps),
            "target or speed is NaN/Inf",
        )
        check(
            "telemetry_fresh",
            now_s - uav.last_telemetry_s <= self._cfg.telemetry_stale_s,
            f"last telemetry {now_s - uav.last_telemetry_s:.1f}s ago",
            applicable=command.kind in _NAV_KINDS,
        )
        check(
            "armed_state",
            self._armed_state_ok(uav, command),
            self._armed_state_reason(uav, command),
        )

        moving = command.kind in _MOVING_KINDS
        if target is not None:
            max_alt = min(self._cfg.max_altitude_m, uav.spec.max_altitude_m)
            check(
                "altitude_limits",
                self._cfg.min_altitude_m <= target.z <= max_alt,
                f"target altitude {target.z:.1f} m outside "
                f"[{self._cfg.min_altitude_m:.1f}, {max_alt:.1f}]",
                applicable=moving,
            )
            check(
                "geofence",
                self._fleet.inside_geofence(target),
                f"target {target.to_dict()} outside {self._cfg.geofence_radius_m:.0f} m geofence",
                applicable=moving,
            )
            hazard = self._fleet.hazard_containing(target)
            check(
                "hazard_volume",
                hazard is None,
                f"target inside hazard {hazard.id if hazard else ''}",
                applicable=moving,
            )
        max_speed = min(self._cfg.max_speed_mps, uav.spec.max_speed_mps)
        check(
            "velocity_limit",
            math.isfinite(command.speed_mps)
            and 0.0 <= command.speed_mps <= max_speed,
            f"speed {command.speed_mps:.1f} m/s > limit {max_speed:.1f}",
            applicable=command.kind in (CommandKind.GOTO, CommandKind.TAKEOFF)
            or is_setpoint,
        )
        if target is not None and command.kind in _MOVING_KINDS:
            nearest = self._nearest_other(uav, target)
            check(
                "separation",
                nearest is None or nearest[1] >= self._cfg.min_separation_m,
                f"target {nearest[1]:.1f} m from {nearest[0]} "
                f"(min {self._cfg.min_separation_m:.1f} m)" if nearest else "",
            )
            estimated_return = uav.battery_model.estimate_return_wh(target, uav.home)
            reserve = max(uav.spec.reserve_fraction, self._cfg.battery_reserve_fraction) * uav.spec.capacity_wh
            check(
                "battery_reserve",
                uav.battery.remaining_wh - estimated_return >= reserve,
                f"remaining {uav.battery.remaining_wh:.1f} Wh - return "
                f"{estimated_return:.1f} Wh < reserve {reserve:.1f} Wh",
            )
        else:
            checks["separation"] = "skipped"
            checks["battery_reserve"] = "skipped"

        return SafetyVerdict(
            approved=not reasons,
            at_s=now_s,
            reasons=reasons,
            checks=checks,
            command=command,
        )

    def _armed_state_ok(self, uav: UAVState, command: FlightCommand) -> bool:
        if command.kind == CommandKind.ARM:
            return not uav.armed and uav.position.z <= uav.home.z + 1.0
        if command.kind == CommandKind.DISARM:
            return not uav.is_airborne and uav.position.z <= uav.home.z + 1.0
        if command.kind in (CommandKind.TAKEOFF, CommandKind.GOTO):
            return uav.armed
        return True

    def _armed_state_reason(self, uav: UAVState, command: FlightCommand) -> str:
        if command.kind == CommandKind.ARM:
            return "already armed or not on ground"
        if command.kind == CommandKind.DISARM:
            return "refusing disarm while airborne"
        if command.kind in (CommandKind.TAKEOFF, CommandKind.GOTO):
            return "UAV is not armed"
        return ""

    def _nearest_other(self, uav: UAVState, target: Vec3) -> Optional[tuple[str, float]]:
        best: Optional[tuple[str, float]] = None
        for other in self._fleet.uavs.values():
            if other.uav_id == uav.uav_id or not other.is_airborne:
                continue
            dist = target.distance_to(other.position)
            if best is None or dist < best[1]:
                best = (other.uav_id, dist)
        return best

    # -- audit ------------------------------------------------------------

    def _record(self, verdict: SafetyVerdict) -> None:
        self._append_audit(
            "safety.verdict",
            verdict.to_dict(),
            verdict.at_s,
            actor="safety-kernel",
        )

    def _append_audit(self, kind: str, payload: dict, at_s: float, actor: str) -> None:
        if self._audit is not None:
            self._audit.append(kind, payload, at_s, actor=actor)
