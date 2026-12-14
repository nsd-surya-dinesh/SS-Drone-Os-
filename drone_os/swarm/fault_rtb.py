"""Fault detection, return-to-base decisions and ground-state transitions.

Heartbeats are taken from the HAL (never synthesized), battery state comes from
telemetry, and every recovery action is returned as a decision that the
controller must still route through the SafetyKernel.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

from ..config import SafetyConfig
from ..core.fleet_state import FleetState
from ..core.models import FaultEvent, FaultKind, FlightMode, Severity, UAVState


@dataclass
class FaultAction:
    uav_id: str
    kind: str  # rtl | hold | land | relay_reassign
    reason: str


@dataclass
class GroundTransition:
    uav_id: str
    from_mode: FlightMode
    to_mode: FlightMode
    at_s: float


class FaultAndRTBManager:
    def __init__(
        self,
        safety: SafetyConfig,
        heartbeat_timeout_s: float = 6.0,
        startup_grace_s: float = 3.0,
        critical_battery_fraction: float = 0.10,
    ) -> None:
        self.safety = safety
        self.heartbeat_timeout_s = heartbeat_timeout_s
        self.startup_grace_s = startup_grace_s
        self.critical_battery_fraction = critical_battery_fraction
        self._active: set[tuple[str, FaultKind]] = set()
        self.events: list[FaultEvent] = []
        self._ground_modes: dict[str, FlightMode] = {}
        self.ground_transitions: list[GroundTransition] = []
        self.rtb_count = 0

    # -- detection --------------------------------------------------------

    def monitor(
        self,
        fleet: FleetState,
        hal_heartbeats: dict[str, float],
        now_s: float,
    ) -> list[FaultEvent]:
        current: set[tuple[str, FaultKind]] = set()
        for uav in fleet.uavs.values():
            uid = uav.uav_id
            hb = max(uav.last_heartbeat_s, hal_heartbeats.get(uid, -math.inf))
            age = now_s - hb if math.isfinite(hb) else math.inf
            if age > self.heartbeat_timeout_s and (
                math.isfinite(hb) or now_s > self.startup_grace_s
            ):
                kind = FaultKind.COMM_LOST if not uav.route_to_base else FaultKind.HEARTBEAT_LOST
                current.add((uid, kind))

            airborne_or_busy = uav.is_airborne or uav.assigned_poi is not None
            if airborne_or_busy and not uav.charging:
                if uav.battery.fraction <= self.critical_battery_fraction:
                    current.add((uid, FaultKind.CRITICAL_BATTERY))
                elif uav.battery.remaining_wh <= uav.reserve_wh():
                    current.add((uid, FaultKind.LOW_BATTERY))

            if uav.mode == FlightMode.FAULT:
                current.add((uid, FaultKind.AUTOPILOT_FAULT))

            if uav.spec.role.value == "relay" and any(
                (uid, k) in current
                for k in (
                    FaultKind.COMM_LOST,
                    FaultKind.HEARTBEAT_LOST,
                    FaultKind.CRITICAL_BATTERY,
                    FaultKind.AUTOPILOT_FAULT,
                )
            ):
                current.add((uid, FaultKind.RELAY_LOST))

        new_keys = current - self._active
        self._active = current
        new_events: list[FaultEvent] = []
        for uid, kind in sorted(new_keys, key=lambda k: (k[0], k[1].value)):
            uav = fleet.uavs[uid]
            severity = (
                Severity.CRITICAL
                if kind in (FaultKind.CRITICAL_BATTERY, FaultKind.AUTOPILOT_FAULT, FaultKind.COMM_LOST)
                else Severity.WARNING
            )
            detail = self._detail(uav, kind, now_s, hal_heartbeats)
            event = FaultEvent(uid, kind, severity, now_s, detail)
            new_events.append(event)
            self.events.append(event)
        return new_events

    def _detail(
        self, uav: UAVState, kind: FaultKind, now_s: float, hal_heartbeats: dict[str, float]
    ) -> str:
        if kind in (FaultKind.COMM_LOST, FaultKind.HEARTBEAT_LOST):
            hb = hal_heartbeats.get(uav.uav_id, uav.last_heartbeat_s)
            age = now_s - hb if math.isfinite(hb) else math.inf
            return f"heartbeat age {age:.1f}s, link quality {uav.link_quality:.2f}"
        if kind in (FaultKind.LOW_BATTERY, FaultKind.CRITICAL_BATTERY):
            return f"battery {uav.battery.pct:.1f}% ({uav.battery.remaining_wh:.1f} Wh)"
        if kind == FaultKind.AUTOPILOT_FAULT:
            return uav.fault_reason or "autopilot reported fault"
        if kind == FaultKind.RELAY_LOST:
            return "relay unavailable; mesh needs reassignment"
        return ""

    # -- decisions --------------------------------------------------------

    def actions(
        self, events: list[FaultEvent], fleet: FleetState, now_s: float
    ) -> list[FaultAction]:
        by_uav: dict[str, FaultAction] = {}
        priority = {"land": 4, "rtl": 3, "relay_reassign": 2, "hold": 1}
        for event in events:
            uav = fleet.uavs.get(event.uav_id)
            if uav is None:
                continue
            action: Optional[FaultAction] = None
            if event.kind == FaultKind.CRITICAL_BATTERY:
                near_base = uav.position.horizontal_distance_to(uav.home) < 30.0
                action = FaultAction(
                    uav.uav_id,
                    "land" if near_base else "rtl",
                    "critical battery",
                )
            elif event.kind == FaultKind.LOW_BATTERY:
                action = FaultAction(uav.uav_id, "rtl", "battery at reserve")
            elif event.kind in (FaultKind.COMM_LOST, FaultKind.HEARTBEAT_LOST):
                action = FaultAction(uav.uav_id, "rtl", "communication lost")
            elif event.kind == FaultKind.AUTOPILOT_FAULT:
                action = FaultAction(uav.uav_id, "hold", "autopilot fault")
            elif event.kind == FaultKind.RELAY_LOST:
                action = FaultAction(uav.uav_id, "relay_reassign", "relay lost")

            if action is None:
                continue
            existing = by_uav.get(uav.uav_id)
            if existing is None or priority[action.kind] > priority[existing.kind]:
                by_uav[uav.uav_id] = action
        actions = [by_uav[uid] for uid in sorted(by_uav)]
        if any(a.kind in ("rtl", "land") for a in actions):
            self.rtb_count += 1
        return actions

    # -- ground operations ------------------------------------------------

    def update_ground_state(self, fleet: FleetState, now_s: float) -> list[GroundTransition]:
        """Record charging/standby transitions from real telemetry modes."""
        transitions: list[GroundTransition] = []
        for uav in fleet.uavs.values():
            prev = self._ground_modes.get(uav.uav_id)
            if prev is not None and prev != uav.mode:
                if uav.mode in (FlightMode.CHARGING, FlightMode.STANDBY):
                    transition = GroundTransition(uav.uav_id, prev, uav.mode, now_s)
                    transitions.append(transition)
                    self.ground_transitions.append(transition)
            self._ground_modes[uav.uav_id] = uav.mode
        return transitions

    def summary(self) -> dict:
        by_kind: dict[str, int] = {}
        for e in self.events:
            by_kind[e.kind.value] = by_kind.get(e.kind.value, 0) + 1
        return {
            "fault_events": len(self.events),
            "by_kind": by_kind,
            "rtb_decisions": self.rtb_count,
            "ground_transitions": len(self.ground_transitions),
        }
