"""Real-time fleet metrics.

Every KPI is derived from measured events (packet tracker, telemetry, command
acks).  When no evidence exists for a KPI the field is ``None`` - it is never
filled with a plausible-looking number.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Optional

from ..core.fleet_state import FleetState


@dataclass
class MetricsSnapshot:
    time_s: float = 0.0
    coverage_pct: Optional[float] = None
    mission_completion_pct: Optional[float] = None
    packet_delivery_ratio: Optional[float] = None
    e2e_latency_mean_s: Optional[float] = None
    e2e_latency_p95_s: Optional[float] = None
    min_uav_separation_m: Optional[float] = None
    current_min_separation_m: Optional[float] = None
    battery_consumed_wh: float = 0.0
    relay_recovery_time_s: Optional[float] = None
    observations: int = 0
    fault_events: int = 0
    commands_sent: int = 0
    commands_rejected: int = 0
    commands_deferred: int = 0
    packets_sent: int = 0
    packets_delivered: int = 0
    packets_queued: int = 0
    active_uavs: int = 0
    airborne_uavs: int = 0

    def to_dict(self) -> dict[str, Any]:
        return {
            "time_s": round(self.time_s, 3),
            "coverage_pct": self.coverage_pct,
            "mission_completion_pct": self.mission_completion_pct,
            "packet_delivery_ratio": self.packet_delivery_ratio,
            "e2e_latency_mean_s": self.e2e_latency_mean_s,
            "e2e_latency_p95_s": self.e2e_latency_p95_s,
            "min_uav_separation_m": self.min_uav_separation_m,
            "current_min_separation_m": self.current_min_separation_m,
            "battery_consumed_wh": round(self.battery_consumed_wh, 3),
            "relay_recovery_time_s": self.relay_recovery_time_s,
            "observations": self.observations,
            "fault_events": self.fault_events,
            "commands_sent": self.commands_sent,
            "commands_rejected": self.commands_rejected,
            "commands_deferred": self.commands_deferred,
            "packets_sent": self.packets_sent,
            "packets_delivered": self.packets_delivered,
            "packets_queued": self.packets_queued,
            "active_uavs": self.active_uavs,
            "airborne_uavs": self.airborne_uavs,
        }


class MetricsCollector:
    def __init__(self) -> None:
        self._snapshot = MetricsSnapshot()
        self._min_separation: Optional[float] = None
        self.history: list[MetricsSnapshot] = []
        self.commands_sent = 0
        self.commands_rejected = 0
        self.commands_deferred = 0

    def record_command(self, sent: bool = False, rejected: bool = False, deferred: bool = False) -> None:
        self.commands_sent += int(sent)
        self.commands_rejected += int(rejected)
        self.commands_deferred += int(deferred)

    def observe(
        self,
        now_s: float,
        fleet: FleetState,
        coverage_pct: Optional[float],
        completion_pct: Optional[float],
        mesh_summary: dict[str, Any],
        relay_recovery_s: Optional[float],
        observations: int,
        fault_events: int,
    ) -> MetricsSnapshot:
        current_sep = fleet.min_pairwise_separation()
        if current_sep is not None:
            self._min_separation = (
                current_sep
                if self._min_separation is None
                else min(self._min_separation, current_sep)
            )
        latency = mesh_summary.get("latency") or {}
        pdr = mesh_summary.get("pdr")
        snap = MetricsSnapshot(
            time_s=now_s,
            coverage_pct=None if coverage_pct is None else round(coverage_pct, 2),
            mission_completion_pct=None if completion_pct is None else round(completion_pct, 2),
            packet_delivery_ratio=None if pdr is None else round(float(pdr), 4),
            e2e_latency_mean_s=latency.get("mean_s"),
            e2e_latency_p95_s=latency.get("p95_s"),
            min_uav_separation_m=None if self._min_separation is None else round(self._min_separation, 2),
            current_min_separation_m=None if current_sep is None else round(current_sep, 2),
            battery_consumed_wh=fleet.battery_consumed_wh(),
            relay_recovery_time_s=relay_recovery_s,
            observations=observations,
            fault_events=fault_events,
            commands_sent=self.commands_sent,
            commands_rejected=self.commands_rejected,
            commands_deferred=self.commands_deferred,
            packets_sent=int(mesh_summary.get("unique_sent", 0)),
            packets_delivered=int(mesh_summary.get("delivered", 0)),
            packets_queued=int(mesh_summary.get("queued_packets", 0)),
            active_uavs=len(fleet.uavs),
            airborne_uavs=len(fleet.airborne()),
        )
        self._snapshot = snap
        self.history.append(snap)
        return snap

    def snapshot(self) -> MetricsSnapshot:
        return self._snapshot

    def to_dict(self) -> dict[str, Any]:
        snap = self._snapshot
        return {
            **snap.to_dict(),
            "samples": len(self.history),
            "min_uav_separation_over_mission_m": snap.min_uav_separation_m,
        }
