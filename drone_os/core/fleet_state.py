"""The single authoritative fleet state.

There is exactly one :class:`FleetState` per controller.  Every component
(allocator, planner, mesh, safety, metrics) reads from it or receives an
immutable view; only the controller's telemetry-ingestion path writes to it.
The class is intentionally not thread-safe: the control loop is the single
writer and runs on one asyncio task.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Optional

from .geo import geodetic_to_enu
from .models import (
    FlightMode,
    GeoPoint,
    HazardZone,
    PoI,
    TelemetryFrame,
    UAVSpec,
    UAVState,
    Vec3,
)

_INACTIVE_MODES = frozenset({FlightMode.FAULT})


@dataclass
class FleetState:
    origin: GeoPoint
    base_enu: Vec3
    uavs: dict[str, UAVState] = field(default_factory=dict)
    pois: dict[str, PoI] = field(default_factory=dict)
    poi_positions: dict[str, Vec3] = field(default_factory=dict)
    hazards: dict[str, HazardZone] = field(default_factory=dict)
    hazard_centers: dict[str, Vec3] = field(default_factory=dict)
    initial_battery_wh: dict[str, float] = field(default_factory=dict)
    geofence_radius_m: float = 3000.0
    max_altitude_m: float = 120.0
    min_separation_m: float = 12.0
    last_update_s: float = 0.0

    # -- construction -----------------------------------------------------

    def add_uav(self, spec: UAVSpec, home: Vec3) -> UAVState:
        if spec.id in self.uavs:
            raise ValueError(f"duplicate UAV id: {spec.id}")
        state = UAVState.create(spec, home)
        self.uavs[spec.id] = state
        self.initial_battery_wh[spec.id] = state.battery.remaining_wh
        return state

    def add_poi(self, poi: PoI) -> Vec3:
        pos = geodetic_to_enu(poi.location, self.origin)
        self.pois[poi.id] = poi
        self.poi_positions[poi.id] = pos
        return pos

    def add_hazard(self, hazard: HazardZone) -> Vec3:
        pos = geodetic_to_enu(hazard.center, self.origin)
        self.hazards[hazard.id] = hazard
        self.hazard_centers[hazard.id] = pos
        return pos

    # -- accessors --------------------------------------------------------

    def uav(self, uav_id: str) -> UAVState:
        try:
            return self.uavs[uav_id]
        except KeyError as exc:
            raise KeyError(f"unknown UAV: {uav_id}") from exc

    def poi_position(self, poi_id: str) -> Vec3:
        return self.poi_positions[poi_id]

    def positions(self) -> dict[str, Vec3]:
        return {uid: u.position for uid, u in self.uavs.items()}

    def airborne(self) -> list[UAVState]:
        return [u for u in self.uavs.values() if u.is_airborne]

    def uav_ids(self) -> list[str]:
        return sorted(self.uavs)

    def available_uavs(self) -> list[UAVState]:
        return [
            u
            for u in self.uavs.values()
            if u.mode not in _INACTIVE_MODES and not u.charging
        ]

    # -- updates ----------------------------------------------------------

    def update_from_telemetry(self, frame: TelemetryFrame, now_s: float) -> bool:
        """Apply a telemetry frame.  Returns False when the frame is rejected."""
        uav = self.uavs.get(frame.uav_id)
        if uav is None or not frame.is_finite():
            return False
        uav.position = frame.position
        uav.velocity = frame.velocity
        uav.heading_deg = frame.heading_deg % 360.0
        uav.mode = frame.mode
        uav.armed = frame.armed
        uav.last_telemetry_s = now_s
        uav.battery.remaining_wh = max(
            0.0, min(frame.battery_remaining_wh, uav.spec.capacity_wh)
        )
        uav.link_quality = max(0.0, min(1.0, frame.link_quality))
        uav.charging = frame.mode.value == "charging"
        self.last_update_s = max(self.last_update_s, now_s)
        return True

    def record_heartbeat(self, uav_id: str, now_s: float) -> None:
        uav = self.uavs.get(uav_id)
        if uav is not None:
            uav.last_heartbeat_s = now_s

    def set_link(self, uav_id: str, quality: float, route_ok: bool) -> None:
        uav = self.uavs.get(uav_id)
        if uav is not None:
            uav.link_quality = max(0.0, min(1.0, quality))
            uav.route_to_base = route_ok

    # -- derived metrics --------------------------------------------------

    def min_pairwise_separation(self) -> Optional[float]:
        """Minimum 3D distance between airborne UAVs, or None with <2 UAVs."""
        airborne = [u.position for u in self.uavs.values() if u.is_airborne]
        if len(airborne) < 2:
            return None
        best = math.inf
        for i in range(len(airborne)):
            for j in range(i + 1, len(airborne)):
                best = min(best, airborne[i].distance_to(airborne[j]))
        return best

    def total_battery_wh(self) -> float:
        return sum(u.battery.remaining_wh for u in self.uavs.values())

    def initial_battery_wh_total(self) -> float:
        return sum(self.initial_battery_wh.values())

    def battery_consumed_wh(self) -> float:
        return max(0.0, self.initial_battery_wh_total() - self.total_battery_wh())

    def inside_geofence(self, p: Vec3) -> bool:
        return math.hypot(p.x - self.base_enu.x, p.y - self.base_enu.y) <= self.geofence_radius_m

    def hazard_containing(self, p: Vec3) -> Optional[HazardZone]:
        for hazard_id, hazard in self.hazards.items():
            center = self.hazard_centers[hazard_id]
            if hazard.contains(p, center):
                return hazard
        return None

    def snapshot(self) -> dict[str, Any]:
        return {
            "time_s": self.last_update_s,
            "origin": self.origin.model_dump(),
            "base_enu": self.base_enu.to_dict(),
            "uavs": {
                uid: {
                    "position": u.position.to_dict(),
                    "mode": u.mode.value,
                    "armed": u.armed,
                    "battery_pct": round(u.battery.pct, 2),
                    "link_quality": round(u.link_quality, 3),
                    "route_to_base": u.route_to_base,
                    "assigned_poi": u.assigned_poi,
                    "fault_reason": u.fault_reason,
                }
                for uid, u in sorted(self.uavs.items())
            },
            "pois": {
                pid: {
                    "position": self.poi_positions[pid].to_dict(),
                    "priority": p.priority,
                    "urgent": p.urgent,
                }
                for pid, p in sorted(self.pois.items())
            },
            "hazards": {
                hid: {
                    "center": self.hazard_centers[hid].to_dict(),
                    "radius_m": h.radius_m,
                    "kind": h.kind.value,
                }
                for hid, h in sorted(self.hazards.items())
            },
        }
