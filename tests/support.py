"""Shared helpers for the SS Drone OS test-suite."""

from __future__ import annotations

from dataclasses import replace

from drone_os.core.fleet_state import FleetState
from drone_os.core.models import (
    Authorization,
    AuthorizationScope,
    FlightMode,
    GeoPoint,
    TelemetryFrame,
    UAVRole,
    UAVSpec,
    Vec3,
)

ORIGIN = GeoPoint(lat=37.7749, lon=-122.4194, alt_msl=15.0)


def make_spec(
    uid: str,
    role: UAVRole = UAVRole.SCOUT,
    **overrides,
) -> UAVSpec:
    base = dict(
        id=uid,
        role=role,
        max_speed_mps=20.0,
        cruise_speed_mps=12.0,
        max_altitude_m=120.0,
        capacity_wh=300.0,
        hover_power_w=350.0,
        cruise_power_w=480.0,
        reserve_fraction=0.25,
        comms_range_m=1500.0,
        charger=True,
    )
    base.update(overrides)
    return UAVSpec(**base)


def make_fleet(
    count: int = 2,
    positions: list[Vec3] | None = None,
    **limits,
) -> FleetState:
    fleet = FleetState(
        origin=ORIGIN,
        base_enu=Vec3(),
        geofence_radius_m=limits.get("geofence_radius_m", 3000.0),
        max_altitude_m=limits.get("max_altitude_m", 120.0),
        min_separation_m=limits.get("min_separation_m", 12.0),
    )
    for i in range(count):
        pos = positions[i] if positions and i < len(positions) else Vec3(i * 15.0, 0.0, 0.0)
        fleet.add_uav(make_spec(f"uav-{i + 1}"), pos)
    return fleet


def feed_telemetry(
    fleet: FleetState,
    uid: str,
    now_s: float = 1.0,
    position: Vec3 | None = None,
    armed: bool = True,
    mode: FlightMode = FlightMode.FLYING,
    battery_wh: float | None = None,
    heartbeat: bool = True,
) -> TelemetryFrame:
    uav = fleet.uav(uid)
    remaining = uav.battery.remaining_wh if battery_wh is None else battery_wh
    frame = TelemetryFrame(
        uav_id=uid,
        timestamp_s=now_s,
        position=position if position is not None else uav.position,
        velocity=Vec3(),
        heading_deg=0.0,
        battery_remaining_wh=remaining,
        battery_pct=remaining / uav.spec.capacity_wh * 100.0,
        voltage_v=22.2,
        mode=mode,
        armed=armed,
        gps_valid=True,
        satellites=12,
        link_quality=1.0,
        source="test",
    )
    fleet.update_from_telemetry(frame, now_s)
    if heartbeat:
        fleet.record_heartbeat(uid, now_s)
    return frame


def operator_auth(now_s: float = 1.0, ttl_s: float = 60.0) -> Authorization:
    return Authorization(
        scope=AuthorizationScope.OPERATOR,
        principal="test-operator",
        issued_at_s=now_s,
        expires_at_s=now_s + ttl_s,
    )
