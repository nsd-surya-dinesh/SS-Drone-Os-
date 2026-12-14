import math

import pytest

from drone_os.core.fleet_state import FleetState
from drone_os.core.models import HazardZone, HazardKind, PoI, TelemetryFrame, Vec3
from tests.support import ORIGIN, feed_telemetry, make_fleet


def test_add_uavs_and_min_separation():
    fleet = make_fleet(3, positions=[Vec3(0, 0, 10), Vec3(20, 0, 10), Vec3(40, 0, 10)])
    for uid in fleet.uavs:
        feed_telemetry(fleet, uid, position=fleet.uav(uid).position + Vec3(0, 0, 10))
    assert fleet.min_pairwise_separation() == pytest.approx(20.0)
    assert fleet.uav_ids() == ["uav-1", "uav-2", "uav-3"]


def test_telemetry_rejects_non_finite():
    fleet = make_fleet(1)
    bad = TelemetryFrame(
        uav_id="uav-1",
        timestamp_s=1.0,
        position=Vec3(float("nan"), 0, 0),
        velocity=Vec3(),
        heading_deg=0,
        battery_remaining_wh=100,
        battery_pct=50,
        voltage_v=22,
        mode=fleet.uav("uav-1").mode,
        armed=False,
    )
    assert fleet.update_from_telemetry(bad, 1.0) is False
    assert fleet.uav("uav-1").position == Vec3(0, 0, 0)


def test_telemetry_updates_state():
    fleet = make_fleet(1)
    feed_telemetry(fleet, "uav-1", now_s=2.0, position=Vec3(5, 6, 30), battery_wh=150)
    uav = fleet.uav("uav-1")
    assert uav.position == Vec3(5, 6, 30)
    assert uav.battery.remaining_wh == pytest.approx(150)
    assert uav.last_telemetry_s == 2.0
    assert uav.last_heartbeat_s == 2.0


def test_geofence_and_hazards():
    fleet = make_fleet(1, geofence_radius_m=1000)
    assert fleet.inside_geofence(Vec3(500, 0, 30))
    assert not fleet.inside_geofence(Vec3(1500, 0, 30))
    hazard = HazardZone(
        id="nfz",
        kind=HazardKind.NO_FLY,
        center=ORIGIN,
        radius_m=200,
        ceiling_m=120,
    )
    center = fleet.add_hazard(hazard)
    assert fleet.hazard_containing(center + Vec3(50, 0, 40)) is not None
    assert fleet.hazard_containing(center + Vec3(500, 0, 40)) is None


def test_poi_positions_are_enu():
    fleet = make_fleet(1)
    poi = PoI(id="p1", location=ORIGIN, radius_m=10)
    pos = fleet.add_poi(poi)
    assert pos.norm() < 1e-6
