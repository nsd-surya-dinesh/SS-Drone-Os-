import math

import pytest

from drone_os.core.geo import (
    bearing_deg,
    enu_to_geodetic,
    enu_to_ned,
    geodetic_to_enu,
    haversine_m,
    ned_to_enu,
)
from drone_os.core.models import GeoPoint, Vec3

ORIGIN = GeoPoint(lat=37.7749, lon=-122.4194, alt_msl=15.0)


@pytest.mark.parametrize(
    "lat,lon,alt",
    [
        (37.7749, -122.4194, 15.0),
        (37.8000, -122.4000, 120.0),
        (0.0, 0.0, 0.0),
        (60.1, 24.9, 55.0),
        (-33.86, 151.2, 5.0),
        (89.9, 10.0, 30.0),
    ],
)
def test_geodetic_enu_roundtrip(lat, lon, alt):
    point = GeoPoint(lat=lat, lon=lon, alt_msl=alt)
    enu = geodetic_to_enu(point, ORIGIN)
    back = enu_to_geodetic(enu, ORIGIN)
    assert back.lat == pytest.approx(lat, abs=1e-7)
    assert back.lon == pytest.approx(lon, abs=1e-7)
    assert back.alt_msl == pytest.approx(alt, abs=1e-4)


def test_origin_maps_to_zero():
    enu = geodetic_to_enu(ORIGIN, ORIGIN)
    assert enu.norm() < 1e-6


def test_east_north_signs():
    north = geodetic_to_enu(GeoPoint(lat=ORIGIN.lat + 0.001, lon=ORIGIN.lon, alt_msl=15.0), ORIGIN)
    east = geodetic_to_enu(GeoPoint(lat=ORIGIN.lat, lon=ORIGIN.lon + 0.001, alt_msl=15.0), ORIGIN)
    assert north.y > 100  # ~111 m north
    assert abs(north.x) < 0.5
    assert east.x > 80  # ~88 m east at this latitude
    assert abs(east.y) < 0.5


def test_ned_enu_roundtrip():
    enu = Vec3(10.0, -20.0, 30.0)
    ned = enu_to_ned(enu)
    assert ned == Vec3(-20.0, 10.0, -30.0)
    assert ned_to_enu(ned) == enu


def test_bearing_compass():
    a = Vec3(0, 0, 0)
    assert bearing_deg(a, Vec3(0, 10, 0)) == pytest.approx(0.0)
    assert bearing_deg(a, Vec3(10, 0, 0)) == pytest.approx(90.0)
    assert bearing_deg(a, Vec3(0, -10, 0)) == pytest.approx(180.0)


def test_haversine_matches_enu_distance():
    point = GeoPoint(lat=ORIGIN.lat + 0.002, lon=ORIGIN.lon + 0.002, alt_msl=15.0)
    enu = geodetic_to_enu(point, ORIGIN)
    assert haversine_m(ORIGIN, point) == pytest.approx(enu.horizontal_norm(), rel=0.01)
