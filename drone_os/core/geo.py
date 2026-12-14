"""WGS84 / ECEF / local ENU / NED coordinate conversions.

The rest of SS Drone OS only ever sees local ENU (:class:`Vec3`).  Anything
autopilot-specific (NED, body frame) is converted at the HAL boundary using the
helpers here.

References: WGS84 ellipsoid parameters, standard ECEF<->ENU rotation.
"""

from __future__ import annotations

import math

from .models import GeoPoint, Vec3

WGS84_A = 6378137.0                 # semi-major axis [m]
WGS84_F = 1.0 / 298.257223563       # flattening
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)  # first eccentricity squared
WGS84_B = WGS84_A * (1.0 - WGS84_F)


def geodetic_to_ecef(point: GeoPoint) -> Vec3:
    """Convert WGS84 geodetic coordinates to ECEF metres."""
    lat = math.radians(point.lat)
    lon = math.radians(point.lon)
    h = point.alt_msl
    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    sin_lon = math.sin(lon)
    cos_lon = math.cos(lon)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    x = (n + h) * cos_lat * cos_lon
    y = (n + h) * cos_lat * sin_lon
    z = (n * (1.0 - WGS84_E2) + h) * sin_lat
    return Vec3(x, y, z)


def ecef_to_geodetic(ecef: Vec3) -> GeoPoint:
    """Convert ECEF metres back to WGS84 geodetic coordinates.

    Iterative solution (converges to sub-millimetre error in a few iterations).
    """
    x, y, z = ecef.x, ecef.y, ecef.z
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    if p < 1e-9:
        # On the polar axis.
        lat = math.copysign(math.pi / 2.0, z)
        alt = abs(z) - WGS84_B
        return GeoPoint(lat=math.degrees(lat), lon=math.degrees(lon), alt_msl=alt)
    lat = math.atan2(z, p * (1.0 - WGS84_E2))
    alt = 0.0
    for _ in range(10):
        sin_lat = math.sin(lat)
        n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
        alt = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1.0 - WGS84_E2 * n / (n + alt)))
    return GeoPoint(lat=math.degrees(lat), lon=math.degrees(lon), alt_msl=alt)


def _enu_rotation(origin: GeoPoint) -> tuple[float, float]:
    return math.radians(origin.lat), math.radians(origin.lon)


def ecef_to_enu(ecef: Vec3, origin: GeoPoint) -> Vec3:
    """Rotate an ECEF vector into local ENU at ``origin``."""
    lat, lon = _enu_rotation(origin)
    origin_ecef = geodetic_to_ecef(origin)
    dx = ecef.x - origin_ecef.x
    dy = ecef.y - origin_ecef.y
    dz = ecef.z - origin_ecef.z
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    sin_lon, cos_lon = math.sin(lon), math.cos(lon)
    east = -sin_lon * dx + cos_lon * dy
    north = -sin_lat * cos_lon * dx - sin_lat * sin_lon * dy + cos_lat * dz
    up = cos_lat * cos_lon * dx + cos_lat * sin_lon * dy + sin_lat * dz
    return Vec3(east, north, up)


def enu_to_ecef(enu: Vec3, origin: GeoPoint) -> Vec3:
    """Rotate a local ENU vector back into ECEF coordinates."""
    lat, lon = _enu_rotation(origin)
    origin_ecef = geodetic_to_ecef(origin)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    sin_lon, cos_lon = math.sin(lon), math.cos(lon)
    dx = -sin_lon * enu.x - sin_lat * cos_lon * enu.y + cos_lat * cos_lon * enu.z
    dy = cos_lon * enu.x - sin_lat * sin_lon * enu.y + cos_lat * sin_lon * enu.z
    dz = cos_lat * enu.y + sin_lat * enu.z
    return Vec3(origin_ecef.x + dx, origin_ecef.y + dy, origin_ecef.z + dz)


def geodetic_to_enu(point: GeoPoint, origin: GeoPoint) -> Vec3:
    """Convert a WGS84 position to local ENU metres relative to ``origin``."""
    return ecef_to_enu(geodetic_to_ecef(point), origin)


def enu_to_geodetic(enu: Vec3, origin: GeoPoint) -> GeoPoint:
    """Convert local ENU metres back to WGS84."""
    return ecef_to_geodetic(enu_to_ecef(enu, origin))


def enu_to_ned(enu: Vec3) -> Vec3:
    """ENU (East, North, Up) -> NED (North, East, Down)."""
    return Vec3(enu.y, enu.x, -enu.z)


def ned_to_enu(ned: Vec3) -> Vec3:
    """NED (North, East, Down) -> ENU (East, North, Up)."""
    return Vec3(ned.y, ned.x, -ned.z)


def enu_heading_to_compass_deg(enu_heading_deg: float) -> float:
    """Convert a mathematical ENU heading (CCW from East) to compass (CW from North)."""
    return (90.0 - enu_heading_deg) % 360.0


def compass_to_enu_heading_deg(compass_deg: float) -> float:
    return (90.0 - compass_deg) % 360.0


def bearing_deg(a: Vec3, b: Vec3) -> float:
    """Compass bearing from ``a`` to ``b`` (0 = North, 90 = East)."""
    return math.degrees(math.atan2(b.x - a.x, b.y - a.y)) % 360.0


def haversine_m(a: GeoPoint, b: GeoPoint) -> float:
    """Great-circle distance on the WGS84 mean sphere (for sanity checks)."""
    r = 6371008.8
    lat1, lat2 = math.radians(a.lat), math.radians(b.lat)
    dlat = lat2 - lat1
    dlon = math.radians(b.lon - a.lon)
    h = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    return 2 * r * math.asin(min(1.0, math.sqrt(h)))
