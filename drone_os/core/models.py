"""Core domain models for SS Drone OS.

Internal coordinate convention: **Local ENU**, metres, with the mission origin
at the ground station.  ``Vec3.x`` is East, ``Vec3.y`` is North and ``Vec3.z``
is Up.  Autopilot-specific frames (NED, body) are only converted inside the HAL.

Pydantic models are used for declarative data that comes from YAML
(configuration, mission specifications).  Runtime state that is mutated on every
control tick uses plain dataclasses to keep the control loop cheap.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Optional

from pydantic import BaseModel, ConfigDict, Field


# ---------------------------------------------------------------------------
# Geometry
# ---------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Vec3:
    """A 3D vector in local ENU metres."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    def __add__(self, other: "Vec3") -> "Vec3":
        return Vec3(self.x + other.x, self.y + other.y, self.z + other.z)

    def __sub__(self, other: "Vec3") -> "Vec3":
        return Vec3(self.x - other.x, self.y - other.y, self.z - other.z)

    def __mul__(self, scalar: float) -> "Vec3":
        return Vec3(self.x * scalar, self.y * scalar, self.z * scalar)

    __rmul__ = __mul__

    def __truediv__(self, scalar: float) -> "Vec3":
        if scalar == 0:
            raise ZeroDivisionError("Vec3 division by zero")
        return Vec3(self.x / scalar, self.y / scalar, self.z / scalar)

    def __neg__(self) -> "Vec3":
        return Vec3(-self.x, -self.y, -self.z)

    def norm(self) -> float:
        return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)

    def horizontal_norm(self) -> float:
        return math.hypot(self.x, self.y)

    def normalized(self) -> "Vec3":
        n = self.norm()
        return self / n if n > 1e-9 else Vec3()

    def distance_to(self, other: "Vec3") -> float:
        return (self - other).norm()

    def horizontal_distance_to(self, other: "Vec3") -> float:
        return math.hypot(self.x - other.x, self.y - other.y)

    def is_finite(self) -> bool:
        return all(math.isfinite(v) for v in (self.x, self.y, self.z))

    def as_tuple(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)

    def to_dict(self) -> dict[str, float]:
        return {"e": self.x, "n": self.y, "u": self.z}

    @staticmethod
    def zero() -> "Vec3":
        return Vec3()


# ---------------------------------------------------------------------------
# Enumerations
# ---------------------------------------------------------------------------


class UAVRole(str, Enum):
    SCOUT = "scout"          # observes points of interest
    RELAY = "relay"          # maintains the mesh backbone
    CARRIER = "carrier"      # heavy payload / logistics
    OBSERVER = "observer"


class FlightMode(str, Enum):
    STANDBY = "standby"
    ARMED = "armed"
    TAKEOFF = "takeoff"
    FLYING = "flying"
    HOLD = "hold"
    RTL = "rtl"
    LANDING = "landing"
    CHARGING = "charging"
    FAULT = "fault"


AIRBORNE_MODES = frozenset(
    {FlightMode.TAKEOFF, FlightMode.FLYING, FlightMode.HOLD, FlightMode.RTL}
)


class HazardKind(str, Enum):
    NO_FLY = "no_fly"
    OBSTACLE = "obstacle"
    HAZARD = "hazard"


class MissionStatus(str, Enum):
    INIT = "init"
    RUNNING = "running"
    PAUSED = "paused"
    COMPLETED = "completed"
    ABORTED = "aborted"


class CommandKind(str, Enum):
    GOTO = "goto"
    HOLD = "hold"
    RTL = "rtl"
    LAND = "land"
    TAKEOFF = "takeoff"
    ARM = "arm"
    DISARM = "disarm"


class AuthorizationScope(str, Enum):
    NONE = "none"
    OPERATOR = "operator"
    MISSION_AUTONOMY = "mission_autonomy"
    EMERGENCY = "emergency"


class FaultKind(str, Enum):
    HEARTBEAT_LOST = "heartbeat_lost"
    COMM_LOST = "comm_lost"
    LOW_BATTERY = "low_battery"
    CRITICAL_BATTERY = "critical_battery"
    RELAY_LOST = "relay_lost"
    AUTOPILOT_FAULT = "autopilot_fault"


class Severity(str, Enum):
    INFO = "info"
    WARNING = "warning"
    CRITICAL = "critical"


# ---------------------------------------------------------------------------
# Declarative specification models (YAML / config)
# ---------------------------------------------------------------------------


class GeoPoint(BaseModel):
    """WGS84 geodetic position.  ``alt_msl`` is metres above mean sea level."""

    model_config = ConfigDict(frozen=True)

    lat: float = Field(ge=-90.0, le=90.0)
    lon: float = Field(ge=-180.0, le=180.0)
    alt_msl: float = 0.0


class UAVSpec(BaseModel):
    """Static characteristics of one airframe."""

    model_config = ConfigDict(extra="forbid")

    id: str = Field(min_length=1)
    role: UAVRole = UAVRole.SCOUT
    max_speed_mps: float = Field(default=20.0, gt=0)
    cruise_speed_mps: float = Field(default=12.0, gt=0)
    max_climb_mps: float = Field(default=4.0, gt=0)
    max_altitude_m: float = Field(default=120.0, gt=0)
    min_altitude_m: float = Field(default=2.0, ge=0)
    capacity_wh: float = Field(default=300.0, gt=0)
    hover_power_w: float = Field(default=350.0, gt=0)
    cruise_power_w: float = Field(default=480.0, gt=0)
    climb_power_w_per_mps: float = Field(default=40.0, ge=0)
    reserve_fraction: float = Field(default=0.25, ge=0.0, lt=1.0)
    charge_power_w: float = Field(default=250.0, gt=0)
    nominal_voltage_v: float = Field(default=22.2, gt=0)
    comms_range_m: float = Field(default=1500.0, gt=0)
    charger: bool = True
    payload_kg: float = 0.0

    @property
    def battery_model(self) -> "BatteryModel":
        return BatteryModel(
            capacity_wh=self.capacity_wh,
            hover_power_w=self.hover_power_w,
            cruise_power_w=self.cruise_power_w,
            reserve_fraction=self.reserve_fraction,
            charge_power_w=self.charge_power_w,
            cruise_speed_mps=self.cruise_speed_mps,
            climb_power_w_per_mps=self.climb_power_w_per_mps,
        )


class PoI(BaseModel):
    """Point of interest to be observed."""

    model_config = ConfigDict(extra="forbid")

    id: str
    name: str = ""
    location: GeoPoint
    priority: int = Field(default=5, ge=1, le=10)
    radius_m: float = Field(default=15.0, gt=0)
    required_visits: int = Field(default=1, ge=1)
    urgent: bool = False
    description: str = ""


class HazardZone(BaseModel):
    """Cylindrical hazard / no-fly volume."""

    model_config = ConfigDict(extra="forbid")

    id: str
    kind: HazardKind = HazardKind.NO_FLY
    center: GeoPoint
    radius_m: float = Field(gt=0)
    ceiling_m: float = Field(default=120.0, ge=0)
    floor_m: float = Field(default=0.0, ge=0)
    name: str = ""

    def contains(self, p: Vec3, center_enu: Vec3) -> bool:
        """True when ENU point ``p`` is inside this cylindrical hazard."""
        return (
            math.hypot(p.x - center_enu.x, p.y - center_enu.y) <= self.radius_m
            and self.floor_m <= p.z <= self.ceiling_m
        )

    def horizontal_distance_to(self, p: Vec3, center_enu: Vec3) -> float:
        return math.hypot(p.x - center_enu.x, p.y - center_enu.y)


class ScenarioEvent(BaseModel):
    """A scripted event used by the mission controller during a scenario."""

    model_config = ConfigDict(extra="forbid")

    at_s: float = Field(ge=0)
    type: str  # inject_poi | link_outage | link_restore | uav_failure | battery_fault
    uav_id: Optional[str] = None
    poi: Optional[PoI] = None
    duration_s: Optional[float] = None
    note: str = ""


class MissionSpec(BaseModel):
    """Declarative mission definition loaded from a scenario file."""

    model_config = ConfigDict(extra="forbid")

    id: str = "mission"
    name: str = "SS Drone OS mission"
    origin: GeoPoint
    base: GeoPoint
    pois: list[PoI] = Field(default_factory=list)
    hazards: list[HazardZone] = Field(default_factory=list)
    geofence_radius_m: float = Field(default=3000.0, gt=0)
    max_altitude_m: float = Field(default=120.0, gt=0)
    min_separation_m: float = Field(default=12.0, gt=0)
    battery_reserve_fraction: float = Field(default=0.25, ge=0.0, lt=1.0)
    duration_s: float = Field(default=900.0, gt=0)
    events: list[ScenarioEvent] = Field(default_factory=list)
    autonomous_arming: bool = True
    charger_at_base: bool = True


# ---------------------------------------------------------------------------
# Battery
# ---------------------------------------------------------------------------


@dataclass
class BatteryModel:
    """Simple, deterministic energy model shared by simulation and planning."""

    capacity_wh: float
    hover_power_w: float
    cruise_power_w: float
    reserve_fraction: float = 0.25
    charge_power_w: float = 250.0
    cruise_speed_mps: float = 12.0
    climb_power_w_per_mps: float = 40.0

    def power_w(self, speed_mps: float, climb_mps: float = 0.0) -> float:
        v = max(0.0, speed_mps)
        ratio = min(v / max(self.cruise_speed_mps, 0.1), 1.5)
        p = self.hover_power_w + (self.cruise_power_w - self.hover_power_w) * ratio**2
        p += max(0.0, climb_mps) * self.climb_power_w_per_mps
        return max(p, self.hover_power_w * 0.5)

    def energy_for_distance_wh(self, distance_m: float, speed_mps: float) -> float:
        if distance_m <= 0:
            return 0.0
        speed = max(1.0, min(speed_mps, self.cruise_speed_mps * 1.5))
        return self.power_w(speed) * (distance_m / speed) / 3600.0

    def estimate_return_wh(
        self, from_pos: Vec3, home: Vec3, speed_mps: float | None = None, margin: float = 1.15
    ) -> float:
        """Conservative energy needed to fly home and land."""
        speed = speed_mps or self.cruise_speed_mps
        horizontal = from_pos.horizontal_distance_to(home)
        vertical = abs(from_pos.z - home.z)
        # Climb costs more than descent; count vertical twice for a safe bound.
        equivalent = horizontal + 2.0 * vertical
        return self.energy_for_distance_wh(equivalent, speed) * margin

    def reserve_wh(self) -> float:
        return self.capacity_wh * self.reserve_fraction

    def time_to_empty_s(self, remaining_wh: float, power_w: float) -> float:
        return 0.0 if power_w <= 0 else max(0.0, remaining_wh) / power_w * 3600.0


@dataclass
class BatteryState:
    capacity_wh: float
    remaining_wh: float
    nominal_voltage_v: float = 22.2

    def __post_init__(self) -> None:
        self.remaining_wh = max(0.0, min(self.remaining_wh, self.capacity_wh))

    @property
    def fraction(self) -> float:
        return 0.0 if self.capacity_wh <= 0 else self.remaining_wh / self.capacity_wh

    @property
    def pct(self) -> float:
        return self.fraction * 100.0

    @property
    def voltage_v(self) -> float:
        # Linear approximation of a LiPo discharge curve, for telemetry only.
        return self.nominal_voltage_v * (0.82 + 0.18 * self.fraction)

    def drain(self, wh: float) -> float:
        """Remove energy, return the amount actually removed."""
        removed = max(0.0, min(wh, self.remaining_wh))
        self.remaining_wh -= removed
        return removed

    def charge(self, wh: float) -> float:
        added = max(0.0, min(wh, self.capacity_wh - self.remaining_wh))
        self.remaining_wh += added
        return added

    def reserve_wh(self, fraction: float) -> float:
        return self.capacity_wh * fraction


# ---------------------------------------------------------------------------
# Runtime state
# ---------------------------------------------------------------------------


@dataclass
class UAVState:
    """Live, mutable state of one UAV as known to the controller."""

    uav_id: str
    spec: UAVSpec
    position: Vec3
    home: Vec3
    battery: BatteryState
    velocity: Vec3 = field(default_factory=Vec3)
    heading_deg: float = 0.0
    mode: FlightMode = FlightMode.STANDBY
    armed: bool = False
    last_heartbeat_s: float = -math.inf
    last_telemetry_s: float = -math.inf
    link_quality: float = 0.0
    route_to_base: bool = False
    assigned_poi: Optional[str] = None
    current_path: list[Vec3] = field(default_factory=list)
    fault_reason: Optional[str] = None
    charging: bool = False
    link_outage: bool = False
    visited_pois: set[str] = field(default_factory=set)

    @staticmethod
    def create(spec: UAVSpec, home: Vec3) -> "UAVState":
        return UAVState(
            uav_id=spec.id,
            spec=spec,
            position=home,
            home=home,
            battery=BatteryState(
                capacity_wh=spec.capacity_wh,
                remaining_wh=spec.capacity_wh,
                nominal_voltage_v=spec.nominal_voltage_v,
            ),
        )

    @property
    def is_airborne(self) -> bool:
        return self.mode in AIRBORNE_MODES

    @property
    def battery_model(self) -> BatteryModel:
        return self.spec.battery_model

    def reserve_wh(self) -> float:
        return self.spec.capacity_wh * self.spec.reserve_fraction


@dataclass
class TelemetryFrame:
    """One telemetry sample emitted by a HAL backend."""

    uav_id: str
    timestamp_s: float
    position: Vec3
    velocity: Vec3
    heading_deg: float
    battery_remaining_wh: float
    battery_pct: float
    voltage_v: float
    mode: FlightMode
    armed: bool
    gps_valid: bool = True
    satellites: int = 12
    link_quality: float = 1.0
    source: str = "simulation"
    source_timestamp_s: Optional[float] = None

    def is_finite(self) -> bool:
        values = (
            self.position.x, self.position.y, self.position.z,
            self.velocity.x, self.velocity.y, self.velocity.z,
            self.heading_deg, self.battery_remaining_wh, self.battery_pct,
            self.voltage_v, self.link_quality,
        )
        return all(math.isfinite(v) for v in values)


@dataclass(frozen=True)
class Authorization:
    """Who authorized a command, and until when."""

    scope: AuthorizationScope = AuthorizationScope.NONE
    principal: str = "system"
    token: Optional[str] = None
    issued_at_s: float = 0.0
    expires_at_s: float = math.inf

    def valid_at(self, now_s: float) -> bool:
        return self.scope != AuthorizationScope.NONE and now_s <= self.expires_at_s


@dataclass
class FlightCommand:
    """A high-level command that must pass the SafetyKernel."""

    command_id: str
    uav_id: str
    kind: CommandKind
    issued_at_s: float
    expires_at_s: float
    authorization: Authorization
    target: Optional[Vec3] = None
    speed_mps: float = 8.0
    altitude_m: Optional[float] = None
    reason: str = ""

    def is_expired(self, now_s: float) -> bool:
        return now_s > self.expires_at_s

    def to_dict(self) -> dict[str, Any]:
        return {
            "command_id": self.command_id,
            "uav_id": self.uav_id,
            "kind": self.kind.value,
            "issued_at_s": self.issued_at_s,
            "expires_at_s": self.expires_at_s,
            "authorization": self.authorization.scope.value,
            "principal": self.authorization.principal,
            "target": self.target.to_dict() if self.target else None,
            "speed_mps": self.speed_mps,
            "altitude_m": self.altitude_m,
            "reason": self.reason,
        }


@dataclass
class PoseSetpoint:
    """A position setpoint transmitted to an autopilot."""

    uav_id: str
    position_enu: Vec3
    speed_mps: float
    issued_at_s: float
    expires_at_s: float
    authorization: Authorization
    command_id: str = ""
    yaw_deg: Optional[float] = None

    def is_expired(self, now_s: float) -> bool:
        return now_s > self.expires_at_s

    def to_dict(self) -> dict[str, Any]:
        return {
            "uav_id": self.uav_id,
            "position_enu": self.position_enu.to_dict(),
            "speed_mps": self.speed_mps,
            "issued_at_s": self.issued_at_s,
            "expires_at_s": self.expires_at_s,
            "authorization": self.authorization.scope.value,
            "command_id": self.command_id,
        }


@dataclass
class Ack:
    """Acknowledgement returned by a HAL backend."""

    uav_id: str
    accepted: bool
    at_s: float
    reason: str = ""
    ack_id: str = ""


@dataclass
class ObservationEvent:
    poi_id: str
    uav_id: str
    at_s: float
    visit_count: int
    evidence: str = "proximity"


@dataclass
class CameraDetection:
    """One object detected in a camera frame (already georeferenced)."""

    poi_id: Optional[str]
    position_enu: Vec3
    confidence: float = 1.0
    label: str = "unknown"


@dataclass
class CameraFrame:
    """A single camera frame ingested from a UAV."""

    uav_id: str
    timestamp_s: float
    frame_id: int
    width: int = 640
    height: int = 480
    detections: list[CameraDetection] = field(default_factory=list)


@dataclass
class FaultEvent:
    uav_id: str
    kind: FaultKind
    severity: Severity
    at_s: float
    detail: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "uav_id": self.uav_id,
            "kind": self.kind.value,
            "severity": self.severity.value,
            "at_s": self.at_s,
            "detail": self.detail,
        }
