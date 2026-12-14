"""Common AutopilotHAL interface.

Every backend (pure simulation, ArduPilot, PX4, future hardware) implements this
interface.  The controller never talks to MAVLink directly: it submits commands
and setpoints here, and ingests telemetry and camera frames from here.

Coordinate contract: all positions crossing this interface are local ENU
metres.  Backends convert to/from NED, body or geodetic frames internally.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Optional

from ..core.models import (
    Ack,
    CameraDetection,
    CameraFrame,
    FlightCommand,
    PoseSetpoint,
    TelemetryFrame,
    Vec3,
)

__all__ = [
    "AutopilotHAL",
    "HALCapabilities",
    "CameraDetection",
    "CameraFrame",
]


@dataclass(frozen=True)
class HALCapabilities:
    backend_name: str
    is_simulated: bool
    supports_arming: bool
    supports_camera: bool = False
    supports_gps: bool = True
    requires_operator_authorization: bool = True


class AutopilotHAL(ABC):
    """Abstract autopilot interface shared by all backends."""

    backend_name: str = "abstract"
    is_simulated: bool = False
    #: How often the controller must refresh a position setpoint for this backend.
    setpoint_refresh_s: float = 2.0
    #: Maximum control tick period this backend can tolerate (None = no limit).
    max_tick_dt_s: float | None = None
    #: Mode-change commands must not be re-sent at setpoint rate; PX4 would
    #: leave OFFBOARD as soon as a LOITER request arrives.
    hold_refresh_s: float = 2.0

    @abstractmethod
    async def connect(self) -> None:
        """Open links and wait for heartbeats (bounded by a timeout)."""

    @abstractmethod
    async def disconnect(self) -> None:
        """Close links.  Never sends arming commands."""

    @abstractmethod
    async def collect_telemetry(self) -> list[TelemetryFrame]:
        """Drain available telemetry, one frame per UAV at most."""

    @abstractmethod
    async def heartbeats(self) -> dict[str, float]:
        """Return ``uav_id -> last heartbeat time`` in the HAL time base."""

    @abstractmethod
    async def send_setpoint(self, setpoint: PoseSetpoint) -> Ack:
        """Transmit a validated position setpoint."""

    @abstractmethod
    async def send_command(self, command: FlightCommand) -> Ack:
        """Transmit a validated high-level command (hold/rtl/land/arm...)."""

    async def collect_camera(self) -> list[CameraFrame]:
        """Return available camera frames (default: camera unsupported)."""
        return []

    async def advance(self, dt_s: float, now_s: float) -> None:
        """Advance a simulated world.  Real backends do nothing."""
        return None

    def set_link_outage(self, uav_id: str, outage: bool) -> None:
        """Test hook: simulate a radio outage for one UAV (simulation only)."""
        raise NotImplementedError("link outage injection is only supported by simulation")

    def capabilities(self) -> HALCapabilities:
        return HALCapabilities(
            backend_name=self.backend_name,
            is_simulated=self.is_simulated,
            supports_arming=not self.is_simulated,
        )
