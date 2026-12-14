"""MAVLink HAL shared by the ArduPilot and PX4 backends.

This layer is the only place where autopilot frames appear: telemetry is
converted from geodetic/NED into local ENU, and setpoints are converted from
ENU into home-relative NED before transmission.

Hardware posture
----------------
Arming is refused unless ``backend.mavlink.allow_arming`` is true *and* either
the connection is declared SITL or the hardware configuration was explicitly
confirmed.  Connecting never arms, never spins motors and never uploads a
mission.  Commands still have to pass the SafetyKernel before they get here.
"""

from __future__ import annotations

import asyncio
import math
from dataclasses import dataclass, field
from typing import Any, Optional

from ..config import AppConfig
from ..core.geo import enu_to_geodetic, geodetic_to_enu
from ..core.models import (
    Ack,
    CommandKind,
    FlightCommand,
    FlightMode,
    GeoPoint,
    PoseSetpoint,
    TelemetryFrame,
    UAVSpec,
    Vec3,
)
from .base import AutopilotHAL, HALCapabilities

try:  # optional dependency: the package must import without pymavlink
    from pymavlink import mavutil
except ImportError:  # pragma: no cover - exercised only where pymavlink is absent
    mavutil = None  # type: ignore[assignment]

# Ignore velocity, acceleration, force and yaw fields; use position only.
POSITION_TARGET_TYPEMASK = 0b0000111111111000


def enu_to_home_ned(target_enu: Vec3, home_enu: Vec3) -> Vec3:
    """Convert an ENU target to NED relative to the vehicle's home position."""
    delta = target_enu - home_enu
    return Vec3(delta.y, delta.x, -delta.z)


def _finite_frame(frame: TelemetryFrame) -> bool:
    return frame.is_finite()


def _enum_name(enum_name: str, value: int) -> str:
    try:
        return mavutil.mavlink.enums[enum_name][value].name
    except Exception:
        return str(value)


@dataclass
class _VehicleLink:
    uav_id: str
    connection_string: str
    conn: Any = None
    target_system: int = 0
    target_component: int = 0
    position_enu: Optional[Vec3] = None
    velocity_enu: Vec3 = field(default_factory=Vec3)
    heading_deg: float = 0.0
    battery_remaining_wh: float = 0.0
    battery_pct: float = 0.0
    voltage_v: float = 0.0
    mode: FlightMode = FlightMode.STANDBY
    armed: bool = False
    gps_valid: bool = False
    satellites: int = 0
    last_heartbeat_s: float = -math.inf
    mode_name: str = ""
    ack_counter: int = 0
    mav_type: int = 0
    autopilot: int = 0
    firmware: str = ""
    git_hash: str = ""
    landed_state: int = -1
    last_status_text: str = ""
    last_source_timestamp_s: Optional[float] = None
    groundspeed_mps: float = 0.0
    airspeed_mps: float = 0.0
    alt_msl_m: float = 0.0
    message_counts: dict[str, int] = field(default_factory=dict)
    command_acks: dict[int, int] = field(default_factory=dict)
    last_takeoff_s: float = -math.inf
    home_enu: Optional[Vec3] = None
    status_texts: list[str] = field(default_factory=list)
    reconnects: int = 0
    last_reconnect_s: float = -math.inf
    offboard_stream_start_s: float = -math.inf
    offboard_setpoints: int = 0
    offboard_requested_s: float = -math.inf
    mode_transitions: list[dict] = field(default_factory=list)
    ack_records: list[dict] = field(default_factory=list)
    offboard_losses: int = 0
    last_setpoint_s: float = -math.inf


class MavlinkHAL(AutopilotHAL):
    """Common MAVLink implementation; subclasses adjust mode names only."""

    backend_name = "mavlink"
    is_simulated = False
    hold_modes: tuple[str, ...] = ("LOITER",)
    rtl_modes: tuple[str, ...] = ("RTL",)
    land_modes: tuple[str, ...] = ("LAND",)
    takeoff_command = 22  # MAV_CMD_NAV_TAKEOFF
    supports_camera = False

    def __init__(
        self,
        app: AppConfig,
        origin: GeoPoint,
        homes: dict[str, Vec3],
    ) -> None:
        self._app = app
        self._cfg = app.backend.mavlink
        self._origin = origin
        self._homes = homes
        self._specs: dict[str, UAVSpec] = {u.id: u for u in app.fleet.uavs}
        connections = self._cfg.connections
        self._links: dict[str, _VehicleLink] = {
            uid: _VehicleLink(uid, connections.get(uid, self._cfg.connection))
            for uid in sorted(self._specs)
        }
        self._clock = 0.0
        self._connected = False
        self._hardware_confirmed = app.hardware_confirmed
        # Arming needs an explicit opt-in and a SITL declaration or confirmed hardware.
        self._allow_arming = bool(
            self._cfg.allow_arming and (self._cfg.sitl or self._hardware_confirmed)
        )

    # -- lifecycle --------------------------------------------------------

    async def advance(self, dt_s: float, now_s: float) -> None:
        self._clock = now_s

    async def connect(self) -> None:
        if mavutil is None:
            raise RuntimeError(
                "pymavlink is required for MAVLink backends: pip install 'ss-drone-os[mavlink]'"
            )
        failures: list[str] = []
        for link in self._links.values():
            conn = None
            try:
                conn = await asyncio.to_thread(
                    mavutil.mavlink_connection,
                    link.connection_string,
                    source_system=self._cfg.source_system,
                )
                hb = await asyncio.to_thread(
                    conn.wait_heartbeat, timeout=self._cfg.heartbeat_timeout_s
                )
                if hb is None:
                    raise TimeoutError(
                        f"no HEARTBEAT received within {self._cfg.heartbeat_timeout_s:.0f} s"
                    )
                if conn.target_system == 0:
                    raise RuntimeError("invalid MAVLink system id 0")
                link.conn = conn
                link.target_system = conn.target_system
                link.target_component = conn.target_component
                link.mav_type = hb.type
                link.autopilot = hb.autopilot
                link.last_heartbeat_s = self._clock
                self._request_streams(link)
            except Exception as exc:  # connection refused, timeout, bad URL
                failures.append(f"{link.uav_id} ({link.connection_string}): {exc}")
                if conn is not None:
                    try:
                        conn.close()
                    except Exception:
                        pass
        if not any(link.conn is not None for link in self._links.values()):
            raise RuntimeError("no MAVLink vehicle connected: " + "; ".join(failures))
        self._connected = True

    def _request_streams(self, link: _VehicleLink) -> None:
        conn = link.conn
        conn.mav.request_data_stream_send(
            link.target_system,
            link.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            4,  # Hz
            1,  # enable
        )
        # Ask for explicit intervals on messages the mission depends on.
        intervals = {
            24: 5,   # GPS_RAW_INT
            30: 5,   # ATTITUDE
            33: 5,   # GLOBAL_POSITION_INT
            74: 4,   # VFR_HUD
            147: 2,  # BATTERY_STATUS
            245: 2,  # EXTENDED_SYS_STATE
        }
        for message_id, hz in intervals.items():
            conn.mav.command_long_send(
                link.target_system,
                link.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                float(message_id),
                float(int(1_000_000 / hz)),
                0.0, 0.0, 0.0, 0.0, 0.0,
            )
        # Firmware identification.
        conn.mav.command_long_send(
            link.target_system,
            link.target_component,
            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
            0,
            148.0,  # AUTOPILOT_VERSION
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        )
        # Home position in WGS84, converted to ENU when received.
        conn.mav.command_long_send(
            link.target_system,
            link.target_component,
            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
            0,
            242.0,  # HOME_POSITION
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        )

    async def disconnect(self) -> None:
        for link in self._links.values():
            if link.conn is not None:
                link.conn.close()
                link.conn = None
        self._connected = False

    async def _try_reconnect(self, link: _VehicleLink, now: float) -> None:
        """Bounded reconnection attempt for a lost MAVLink link."""
        cooldown = max(2.0, self._cfg.heartbeat_timeout_s)
        if now - link.last_reconnect_s < cooldown:
            return
        link.last_reconnect_s = now
        if link.conn is not None:
            try:
                link.conn.close()
            except Exception:
                pass
            link.conn = None
        conn = None
        try:
            conn = await asyncio.to_thread(
                mavutil.mavlink_connection,
                link.connection_string,
                source_system=self._cfg.source_system,
            )
            hb = await asyncio.to_thread(
                conn.wait_heartbeat,
                timeout=min(3.0, self._cfg.heartbeat_timeout_s),
            )
            if hb is None:
                conn.close()
                return
            link.conn = conn
            link.target_system = conn.target_system
            link.target_component = conn.target_component
            link.mav_type = hb.type
            link.autopilot = hb.autopilot
            link.last_heartbeat_s = now
            link.reconnects += 1
            self._request_streams(link)
        except Exception:
            if conn is not None:
                try:
                    conn.close()
                except Exception:
                    pass

    def capabilities(self) -> HALCapabilities:
        return HALCapabilities(
            backend_name=self.backend_name,
            is_simulated=False,
            supports_arming=self._allow_arming,
            supports_camera=self.supports_camera,
            supports_gps=True,
            requires_operator_authorization=True,
        )

    # -- telemetry --------------------------------------------------------

    async def collect_telemetry(self) -> list[TelemetryFrame]:
        frames: list[TelemetryFrame] = []
        now = self._clock
        for link in self._links.values():
            if link.conn is None:
                await self._try_reconnect(link, now)
                if link.conn is None:
                    continue
            self._drain(link, now, limit=5000)
            if now - link.last_heartbeat_s > self._cfg.heartbeat_timeout_s:
                # Nothing genuine arrived within the timeout: attempt a bounded
                # reconnection instead of pretending the link is healthy.
                await self._try_reconnect(link, now)
                if link.conn is None:
                    continue
                self._drain(link, now, limit=1000)
            if link.position_enu is None:
                continue
            frame = TelemetryFrame(
                uav_id=link.uav_id,
                timestamp_s=now,
                position=link.position_enu,
                velocity=link.velocity_enu,
                heading_deg=link.heading_deg % 360.0,
                battery_remaining_wh=link.battery_remaining_wh,
                battery_pct=link.battery_pct,
                voltage_v=link.voltage_v,
                mode=link.mode,
                armed=link.armed,
                gps_valid=link.gps_valid,
                satellites=link.satellites,
                link_quality=1.0,
                source=self.backend_name,
                source_timestamp_s=link.last_source_timestamp_s,
            )
            if _finite_frame(frame):
                frames.append(frame)
        return frames

    def _drain(self, link: _VehicleLink, now: float, limit: int) -> None:
        for _ in range(limit):
            try:
                msg = link.conn.recv_match(blocking=False)
            except Exception:
                break
            if msg is None:
                break
            self._ingest(link, msg, now)

    def _ingest(self, link: _VehicleLink, msg: Any, now: float) -> None:
        mtype = msg.get_type()
        link.message_counts[mtype] = link.message_counts.get(mtype, 0) + 1
        source_ts = getattr(msg, "_timestamp", None)
        if source_ts is not None:
            link.last_source_timestamp_s = float(source_ts)
        if mtype == "HEARTBEAT":
            link.armed = bool(
                msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            )
            link.mav_type = msg.type
            link.autopilot = msg.autopilot
            try:
                link.mode_name = mavutil.mode_string_v10(msg)
            except Exception:
                link.mode_name = str(msg.custom_mode)
            link.mode = self._flight_mode(link.mode_name, link.armed)
            link.last_heartbeat_s = now
            previous = link.mode_transitions[-1]["state"] if link.mode_transitions else ""
            if (
                self.backend_name == "px4"
                and previous.startswith("OFFBOARD")
                and "OFFBOARD" not in link.mode_name.upper()
            ):
                link.offboard_losses += 1
            mode_key = f"{link.mode_name}:{link.armed}"
            if not link.mode_transitions or link.mode_transitions[-1]["state"] != mode_key:
                link.mode_transitions.append(
                    {"t_s": round(now, 3), "state": mode_key, "custom_mode": int(msg.custom_mode)}
                )
        elif mtype == "GLOBAL_POSITION_INT":
            # SITL emits a zeroed position before GPS/EKF lock; that is not a
            # position at (0,0) on the equator, it is "no fix".
            if msg.lat == 0 and msg.lon == 0:
                return
            point = GeoPoint(
                lat=msg.lat / 1e7, lon=msg.lon / 1e7, alt_msl=msg.alt / 1000.0
            )
            enu = geodetic_to_enu(point, self._origin)
            if not enu.is_finite() or enu.norm() > 1_000_000.0:
                return
            link.position_enu = enu
            link.velocity_enu = Vec3(msg.vy / 100.0, msg.vx / 100.0, -msg.vz / 100.0)
            if msg.hdg != 65535:
                link.heading_deg = msg.hdg / 100.0
        elif mtype == "GPS_RAW_INT":
            link.gps_valid = msg.fix_type >= 3
            link.satellites = int(msg.satellites_visible)
        elif mtype == "BATTERY_STATUS":
            spec = self._specs[link.uav_id]
            pct = msg.battery_remaining
            if pct is not None and pct >= 0:
                link.battery_pct = float(pct)
                link.battery_remaining_wh = spec.capacity_wh * pct / 100.0
            if msg.voltages:
                valid = [v for v in msg.voltages if v != 65535]
                if valid:
                    link.voltage_v = valid[0] / 1000.0
        elif mtype == "SYS_STATUS":
            if link.battery_pct == 0.0 and msg.battery_remaining >= 0:
                spec = self._specs[link.uav_id]
                link.battery_pct = float(msg.battery_remaining)
                link.battery_remaining_wh = spec.capacity_wh * msg.battery_remaining / 100.0
            if msg.voltage_battery not in (0, 65535):
                link.voltage_v = msg.voltage_battery / 1000.0
        elif mtype == "ATTITUDE":
            link.heading_deg = math.degrees(msg.yaw) % 360.0
        elif mtype == "VFR_HUD":
            link.groundspeed_mps = float(msg.groundspeed)
            link.airspeed_mps = float(msg.airspeed)
            link.alt_msl_m = float(msg.alt)
            if link.heading_deg == 0.0:
                link.heading_deg = float(msg.heading) % 360.0
        elif mtype == "EXTENDED_SYS_STATE":
            link.landed_state = int(msg.landed_state)
            if (
                link.armed
                and link.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
                and link.mode == FlightMode.FLYING
            ):
                link.mode = FlightMode.STANDBY
        elif mtype == "COMMAND_ACK":
            link.command_acks[int(msg.command)] = int(msg.result)
            link.ack_records.append(
                {
                    "t_s": round(now, 3),
                    "command": int(msg.command),
                    "result": int(msg.result),
                    "progress": int(msg.progress or 0),
                }
            )
        elif mtype == "HOME_POSITION":
            point = GeoPoint(
                lat=msg.latitude / 1e7,
                lon=msg.longitude / 1e7,
                alt_msl=msg.altitude / 1000.0,
            )
            link.home_enu = geodetic_to_enu(point, self._origin)
        elif mtype == "AUTOPILOT_VERSION":
            version = int(msg.flight_sw_version)
            semver = f"{(version >> 24) & 0xFF}.{(version >> 16) & 0xFF}.{(version >> 8) & 0xFF}"
            custom = bytes(msg.flight_custom_version or b"")
            link.git_hash = custom.hex()
            autopilot_name = _enum_name("MAV_AUTOPILOT", link.autopilot)
            type_name = _enum_name("MAV_TYPE", link.mav_type)
            link.firmware = f"{autopilot_name} {semver} [{type_name}]"
        elif mtype == "STATUSTEXT":
            link.last_status_text = str(msg.text)
            link.status_texts.append(str(msg.text))
            if len(link.status_texts) > 50:
                link.status_texts.pop(0)

    def _flight_mode(self, mode_name: str, armed: bool) -> FlightMode:
        if not armed:
            return FlightMode.STANDBY
        name = mode_name.upper()
        if "RTL" in name or "RETURN" in name:
            return FlightMode.RTL
        if "LAND" in name:
            return FlightMode.LANDING
        if "LOITER" in name or "HOLD" in name or "POSCTL" in name or "BRAKE" in name:
            return FlightMode.HOLD
        if "TAKEOFF" in name:
            return FlightMode.TAKEOFF
        return FlightMode.FLYING

    async def heartbeats(self) -> dict[str, float]:
        return {uid: link.last_heartbeat_s for uid, link in self._links.items()}

    def vehicle_info(self) -> dict[str, dict]:
        """Runtime identity/firmware evidence per vehicle."""
        info: dict[str, dict] = {}
        for uid, link in sorted(self._links.items()):
            info[uid] = {
                "connected": link.conn is not None,
                "system_id": link.target_system,
                "component_id": link.target_component,
                "mav_type": _enum_name("MAV_TYPE", link.mav_type),
                "autopilot": _enum_name("MAV_AUTOPILOT", link.autopilot),
                "firmware": link.firmware,
                "git_hash": link.git_hash,
                "mode": link.mode_name,
                "armed": link.armed,
                "landed_state": link.landed_state,
                "gps_valid": link.gps_valid,
                "satellites": link.satellites,
                "battery_pct": link.battery_pct,
                "source_timestamp_s": link.last_source_timestamp_s,
                "last_status_text": link.last_status_text,
                "message_counts": dict(sorted(link.message_counts.items())),
                "command_acks": dict(sorted(link.command_acks.items())),
                "home_enu": None if link.home_enu is None else link.home_enu.to_dict(),
                "recent_status_texts": link.status_texts[-20:],
                "reconnects": link.reconnects,
                "offboard_setpoints": link.offboard_setpoints,
                "mode_transitions": link.mode_transitions[-30:],
                "ack_records": link.ack_records[-30:],
                "offboard_losses": link.offboard_losses,
                "last_setpoint_s": link.last_setpoint_s,
            }
        return info

    async def collect_camera(self) -> list:
        # MAVLink camera payloads are vendor-specific; no camera is assumed.
        return []

    # -- command path -----------------------------------------------------

    def _check_flight_permission(self, link: _VehicleLink) -> Optional[str]:
        if link.conn is None:
            return "vehicle not connected"
        if not self._cfg.sitl and not self._hardware_confirmed:
            return "hardware flight disabled: hardware_confirmed is false"
        return None

    async def send_setpoint(self, setpoint: PoseSetpoint) -> Ack:
        link = self._links.get(setpoint.uav_id)
        if link is None or link.conn is None:
            return self._ack(setpoint.uav_id, False, "unknown or disconnected UAV")
        if setpoint.is_expired(self._clock):
            return self._ack(setpoint.uav_id, False, "setpoint expired")
        if not setpoint.position_enu.is_finite():
            return self._ack(setpoint.uav_id, False, "non-finite setpoint")
        denial = self._check_flight_permission(link)
        if denial:
            return self._ack(setpoint.uav_id, False, denial)
        if not link.armed:
            return self._ack(setpoint.uav_id, False, "vehicle not armed")

        # ArduPilot will not leave the ground for a bare position target:
        # issue takeoff and defer position targets until the vehicle is airborne.
        on_ground = link.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
        if link.landed_state < 0 and link.position_enu is not None:
            on_ground = link.position_enu.z < 1.0
        current_alt = link.position_enu.z if link.position_enu is not None else 0.0
        if self.backend_name == "ardupilot" and on_ground and setpoint.position_enu.z > current_alt + 2.0:
            if self._clock - link.last_takeoff_s >= 5.0:
                link.conn.mav.command_long_send(
                    link.target_system,
                    link.target_component,
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                    0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    float(setpoint.position_enu.z),
                )
                link.last_takeoff_s = self._clock
            return self._ack(
                setpoint.uav_id, True, "takeoff commanded; position target deferred"
            )

        if self.backend_name == "px4" and self._allow_arming:
            # PX4 only accepts OFFBOARD after a setpoint stream exists.
            if link.offboard_stream_start_s == -math.inf:
                link.offboard_stream_start_s = self._clock
            link.offboard_setpoints += 1
            if (
                link.armed
                and "OFFBOARD" not in link.mode_name.upper()
                and self._clock - link.offboard_stream_start_s >= 2.0
                and self._clock - link.offboard_requested_s >= 5.0
            ):
                link.offboard_requested_s = self._clock
                await self._set_mode(link, self._mode_key(link, ["OFFBOARD"]))

        home = link.home_enu if link.home_enu is not None else self._homes[setpoint.uav_id]
        ned = enu_to_home_ned(setpoint.position_enu, home)
        link.conn.mav.set_position_target_local_ned_send(
            int(self._clock * 1000) & 0xFFFFFFFF,
            link.target_system,
            link.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            POSITION_TARGET_TYPEMASK,
            ned.x,  # north
            ned.y,  # east
            ned.z,  # down
            0.0, 0.0, 0.0,  # velocity
            0.0, 0.0, 0.0,  # acceleration
            0.0, 0.0,  # yaw, yaw rate
        )
        return self._ack(setpoint.uav_id, True, "setpoint transmitted")

    async def send_command(self, command: FlightCommand) -> Ack:
        link = self._links.get(command.uav_id)
        if link is None or link.conn is None:
            return self._ack(command.uav_id, False, "unknown or disconnected UAV")
        if command.is_expired(self._clock):
            return self._ack(command.uav_id, False, "command expired")

        kind = command.kind
        if kind == CommandKind.ARM:
            if not self._allow_arming:
                return self._ack(
                    command.uav_id,
                    False,
                    "arming disabled by HAL policy (mavlink.allow_arming=false or hardware unconfirmed)",
                )
            if link.armed:
                return self._ack(command.uav_id, False, "already armed")
            if self.backend_name == "ardupilot":
                await self._set_mode(link, self._mode_key(link, ["GUIDED"]))
            link.conn.mav.command_long_send(
                link.target_system, link.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            )
            return self._ack(command.uav_id, True, "arm command transmitted")
        if kind == CommandKind.DISARM:
            if link.mode not in (FlightMode.STANDBY, FlightMode.HOLD, FlightMode.CHARGING):
                return self._ack(command.uav_id, False, "refusing disarm while airborne")
            link.conn.mav.command_long_send(
                link.target_system, link.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            )
            return self._ack(command.uav_id, True, "disarm command transmitted")
        if kind == CommandKind.HOLD:
            return await self._mode_ack(link, command, self.hold_modes)
        if kind == CommandKind.RTL:
            return await self._mode_ack(link, command, self.rtl_modes)
        if kind == CommandKind.LAND:
            return await self._mode_ack(link, command, self.land_modes)
        if kind == CommandKind.TAKEOFF:
            if not self._allow_arming:
                return self._ack(command.uav_id, False, "takeoff disabled by HAL policy")
            alt = command.altitude_m if command.altitude_m is not None else (
                command.target.z if command.target is not None else 30.0
            )
            link.conn.mav.command_long_send(
                link.target_system, link.target_component, self.takeoff_command, 0,
                0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, float(alt),
            )
            return self._ack(command.uav_id, True, "takeoff command transmitted")
        if kind == CommandKind.GOTO and command.target is not None:
            sp = PoseSetpoint(
                uav_id=command.uav_id,
                position_enu=command.target,
                speed_mps=command.speed_mps,
                issued_at_s=command.issued_at_s,
                expires_at_s=command.expires_at_s,
                authorization=command.authorization,
                command_id=command.command_id,
            )
            return await self.send_setpoint(sp)
        return self._ack(command.uav_id, False, f"unsupported command {kind.value}")

    async def _mode_ack(
        self, link: _VehicleLink, command: FlightCommand, modes: tuple[str, ...]
    ) -> Ack:
        mode = self._mode_key(link, list(modes))
        changed = await self._set_mode(link, mode)
        return self._ack(
            command.uav_id,
            changed,
            f"mode {mode} {'requested' if changed else 'change failed'}",
        )

    async def _set_mode(self, link: _VehicleLink, mode: str) -> bool:
        try:
            mapping = link.conn.mode_mapping() or {}
        except Exception:
            mapping = {}
        if mode not in mapping:
            return False
        try:
            await asyncio.wait_for(
                asyncio.to_thread(link.conn.set_mode, mode), timeout=5.0
            )
            return True
        except Exception:
            return False

    def _mode_key(self, link: _VehicleLink, wanted: list[str]) -> str:
        try:
            mapping = link.conn.mode_mapping() or {}
        except Exception:
            mapping = {}
        keys = list(mapping)
        for name in wanted:
            if name in keys:
                return name
        for name in wanted:
            for key in keys:
                if name.lower() in key.lower():
                    return key
        for name in wanted:
            for key in keys:
                if key.lower() in name.lower():
                    return key
        return wanted[0]

    def _ack(self, uid: str, accepted: bool, reason: str) -> Ack:
        link = self._links[uid]
        link.ack_counter += 1
        return Ack(
            uav_id=uid,
            accepted=accepted,
            at_s=self._clock,
            reason=reason,
            ack_id=f"mav-{uid}-{link.ack_counter:06d}",
        )


class ArduPilotHAL(MavlinkHAL):
    backend_name = "ardupilot"
    hold_modes = ("LOITER", "POSHOLD")
    rtl_modes = ("RTL", "SMART_RTL")
    land_modes = ("LAND",)
    setpoint_refresh_s = 1.0  # below ArduPilot's default 3 s GUID_TIMEOUT


class PX4HAL(MavlinkHAL):
    backend_name = "px4"
    hold_modes = ("LOITER", "POSCTL", "HOLD")
    rtl_modes = ("RTL",)
    land_modes = ("LAND",)
    takeoff_command = 22
    setpoint_refresh_s = 0.1  # PX4 OFFBOARD: stream at 10 Hz (guidance: 10-50 Hz)
    # PX4 streams several Mbit/s of MAVLink; a 1 Hz drain loses heartbeats to
    # UDP buffer overflow.  10 Hz keeps up (verified in PX4 SITL).
    max_tick_dt_s = 0.1


def create_mavlink_hal(
    app: AppConfig,
    origin: GeoPoint,
    homes: dict[str, Vec3],
) -> MavlinkHAL:
    if app.backend.type == "px4":
        return PX4HAL(app, origin, homes)
    return ArduPilotHAL(app, origin, homes)
