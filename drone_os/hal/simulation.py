"""Deterministic multi-UAV simulation backend.

The simulation is a genuine kinematics + energy model, not a scripted playback:
every UAV integrates position from velocity limits, drains battery from the
power model, can lose its link, and has an onboard failsafe that returns it
home when commands stop arriving.  A fixed seed and fixed time step make runs
reproducible.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Optional

from ..core.models import (
    Ack,
    AIRBORNE_MODES,
    BatteryState,
    CommandKind,
    FlightCommand,
    FlightMode,
    PoseSetpoint,
    TelemetryFrame,
    UAVSpec,
    Vec3,
)
from .base import AutopilotHAL, CameraDetection, CameraFrame


@dataclass
class _SimEntity:
    spec: UAVSpec
    home: Vec3
    position: Vec3
    battery: BatteryState
    index: int
    rng: random.Random
    velocity: Vec3 = field(default_factory=Vec3)
    heading_deg: float = 0.0
    mode: FlightMode = FlightMode.STANDBY
    armed: bool = False
    target: Optional[Vec3] = None
    target_speed_mps: float = 8.0
    yaw_deg: Optional[float] = None
    last_heartbeat_s: float = 0.0
    last_command_s: float = 0.0
    link_outage: bool = False
    charger: bool = True
    fault_reason: Optional[str] = None
    camera_frame_id: int = 0
    failsafe_events: int = 0


class SimulationHAL(AutopilotHAL):
    """Kinematic multi-UAV simulation backend."""

    backend_name = "simulation"
    is_simulated = True

    def __init__(
        self,
        specs: list[UAVSpec],
        homes: dict[str, Vec3],
        seed: int = 42,
        position_noise_m: float = 0.0,
        failsafe_timeout_s: float = 30.0,
        camera_targets: Optional[dict[str, Vec3]] = None,
    ) -> None:
        if not specs:
            raise ValueError("simulation needs at least one UAV")
        self.seed = seed
        self.position_noise_m = position_noise_m
        self.failsafe_timeout_s = failsafe_timeout_s
        self._entities: dict[str, _SimEntity] = {}
        for i, spec in enumerate(sorted(specs, key=lambda s: s.id)):
            if spec.id not in homes:
                raise ValueError(f"missing home position for {spec.id}")
            self._entities[spec.id] = _SimEntity(
                spec=spec,
                home=homes[spec.id],
                position=homes[spec.id],
                battery=BatteryState(
                    capacity_wh=spec.capacity_wh,
                    remaining_wh=spec.capacity_wh,
                    nominal_voltage_v=spec.nominal_voltage_v,
                ),
                index=i,
                rng=random.Random(seed * 1000 + i),
                charger=spec.charger,
            )
        self._now = 0.0
        self._ack_counter = 0
        self._camera_targets = dict(camera_targets or {})
        self._connected = False
        self._camera_buffer: list[CameraFrame] = []

    # -- lifecycle --------------------------------------------------------

    async def connect(self) -> None:
        self._connected = True

    async def disconnect(self) -> None:
        self._connected = False

    def set_camera_targets(self, targets: dict[str, Vec3]) -> None:
        self._camera_targets = dict(targets)

    def set_link_outage(self, uav_id: str, outage: bool) -> None:
        entity = self._entity(uav_id)
        entity.link_outage = outage

    def inject_fault(self, uav_id: str, reason: str = "injected autopilot failure") -> None:
        entity = self._entity(uav_id)
        entity.mode = FlightMode.FAULT
        entity.fault_reason = reason
        entity.target = None

    def inject_battery_fault(self, uav_id: str, remaining_fraction: float = 0.1) -> None:
        entity = self._entity(uav_id)
        entity.battery.remaining_wh = entity.battery.capacity_wh * max(
            0.0, min(1.0, remaining_fraction)
        )

    def failsafe_event_count(self) -> int:
        return sum(e.failsafe_events for e in self._entities.values())

    # -- helpers ----------------------------------------------------------

    def _entity(self, uav_id: str) -> _SimEntity:
        try:
            return self._entities[uav_id]
        except KeyError as exc:
            raise KeyError(f"unknown simulated UAV: {uav_id}") from exc

    def _next_ack_id(self) -> str:
        self._ack_counter += 1
        return f"sim-ack-{self._ack_counter:06d}"

    @property
    def now_s(self) -> float:
        return self._now

    # -- telemetry --------------------------------------------------------

    async def collect_telemetry(self) -> list[TelemetryFrame]:
        frames: list[TelemetryFrame] = []
        for uid in sorted(self._entities):
            e = self._entities[uid]
            if e.link_outage:
                continue
            noise = Vec3()
            if self.position_noise_m > 0:
                noise = Vec3(
                    e.rng.gauss(0.0, self.position_noise_m),
                    e.rng.gauss(0.0, self.position_noise_m),
                    e.rng.gauss(0.0, self.position_noise_m * 0.5),
                )
            frames.append(
                TelemetryFrame(
                    uav_id=uid,
                    timestamp_s=self._now,
                    position=e.position + noise,
                    velocity=e.velocity,
                    heading_deg=e.heading_deg,
                    battery_remaining_wh=e.battery.remaining_wh,
                    battery_pct=e.battery.pct,
                    voltage_v=e.battery.voltage_v,
                    mode=e.mode,
                    armed=e.armed,
                    gps_valid=True,
                    satellites=14,
                    link_quality=0.0 if e.link_outage else 1.0,
                    source="simulation",
                )
            )
        return frames

    async def heartbeats(self) -> dict[str, float]:
        return {uid: e.last_heartbeat_s for uid, e in self._entities.items()}

    async def collect_camera(self) -> list[CameraFrame]:
        frames, self._camera_buffer = self._camera_buffer, []
        return frames

    # -- command path -----------------------------------------------------

    async def send_setpoint(self, setpoint: PoseSetpoint) -> Ack:
        e = self._entities.get(setpoint.uav_id)
        if e is None:
            return Ack(setpoint.uav_id, False, self._now, "unknown UAV", self._next_ack_id())
        if e.link_outage:
            return Ack(setpoint.uav_id, False, self._now, "link down", self._next_ack_id())
        if setpoint.is_expired(self._now):
            return Ack(setpoint.uav_id, False, self._now, "setpoint expired", self._next_ack_id())
        if not setpoint.position_enu.is_finite():
            return Ack(setpoint.uav_id, False, self._now, "non-finite setpoint", self._next_ack_id())
        if e.mode == FlightMode.FAULT:
            return Ack(setpoint.uav_id, False, self._now, "UAV in fault", self._next_ack_id())
        if not e.armed:
            return Ack(setpoint.uav_id, False, self._now, "UAV disarmed", self._next_ack_id())

        e.target = setpoint.position_enu
        e.target_speed_mps = max(0.5, setpoint.speed_mps)
        e.yaw_deg = setpoint.yaw_deg
        e.last_command_s = self._now
        if e.mode in (FlightMode.STANDBY, FlightMode.ARMED):
            e.mode = FlightMode.TAKEOFF
        elif e.mode == FlightMode.HOLD:
            e.mode = FlightMode.FLYING
        return Ack(setpoint.uav_id, True, self._now, "setpoint accepted", self._next_ack_id())

    async def send_command(self, command: FlightCommand) -> Ack:
        e = self._entities.get(command.uav_id)
        if e is None:
            return Ack(command.uav_id, False, self._now, "unknown UAV", self._next_ack_id())
        if command.is_expired(self._now):
            return Ack(command.uav_id, False, self._now, "command expired", self._next_ack_id())
        if e.link_outage:
            return Ack(command.uav_id, False, self._now, "link down", self._next_ack_id())
        e.last_command_s = self._now

        kind = command.kind
        if kind == CommandKind.ARM:
            e.armed = True
            e.mode = FlightMode.ARMED
        elif kind == CommandKind.DISARM:
            if e.mode in AIRBORNE_MODES or e.position.z > e.home.z + 1.0:
                return Ack(
                    command.uav_id, False, self._now, "refusing disarm while airborne",
                    self._next_ack_id(),
                )
            e.armed = False
            e.mode = FlightMode.STANDBY
        elif kind == CommandKind.HOLD:
            e.mode = FlightMode.HOLD
            e.target = e.position
        elif kind == CommandKind.RTL:
            e.mode = FlightMode.RTL
            e.target = e.home
        elif kind == CommandKind.LAND:
            e.mode = FlightMode.LANDING
            e.target = e.home
        elif kind == CommandKind.TAKEOFF:
            alt = command.altitude_m if command.altitude_m is not None else e.position.z + 10.0
            e.mode = FlightMode.TAKEOFF
            e.target = Vec3(e.position.x, e.position.y, alt)
        elif kind == CommandKind.GOTO and command.target is not None:
            e.target = command.target
            e.mode = FlightMode.FLYING if e.position.z > e.home.z + 1 else FlightMode.TAKEOFF
        else:
            return Ack(command.uav_id, False, self._now, "unsupported command", self._next_ack_id())
        return Ack(command.uav_id, True, self._now, "command accepted", self._next_ack_id())

    # -- world advance ----------------------------------------------------

    async def advance(self, dt_s: float, now_s: float) -> None:
        if dt_s <= 0:
            return
        self._now = now_s
        for uid in sorted(self._entities):
            self._step(self._entities[uid], dt_s, now_s)

    def _step(self, e: _SimEntity, dt: float, now: float) -> None:
        if not e.link_outage:
            e.last_heartbeat_s = now

        airborne = e.mode in AIRBORNE_MODES
        # Onboard failsafe: no commands received for too long while flying.
        if (
            airborne
            and now - e.last_command_s > self.failsafe_timeout_s
            and e.mode != FlightMode.FAULT
        ):
            e.mode = FlightMode.RTL
            e.target = e.home
            e.failsafe_events += 1
            e.last_command_s = now  # avoid retriggering every tick

        prev = e.position
        if e.mode == FlightMode.CHARGING:
            e.battery.charge(e.spec.charge_power_w * dt / 3600.0)
            e.velocity = Vec3()
            if e.battery.remaining_wh >= e.battery.capacity_wh - 1e-6:
                e.mode = FlightMode.STANDBY
        elif e.mode in (FlightMode.STANDBY, FlightMode.ARMED):
            e.velocity = Vec3()
        elif e.mode in AIRBORNE_MODES:
            self._integrate_flight(e, dt)
        elif e.mode == FlightMode.LANDING:
            self._integrate_landing(e, dt)
        elif e.mode == FlightMode.FAULT:
            self._integrate_fault(e, dt)

        if dt > 0:
            e.velocity = (e.position - prev) / dt
        hspeed = e.velocity.horizontal_norm()
        if hspeed > 0.05:
            e.heading_deg = math.degrees(math.atan2(e.velocity.x, e.velocity.y)) % 360.0

        if e.mode not in (FlightMode.CHARGING,):
            self._drain_battery(e, dt, hspeed)

        if e.mode not in (FlightMode.STANDBY, FlightMode.CHARGING):
            self._emit_camera(e)

    def _integrate_flight(self, e: _SimEntity, dt: float) -> None:
        if e.target is None:
            e.mode = FlightMode.HOLD
            return
        delta = e.target - e.position
        horizontal = math.hypot(delta.x, delta.y)
        vertical = delta.z
        bm = e.spec.battery_model

        # Vertical phase first when far below the target altitude.
        if e.mode == FlightMode.TAKEOFF and vertical > 1.0:
            climb = min(e.spec.max_climb_mps, vertical / dt)
            e.position = Vec3(e.position.x, e.position.y, e.position.z + climb * dt)
            return
        if e.mode == FlightMode.TAKEOFF:
            e.mode = FlightMode.FLYING if e.target else FlightMode.HOLD

        speed = min(e.target_speed_mps, e.spec.max_speed_mps)
        if horizontal <= 1.0 and abs(vertical) <= 1.0:
            e.position = e.target
            if e.mode == FlightMode.RTL:
                e.mode = FlightMode.LANDING
            else:
                e.mode = FlightMode.HOLD
            return
        if horizontal > 1e-6:
            step = min(horizontal, speed * dt)
            e.position = Vec3(
                e.position.x + delta.x / horizontal * step,
                e.position.y + delta.y / horizontal * step,
                e.position.z,
            )
        if abs(vertical) > 1e-6:
            climb = max(-e.spec.max_climb_mps, min(e.spec.max_climb_mps, vertical / dt))
            e.position = Vec3(e.position.x, e.position.y, e.position.z + climb * dt)
        if e.mode == FlightMode.RTL and e.position.horizontal_distance_to(e.home) < 3.0:
            e.mode = FlightMode.LANDING
            e.target = e.home

    def _integrate_landing(self, e: _SimEntity, dt: float) -> None:
        ground = e.home.z
        if e.position.z > ground + 0.2:
            descent = min(e.spec.max_climb_mps, e.position.z - ground)
            e.position = Vec3(e.position.x, e.position.y, e.position.z - descent * dt)
            if e.position.z < ground:
                e.position = Vec3(e.position.x, e.position.y, ground)
        else:
            e.position = Vec3(e.position.x, e.position.y, ground)
            e.target = None
            near_home = e.position.horizontal_distance_to(e.home) < 5.0
            if e.charger and near_home and e.battery.fraction < 0.95:
                e.mode = FlightMode.CHARGING
            else:
                e.mode = FlightMode.STANDBY
                e.armed = False

    def _integrate_fault(self, e: _SimEntity, dt: float) -> None:
        # A failed autopilot cannot navigate: hold, then descend when out of energy.
        if e.battery.remaining_wh <= 0 and e.position.z > e.home.z + 0.2:
            e.position = Vec3(
                e.position.x, e.position.y, max(e.home.z, e.position.z - 2.0 * dt)
            )

    def _drain_battery(self, e: _SimEntity, dt: float, hspeed: float) -> None:
        bm = e.spec.battery_model
        climb = max(0.0, e.velocity.z)
        power = bm.power_w(hspeed, climb)
        e.battery.drain(power * dt / 3600.0)
        if e.battery.remaining_wh <= 1e-9 and e.mode in AIRBORNE_MODES:
            e.mode = FlightMode.FAULT
            e.fault_reason = "battery exhausted"
            e.target = None

    def _emit_camera(self, e: _SimEntity) -> None:
        if not self._camera_targets:
            return
        detections: list[CameraDetection] = []
        for poi_id, poi_pos in sorted(self._camera_targets.items()):
            dist = e.position.distance_to(poi_pos)
            if dist <= 30.0:
                detections.append(
                    CameraDetection(
                        poi_id=poi_id,
                        position_enu=poi_pos,
                        confidence=max(0.1, 1.0 - dist / 30.0),
                        label="poi",
                    )
                )
        if detections:
            e.camera_frame_id += 1
            self._camera_buffer.append(
                CameraFrame(
                    uav_id=e.spec.id,
                    timestamp_s=self._now,
                    frame_id=e.camera_frame_id,
                    detections=detections,
                )
            )
