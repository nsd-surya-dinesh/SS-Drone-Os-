"""The single SwarmController.

One authoritative FleetState, one MissionController, one SafetyKernel and one
AutopilotHAL.  The controller runs a deterministic fixed-step control loop:

    advance world -> ingest telemetry -> mesh/relays -> faults -> observations
    -> allocation -> arming -> navigation -> safety -> HAL -> metrics/audit

Backends only change how telemetry and commands cross the HAL boundary; the
mission logic above it is identical for simulation, ArduPilot SITL and PX4 SITL.
"""

from __future__ import annotations

import asyncio
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Optional

from .config import AppConfig
from .core.fleet_state import FleetState
from .core.geo import geodetic_to_enu
from .core.models import (
    Ack,
    AuthorizationScope,
    CommandKind,
    FaultEvent,
    FlightCommand,
    FlightMode,
    MissionSpec,
    MissionStatus,
    ObservationEvent,
    PoseSetpoint,
    ScenarioEvent,
    Vec3,
)
from .hal.base import AutopilotHAL
from .hal.simulation import SimulationHAL
from .mesh.relay_manager import RelayManager
from .mesh.rf_model import RFConfig
from .mesh.routing import BASE_NODE, MeshNetwork
from .mission.controller import MissionController
from .observability.audit_log import AuditLog
from .observability.metrics import MetricsCollector
from .safety.authorization import (
    autonomy_authorization,
    emergency_authorization,
    operator_authorization,
)
from .safety.kernel import SafetyKernel
from .swarm.fault_rtb import FaultAction, FaultAndRTBManager
from .swarm.path_deconflict import PathPlanner
from .swarm.task_allocator import TaskAllocator


@dataclass
class TickReport:
    time_s: float
    mission_status: MissionStatus
    frames: int = 0
    observations: int = 0
    faults: int = 0
    commands_sent: int = 0
    commands_rejected: int = 0
    commands_deferred: int = 0
    relay_phase: Optional[str] = None
    packet_delivery_ratio: Optional[float] = None
    metrics: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        return {
            "time_s": round(self.time_s, 3),
            "mission_status": self.mission_status.value,
            "frames": self.frames,
            "observations": self.observations,
            "faults": self.faults,
            "commands_sent": self.commands_sent,
            "commands_rejected": self.commands_rejected,
            "commands_deferred": self.commands_deferred,
            "relay_phase": self.relay_phase,
            "packet_delivery_ratio": self.packet_delivery_ratio,
        }


class SwarmController:
    """Single controller for the whole fleet."""

    def __init__(
        self,
        app: AppConfig,
        hal: Optional[AutopilotHAL] = None,
        audit_path: Optional[str | Path] = None,
        audit_fsync: bool = False,
    ) -> None:
        self.app = app
        base = app.fleet.base or (app.mission.base if app.mission else None)
        if base is None:
            raise ValueError("no base position configured")
        self.mission_spec = app.mission or MissionSpec(
            id="default",
            name="Default SS Drone OS mission",
            origin=base,
            base=base,
            geofence_radius_m=app.safety.geofence_radius_m,
            max_altitude_m=app.safety.max_altitude_m,
            min_separation_m=app.safety.min_separation_m,
            battery_reserve_fraction=app.safety.battery_reserve_fraction,
            autonomous_arming=False,
        )
        self.origin = self.mission_spec.origin
        self.base_enu = geodetic_to_enu(self.mission_spec.base, self.origin)
        self.fleet = FleetState(
            origin=self.origin,
            base_enu=self.base_enu,
            geofence_radius_m=app.safety.geofence_radius_m,
            max_altitude_m=app.safety.max_altitude_m,
            min_separation_m=app.safety.min_separation_m,
        )
        specs = sorted(app.fleet.uavs, key=lambda s: s.id)
        self.homes: dict[str, Vec3] = {}
        for i, spec in enumerate(specs):
            angle = 2.0 * math.pi * i / max(1, len(specs))
            home = self.base_enu + Vec3(
                math.cos(angle) * app.fleet.pad_spacing_m,
                math.sin(angle) * app.fleet.pad_spacing_m,
                0.0,
            )
            self.homes[spec.id] = home
            self.fleet.add_uav(spec, home)

        self.audit = AuditLog(
            audit_path or app.observability.audit_path, fsync=audit_fsync
        )
        self.hal = hal or self._build_hal()
        self.metrics = MetricsCollector()
        self.safety = SafetyKernel(
            app.safety,
            self.fleet,
            self.audit,
            hardware_backend=(not self.hal.is_simulated)
            and (not app.backend.mavlink.sitl),
            hardware_confirmed=app.hardware_confirmed,
            allow_autonomous_arming=(
                self.mission_spec.autonomous_arming and self.hal.is_simulated
            ),
        )
        rf = RFConfig.from_mesh_config(app.mesh)
        self.mesh = MeshNetwork(
            rf,
            seed=app.backend.seed,
            ttl=app.mesh.ttl,
            store_forward_max_age_s=app.mesh.store_forward_max_age_s,
        )
        self.relay_ids = [s.id for s in specs if s.role.value == "relay"]
        self.relays = RelayManager(
            self.relay_ids,
            rf,
            self.base_enu,
            seed=app.backend.seed,
            handoff_margin_db=app.mesh.relay_handoff_margin_db,
            min_route_quality=app.mesh.relay_trigger_quality,
        )
        self.allocator = TaskAllocator(
            app.safety, reserve_fraction=self.mission_spec.battery_reserve_fraction
        )
        self.planner = PathPlanner(self.fleet, app.safety)
        self.faults = FaultAndRTBManager(
            app.safety,
            heartbeat_timeout_s=app.backend.mavlink.heartbeat_timeout_s,
        )
        self.mission = MissionController(
            self.mission_spec, self.fleet, self.allocator, self.audit
        )

        self.dt_s = app.backend.dt_s
        if (
            not self.hal.is_simulated
            and self.hal.max_tick_dt_s is not None
            and self.dt_s > self.hal.max_tick_dt_s + 1e-9
        ):
            raise ValueError(
                f"{self.hal.backend_name} backend requires a control tick of at most "
                f"{self.hal.max_tick_dt_s:.2f} s (configured {self.dt_s:.2f} s)"
            )
        self.time_s = 0.0
        self.relay_trigger_quality = app.mesh.relay_trigger_quality
        self._tick_count = 0
        self._cmd_seq = 0
        self._next_alloc_s = 0.0
        self._relay_targets: dict[str, Vec3] = {}
        self._path_goal: dict[str, Vec3] = {}
        self._last_setpoint_s: dict[str, float] = {}
        self._last_setpoint_target: dict[str, Vec3] = {}
        self._held: set[str] = set()
        self._last_hold_s: dict[str, float] = {}
        self._rejected_until: dict[str, float] = {}
        self._rejections: dict[str, int] = {}
        self._arm_requested_at: dict[str, float] = {}
        self._finalized = False
        self._started = False
        self._reports: list[TickReport] = []

    # -- construction helpers --------------------------------------------

    def _build_hal(self) -> AutopilotHAL:
        if self.app.backend.type == "simulation":
            return SimulationHAL(
                specs=list(self.app.fleet.uavs),
                homes=self.homes,
                seed=self.app.backend.seed,
                position_noise_m=self.app.backend.position_noise_m,
                failsafe_timeout_s=30.0,
                camera_targets={},
            )
        from .hal.mavlink import create_mavlink_hal

        return create_mavlink_hal(self.app, self.origin, self.homes)

    def _next_cmd_id(self, prefix: str) -> str:
        self._cmd_seq += 1
        return f"{prefix}-{self._cmd_seq:06d}"

    # -- lifecycle --------------------------------------------------------

    async def start(self) -> None:
        if self._started:
            return
        await self.hal.connect()
        self.mission.initialize(0.0)
        if isinstance(self.hal, SimulationHAL):
            self.hal.set_camera_targets(self.fleet.poi_positions)
        self._started = True
        hal_info = {}
        if hasattr(self.hal, "vehicle_info"):
            hal_info = self.hal.vehicle_info()  # type: ignore[attr-defined]
        self.audit.append(
            "controller.started",
            {
                "backend": self.hal.backend_name,
                "uavs": self.fleet.uav_ids(),
                "origin": self.origin.model_dump(),
                "geofence_radius_m": self.fleet.geofence_radius_m,
                "hal_info": hal_info,
            },
            0.0,
            actor="swarm-controller",
        )

    async def shutdown(self) -> None:
        await self.hal.disconnect()
        self.audit.append(
            "controller.stopped",
            {
                "time_s": self.time_s,
                "mission": self.mission.summary(),
                "metrics": self.metrics.to_dict(),
            },
            self.time_s,
            actor="swarm-controller",
        )
        self.audit.close()

    async def run(
        self,
        duration_s: Optional[float] = None,
        dt_s: Optional[float] = None,
        on_tick: Optional[Callable[[TickReport], None]] = None,
        landing_grace_s: float = 240.0,
    ) -> dict:
        await self.start()
        duration = (
            duration_s if duration_s is not None else self.mission_spec.duration_s
        )
        dt = dt_s or self.dt_s
        hard_limit = duration
        landing_deadline: Optional[float] = None
        now = 0.0
        while now < hard_limit:
            now += dt
            report = await self.tick(now, dt)
            if on_tick is not None:
                on_tick(report)
            if not self.hal.is_simulated:
                # Hardware/SITL must run in real time so link timeouts and MAVLink
                # heartbeats stay consistent with the controller clock.
                await asyncio.sleep(dt)
            if self._finalized:
                if landing_deadline is None:
                    landing_deadline = now + landing_grace_s
                    hard_limit = max(hard_limit, landing_deadline)
                if self._all_grounded() or now >= landing_deadline:
                    break
        await self.shutdown()
        return self.metrics.to_dict()

    # -- control loop -----------------------------------------------------

    async def tick(
        self, now_s: Optional[float] = None, dt_s: Optional[float] = None
    ) -> TickReport:
        if not self._started:
            await self.start()
        dt = dt_s or self.dt_s
        now = self.time_s + dt if now_s is None else now_s
        sent0 = self.metrics.commands_sent
        rejected0 = self.metrics.commands_rejected
        deferred0 = self.metrics.commands_deferred

        await self.hal.advance(dt, now)
        frames = await self.hal.collect_telemetry()
        for frame in frames:
            self.fleet.update_from_telemetry(frame, now)
        heartbeats = await self.hal.heartbeats()
        for uid, hb in heartbeats.items():
            self.fleet.record_heartbeat(uid, hb)
        camera_frames = await self.hal.collect_camera()
        self.mission.ingest_camera(camera_frames)
        if isinstance(self.hal, SimulationHAL):
            self.hal.set_camera_targets(self.fleet.poi_positions)

        due_events = self.mission.process_events(now)
        for event in due_events:
            self._handle_scenario_event(event, now)
        if any(e.type == "inject_poi" for e in due_events):
            self._next_alloc_s = now

        self._update_mesh()
        relay_phase = await self._update_relays(now)
        fault_events, fault_actions = self._update_faults(now, heartbeats)
        self.mission.release_unavailable(now)
        observations = self.mission.update_observations(now)
        # Once the mission is finalized, navigation decisions (including the
        # no-goal HOLD fallback) must not override the RTL command.
        if self.mission.status == MissionStatus.PAUSED:
            for uav in sorted(self.fleet.airborne(), key=lambda u: u.uav_id):
                await self._hold_if_needed(uav, now)
        elif not self._finalized:
            self._allocate(now)
            await self._arm_pending(now)
            await self._navigate(now)
        await self._apply_fault_actions(fault_actions, now)

        for alert in self.safety.monitor(now):
            self.audit.append(
                "safety.monitor_alert",
                {
                    "kind": alert.kind,
                    "uav_id": alert.uav_id,
                    "severity": alert.severity.value,
                    "detail": alert.detail,
                },
                now,
                actor="swarm-controller",
            )

        status = self.mission.evaluate(now)
        if status in (MissionStatus.COMPLETED, MissionStatus.ABORTED) and not self._finalized:
            await self._finalize(now, status)

        self._send_mesh_packets(now)
        self.mesh.flush(now)
        recovery = (
            self.relays.recovery_times_s[-1] if self.relays.recovery_times_s else None
        )
        snapshot = self.metrics.observe(
            now_s=now,
            fleet=self.fleet,
            coverage_pct=self.mission.coverage_pct(),
            completion_pct=self.mission.completion_pct(),
            mesh_summary=self.mesh.summary(),
            relay_recovery_s=recovery,
            observations=len(self.mission.observation_events),
            fault_events=len(self.faults.events),
        )
        self.time_s = now
        self._tick_count += 1
        if self._tick_count % 10 == 0:
            self.audit.append(
                "mission.tick",
                {
                    "time_s": round(now, 2),
                    "status": status.value,
                    "coverage_pct": snapshot.coverage_pct,
                    "pdr": snapshot.packet_delivery_ratio,
                    "airborne": snapshot.airborne_uavs,
                    "queued_packets": snapshot.packets_queued,
                },
                now,
                actor="swarm-controller",
            )
        report = TickReport(
            time_s=now,
            mission_status=status,
            frames=len(frames),
            observations=len(observations),
            faults=len(fault_events),
            commands_sent=self.metrics.commands_sent - sent0,
            commands_rejected=self.metrics.commands_rejected - rejected0,
            commands_deferred=self.metrics.commands_deferred - deferred0,
            relay_phase=relay_phase,
            packet_delivery_ratio=snapshot.packet_delivery_ratio,
            metrics=snapshot.to_dict(),
        )
        self._reports.append(report)
        return report

    def _all_grounded(self) -> bool:
        for uav in self.fleet.uavs.values():
            if uav.mode.value in ("standby", "charging", "armed"):
                continue
            if (
                uav.mode.value in ("fault", "landing")
                and uav.position.z <= uav.home.z + 1.0
            ):
                continue
            return False
        return True

    # -- subsystems -------------------------------------------------------

    def _update_mesh(self) -> None:
        positions = {BASE_NODE: self.base_enu}
        positions.update({uid: u.position for uid, u in self.fleet.uavs.items()})
        healthy = {BASE_NODE} | {
            uid for uid, u in self.fleet.uavs.items() if not u.link_outage
        }
        self.mesh.update(positions, healthy)
        for uid in self.fleet.uavs:
            route = self.mesh.route(uid, BASE_NODE)
            self.fleet.set_link(
                uid,
                route.bottleneck_p if route.reachable else 0.0,
                route.reachable,
            )

    async def _update_relays(self, now_s: float) -> Optional[str]:
        if not self.relay_ids:
            return None
        positions = {BASE_NODE: self.base_enu}
        positions.update({uid: u.position for uid, u in self.fleet.uavs.items()})
        healthy = {BASE_NODE} | {
            uid for uid, u in self.fleet.uavs.items() if not u.link_outage
        }
        available = {
            uid
            for uid in self.relay_ids
            if self.fleet.uav(uid).mode.value not in ("fault", "charging")
            and not self.fleet.uav(uid).link_outage
        }
        decisions = self.relays.update(positions, healthy, now_s, available)
        for decision in decisions:
            if decision.action == "goto" and decision.target is not None:
                self._relay_targets[decision.relay_id] = decision.target
                self._held.discard(decision.relay_id)
            else:
                self._relay_targets.pop(decision.relay_id, None)
        handoff = self.relays.handoff
        return handoff.phase if handoff else None

    def _update_faults(
        self, now_s: float, heartbeats: dict[str, float]
    ) -> tuple[list[FaultEvent], list[FaultAction]]:
        events = self.faults.monitor(self.fleet, heartbeats, now_s)
        actions = self.faults.actions(events, self.fleet, now_s)
        self.faults.update_ground_state(self.fleet, now_s)
        return events, actions

    def _handle_scenario_event(self, event: ScenarioEvent, now_s: float) -> None:
        uid = event.uav_id
        if uid is None:
            return
        uav = self.fleet.uavs.get(uid)
        if uav is None:
            return
        if event.type == "link_outage":
            try:
                self.hal.set_link_outage(uid, True)
            except NotImplementedError:
                pass
            uav.link_outage = True
        elif event.type == "link_restore":
            try:
                self.hal.set_link_outage(uid, False)
            except NotImplementedError:
                pass
            uav.link_outage = False
        elif event.type == "uav_failure" and hasattr(self.hal, "inject_fault"):
            self.hal.inject_fault(uid)  # type: ignore[attr-defined]
        elif event.type == "battery_fault" and hasattr(self.hal, "inject_battery_fault"):
            self.hal.inject_battery_fault(uid)  # type: ignore[attr-defined]
        self.audit.append(
            "scenario.event",
            {"type": event.type, "uav_id": uid, "note": event.note},
            now_s,
            actor="scenario",
        )

    def _allocate(self, now_s: float) -> None:
        pending = self.mission.pending_pois()
        if not pending or now_s < self._next_alloc_s:
            return
        result = self.allocator.allocate(
            self.fleet,
            self.fleet.pois,
            pending,
            self.mission.assignments,
            set(self.relay_ids),
            now_s,
        )
        changed = self.mission.apply_allocation(result, now_s)
        self._next_alloc_s = now_s + 5.0
        if changed or result.preemptions or result.unassigned:
            self.audit.append(
                "mission.allocation",
                {
                    "changed": changed,
                    "preemptions": result.preemptions,
                    "unassigned": result.unassigned,
                    "assignments": len(result.assignments),
                },
                now_s,
                actor="task-allocator",
            )

    async def _arm_pending(self, now_s: float) -> None:
        if self.mission.status != MissionStatus.RUNNING:
            return
        for uav in sorted(self.fleet.uavs.values(), key=lambda u: u.uav_id):
            if uav.armed or uav.mode.value != "standby":
                continue
            if uav.position.z > uav.home.z + 1.0:
                continue
            if uav.battery.remaining_wh <= uav.reserve_wh():
                continue
            has_work = uav.assigned_poi is not None or uav.uav_id in self._relay_targets
            if not has_work:
                continue
            last = self._arm_requested_at.get(uav.uav_id, -math.inf)
            if now_s - last < 5.0:
                continue
            command = self._make_command(
                uav.uav_id, CommandKind.ARM, now_s, reason="mission arming"
            )
            await self._dispatch_command(command, now_s)
            self._arm_requested_at[uav.uav_id] = now_s

    def _goal_for(self, uav) -> Optional[Vec3]:
        if uav.uav_id in self._relay_targets:
            return self._relay_targets[uav.uav_id]
        if uav.assigned_poi is not None:
            return self.fleet.poi_positions.get(uav.assigned_poi)
        return None

    async def _navigate(self, now_s: float) -> None:
        for uav in sorted(self.fleet.uavs.values(), key=lambda u: u.uav_id):
            uid = uav.uav_id
            if uav.mode.value in ("rtl", "landing", "charging", "fault"):
                continue
            if not uav.armed and uav.position.z <= uav.home.z + 1.0:
                continue  # wait for the arming command to be accepted
            if (
                uav.is_airborne
                and uav.spec.role.value != "relay"
                and uid not in self._relay_targets
                and self.mesh.route(uid, BASE_NODE).bottleneck_p
                < self.relay_trigger_quality
            ):
                # Do not outfly the mesh: hold until a relay restores the link.
                await self._hold_if_needed(uav, now_s)
                continue
            goal = self._goal_for(uav)
            if goal is None:
                if uav.is_airborne:
                    await self._hold_if_needed(uav, now_s)
                continue
            self._held.discard(uid)
            if now_s < self._rejected_until.get(uid, -math.inf):
                continue
            goal_stale = (
                uid not in self._path_goal
                or self._path_goal[uid].distance_to(goal) > 5.0
            )
            if not uav.current_path or goal_stale:
                other_paths = {
                    other.uav_id: other.current_path
                    for other in self.fleet.uavs.values()
                    if other.uav_id != uid and other.current_path
                }
                planned = self.planner.plan(
                    uav,
                    goal,
                    other_paths,
                    now_s,
                    exact_altitude=uid in self._relay_targets,
                )
                uav.current_path = planned.waypoints
                self._path_goal[uid] = goal
                self.audit.append(
                    "path.planned", planned.to_dict(), now_s, actor="path-planner"
                )
            while uav.current_path and uav.position.distance_to(uav.current_path[0]) < 6.0:
                uav.current_path.pop(0)
            if not uav.current_path:
                await self._hold_if_needed(uav, now_s)
                continue
            waypoint = uav.current_path[0]
            last_t = self._last_setpoint_s.get(uid)
            last_target = self._last_setpoint_target.get(uid)
            if (
                last_t is not None
                and now_s - last_t < self.hal.setpoint_refresh_s
                and last_target is not None
                and last_target.distance_to(waypoint) < 2.0
            ):
                continue
            setpoint = PoseSetpoint(
                uav_id=uid,
                position_enu=waypoint,
                speed_mps=uav.spec.cruise_speed_mps,
                issued_at_s=now_s,
                expires_at_s=now_s + self.app.safety.command_ttl_s,
                authorization=autonomy_authorization(
                    now_s, ttl_s=self.app.safety.command_ttl_s
                ),
                command_id=self._next_cmd_id("sp"),
            )
            ok = await self._dispatch_setpoint(setpoint, now_s)
            if ok:
                self._last_setpoint_s[uid] = now_s
                self._last_setpoint_target[uid] = waypoint
                self._rejections[uid] = 0
            else:
                self._rejections[uid] = self._rejections.get(uid, 0) + 1
                self._rejected_until[uid] = now_s + min(
                    5.0, float(self._rejections[uid])
                )
                if self._rejections[uid] >= 3:
                    uav.current_path.clear()
                    self._path_goal.pop(uid, None)
                    self._rejections[uid] = 0

    async def _send_hold(self, uav, now_s: float) -> None:
        command = self._make_command(
            uav.uav_id,
            CommandKind.HOLD,
            now_s,
            target=uav.position,
            speed_mps=0.0,
            reason="holding position",
        )
        await self._dispatch_command(command, now_s)

    async def _hold_if_needed(self, uav, now_s: float) -> None:
        """Hold commands are refreshed so the onboard command-age failsafe stays fed."""
        uid = uav.uav_id
        last = self._last_hold_s.get(uid)
        if uid in self._held and last is not None and now_s - last < self.hal.hold_refresh_s:
            return
        await self._send_hold(uav, now_s)
        self._held.add(uid)
        self._last_hold_s[uid] = now_s

    async def _apply_fault_actions(
        self, actions: list[FaultAction], now_s: float
    ) -> None:
        for action in actions:
            uav = self.fleet.uavs.get(action.uav_id)
            if uav is None:
                continue
            if action.kind in ("rtl", "land"):
                self.mission.assignments.pop(uav.uav_id, None)
                uav.assigned_poi = None
                uav.current_path.clear()
                self._relay_targets.pop(uav.uav_id, None)
                kind = CommandKind.RTL if action.kind == "rtl" else CommandKind.LAND
                command = self._make_command(
                    uav.uav_id,
                    kind,
                    now_s,
                    target=uav.home,
                    scope=AuthorizationScope.EMERGENCY,
                    reason=action.reason,
                )
                await self._dispatch_command(command, now_s)
            elif action.kind == "hold":
                command = self._make_command(
                    uav.uav_id,
                    CommandKind.HOLD,
                    now_s,
                    target=uav.position,
                    speed_mps=0.0,
                    scope=AuthorizationScope.EMERGENCY,
                    reason=action.reason,
                )
                await self._dispatch_command(command, now_s)
            elif action.kind == "relay_reassign":
                self._relay_targets.pop(uav.uav_id, None)
                uav.current_path.clear()

    async def _finalize(self, now_s: float, status: MissionStatus) -> None:
        scope = (
            AuthorizationScope.MISSION_AUTONOMY
            if self.safety.policy.allowed(CommandKind.RTL, AuthorizationScope.MISSION_AUTONOMY)
            else AuthorizationScope.EMERGENCY
        )
        for uav in sorted(self.fleet.uavs.values(), key=lambda u: u.uav_id):
            self.mission.assignments.pop(uav.uav_id, None)
            uav.assigned_poi = None
            uav.current_path.clear()
            self._relay_targets.pop(uav.uav_id, None)
            if uav.mode.value in ("standby", "charging") or uav.position.z <= uav.home.z + 1.0:
                continue
            command = self._make_command(
                uav.uav_id,
                CommandKind.RTL,
                now_s,
                target=uav.home,
                scope=scope,
                reason=f"mission {status.value}",
            )
            await self._dispatch_command(command, now_s)
        self._finalized = True
        self.audit.append(
            "mission.finalized",
            {"status": status.value, "rtl_scope": scope.value},
            now_s,
            actor="swarm-controller",
        )

    # -- dispatch (every command passes the SafetyKernel) -----------------

    def _make_command(
        self,
        uav_id: str,
        kind: CommandKind,
        now_s: float,
        target: Optional[Vec3] = None,
        speed_mps: Optional[float] = None,
        scope: AuthorizationScope = AuthorizationScope.MISSION_AUTONOMY,
        reason: str = "",
        altitude_m: Optional[float] = None,
    ) -> FlightCommand:
        uav = self.fleet.uav(uav_id)
        if scope == AuthorizationScope.OPERATOR:
            auth = operator_authorization("operator", now_s)
        elif scope == AuthorizationScope.EMERGENCY:
            auth = emergency_authorization(now_s)
        else:
            auth = autonomy_authorization(now_s, ttl_s=max(5.0, self.app.safety.command_ttl_s))
        return FlightCommand(
            command_id=self._next_cmd_id(kind.value),
            uav_id=uav_id,
            kind=kind,
            issued_at_s=now_s,
            expires_at_s=now_s + self.app.safety.command_ttl_s,
            authorization=auth,
            target=target,
            speed_mps=(uav.spec.cruise_speed_mps if speed_mps is None else speed_mps),
            altitude_m=altitude_m,
            reason=reason,
        )

    def _route_ok(self, uav_id: str) -> bool:
        uav = self.fleet.uavs.get(uav_id)
        if uav is None or uav.link_outage:
            return False
        return self.mesh.route(uav_id, BASE_NODE).reachable

    async def _dispatch_command(self, command: FlightCommand, now_s: float) -> bool:
        verdict = self.safety.validate_command(command, now_s)
        if not verdict.approved:
            self.metrics.record_command(rejected=True)
            return False
        if not self._route_ok(command.uav_id) and command.kind not in (
            CommandKind.HOLD,
            CommandKind.RTL,
            CommandKind.LAND,
        ):
            self.metrics.record_command(deferred=True)
            self.audit.append(
                "command.deferred",
                {"command_id": command.command_id, "kind": command.kind.value,
                 "uav_id": command.uav_id, "reason": "no mesh route"},
                now_s,
                actor="swarm-controller",
            )
            return False
        ack: Ack = await self.hal.send_command(command)
        if ack.accepted:
            self.metrics.record_command(sent=True)
        else:
            self.metrics.record_command(rejected=True)
        self.audit.append(
            "hal.command_ack",
            {
                "command_id": command.command_id,
                "kind": command.kind.value,
                "uav_id": command.uav_id,
                "accepted": ack.accepted,
                "ack_id": ack.ack_id,
                "reason": ack.reason,
            },
            now_s,
            actor="hal",
        )
        return ack.accepted

    async def _dispatch_setpoint(self, setpoint: PoseSetpoint, now_s: float) -> bool:
        verdict = self.safety.validate_setpoint(setpoint, now_s)
        if not verdict.approved:
            self.metrics.record_command(rejected=True)
            return False
        if not self._route_ok(setpoint.uav_id):
            self.metrics.record_command(deferred=True)
            self.audit.append(
                "setpoint.deferred",
                {"uav_id": setpoint.uav_id, "reason": "no mesh route"},
                now_s,
                actor="swarm-controller",
            )
            return False
        ack: Ack = await self.hal.send_setpoint(setpoint)
        if ack.accepted:
            self.metrics.record_command(sent=True)
        else:
            self.metrics.record_command(rejected=True)
        self.audit.append(
            "hal.setpoint_ack",
            {
                "uav_id": setpoint.uav_id,
                "command_id": setpoint.command_id,
                "accepted": ack.accepted,
                "ack_id": ack.ack_id,
                "reason": ack.reason,
                "target": setpoint.position_enu.to_dict(),
            },
            now_s,
            actor="hal",
        )
        return ack.accepted

    def _send_mesh_packets(self, now_s: float) -> None:
        for uav in sorted(self.fleet.uavs.values(), key=lambda u: u.uav_id):
            if uav.uav_id not in self.mesh.positions:
                continue
            packet = self.mesh.new_packet(
                uav.uav_id,
                BASE_NODE,
                now_s,
                kind="telemetry",
                ttl=4,
                payload={
                    "mode": uav.mode.value,
                    "battery_pct": round(uav.battery.pct, 2),
                    "link": round(uav.link_quality, 3),
                },
            )
            self.mesh.send(packet, now_s)

    # -- operator interface ----------------------------------------------

    async def emergency_hold(self, principal: str = "operator") -> list[bool]:
        auth = operator_authorization(principal, self.time_s)
        verdicts = self.safety.emergency_hold(self.time_s, auth)
        results: list[bool] = []
        for verdict in verdicts:
            if verdict.approved and verdict.command is not None:
                ack = await self.hal.send_command(verdict.command)
                results.append(ack.accepted)
            else:
                results.append(False)
        self.pause_mission(self.time_s)
        self.audit.append(
            "operator.emergency_hold",
            {"principal": principal, "commands": len(verdicts), "accepted": sum(results)},
            self.time_s,
            actor="operator-interface",
        )
        return results

    async def arm_all(self, principal: str = "operator") -> list[bool]:
        """Operator-authorized arming (never autonomous, never a hardware default)."""
        auth = operator_authorization(principal, self.time_s)
        results: list[bool] = []
        for uav in sorted(self.fleet.uavs.values(), key=lambda u: u.uav_id):
            if uav.armed or uav.position.z > uav.home.z + 1.0:
                continue
            command = FlightCommand(
                command_id=self._next_cmd_id("arm"),
                uav_id=uav.uav_id,
                kind=CommandKind.ARM,
                issued_at_s=self.time_s,
                expires_at_s=self.time_s + self.app.safety.command_ttl_s,
                authorization=auth,
                speed_mps=0.0,
                reason="operator arming",
            )
            results.append(await self._dispatch_command(command, self.time_s))
        self.audit.append(
            "operator.arm_all",
            {"principal": principal, "accepted": sum(results), "attempted": len(results)},
            self.time_s,
            actor="operator-interface",
        )
        return results

    async def request_rtl_all(self, principal: str = "operator") -> list[bool]:
        auth = operator_authorization(principal, self.time_s)
        verdicts = self.safety.request_rtl_all(self.time_s, auth)
        results: list[bool] = []
        for verdict in verdicts:
            if verdict.approved and verdict.command is not None:
                ack = await self.hal.send_command(verdict.command)
                results.append(ack.accepted)
            else:
                results.append(False)
        self.mission.abort("operator RTL ALL", self.time_s)
        self.audit.append(
            "operator.rtl_all",
            {"principal": principal, "commands": len(verdicts), "accepted": sum(results)},
            self.time_s,
            actor="operator-interface",
        )
        return results

    def pause_mission(self, now_s: float) -> None:
        if self.mission.status == MissionStatus.RUNNING:
            self.mission.status = MissionStatus.PAUSED
            self.audit.append(
                "mission.paused", {"reason": "operator"}, now_s, actor="operator-interface"
            )

    def resume_mission(self, now_s: float) -> None:
        if self.mission.status == MissionStatus.PAUSED:
            self.mission.status = MissionStatus.RUNNING
            self.audit.append(
                "mission.resumed", {"reason": "operator"}, now_s, actor="operator-interface"
            )

    @property
    def finalized(self) -> bool:
        return self._finalized

    def all_grounded(self) -> bool:
        return self._all_grounded()

    # -- reporting --------------------------------------------------------

    def status(self) -> dict:
        hal_info = {}
        if hasattr(self.hal, "vehicle_info"):
            hal_info = self.hal.vehicle_info()  # type: ignore[attr-defined]
        return {
            "time_s": self.time_s,
            "backend": self.hal.backend_name,
            "hal": hal_info,
            "mission": self.mission.summary(),
            "fleet": self.fleet.snapshot(),
            "metrics": self.metrics.to_dict(),
            "mesh": self.mesh.summary(),
            "relays": self.relays.summary(),
            "faults": self.faults.summary(),
            "safety": {
                "hardware_backend": not self.hal.is_simulated,
                "hardware_confirmed": self.app.hardware_confirmed,
                "autonomy_enabled": self.app.safety.autonomy_enabled,
                "autonomous_arming": self.safety.policy.allow_autonomous_arming,
            },
        }

    def write_metrics(self, path: str | Path) -> Path:
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(self.status(), indent=2, default=str), encoding="utf-8")
        return out
