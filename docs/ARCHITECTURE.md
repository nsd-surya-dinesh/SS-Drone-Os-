# SS Drone OS - Architecture

## 0. System diagram

```mermaid
flowchart TD
    OP[Operator CLI / dashboard] --> SC[SwarmController: one authoritative loop]
    SC --> FS[FleetState]
    SC --> TA[TaskAllocator]
    SC --> MM[Mesh + RelayManager]
    SC --> FP[FaultAndRTBManager + PathDeconflict]
    SC --> MC[MissionController]
    SC --> SK[SafetyKernel: ALL commands]
    SK --> HAL[AutopilotHAL: ENU only above this line]
    HAL --> SIM[Pure Python simulation]
    HAL --> AP[ArduPilot SITL / MAVLink]
    HAL --> PX[PX4 SITL / MAVLink]
    HAL --> HW[Hardware: disabled / not tested]
    SC --> AUD[Append-only hash-chained audit journal]
    AUD --> MET[Metrics: measured only]
```

Safety architecture: the operator and every autonomous decision submit commands
to the SafetyKernel. No component holds a reference to a HAL backend's command
send method except `SwarmController`, and even that path validates first
(`docs/SAFETY.md`).

## 1. Principle: one controller, one state, one safety path

There is exactly one `SwarmController` (`drone_os/controller.py`), one
`FleetState`, one `MissionController`, one `SafetyKernel` and one
`AutopilotHAL` per running system. Backends do not own mission logic. The
control loop is a fixed-step sequence:

```
advance world
  -> ingest telemetry + heartbeats + camera
  -> scenario events
  -> mesh graph / routes / relay decisions
  -> fault detection and recovery actions
  -> observation events
  -> task allocation
  -> arming
  -> path planning + navigation
  -> SafetyKernel validation
  -> HAL transmission
  -> metrics + audit journal
```

All components are composed by the controller; none of them sends a command to
a vehicle directly.

## 2. Module map

| Layer | Module | Responsibility |
|---|---|---|
| Core | `core/models.py` | `Vec3` (ENU), declarative Pydantic specs, runtime dataclasses, battery model |
| Core | `core/geo.py` | WGS84 <-> ECEF <-> ENU, ENU <-> NED, bearings, haversine |
| Core | `core/fleet_state.py` | single authoritative fleet/poi/hazard state, telemetry ingestion |
| HAL | `hal/base.py` | `AutopilotHAL` contract, capabilities, camera frames |
| HAL | `hal/simulation.py` | deterministic kinematics, energy drain, failsafe, charging, outages |
| HAL | `hal/mavlink.py` | shared MAVLink implementation, ArduPilotHAL, PX4HAL |
| Safety | `safety/kernel.py` | authorization + all command/setpoint checks, emergency actions |
| Safety | `safety/authorization.py` | scopes and the authorization policy |
| Mesh | `mesh/rf_model.py` | link budget, path loss, packet success, ETX, max range |
| Mesh | `mesh/routing.py` | graph, Dijkstra over ETX, packet tracker, TTL/dedup/store-and-forward |
| Mesh | `mesh/relay_manager.py` | relay selection, replacement, two-phase handoff |
| Swarm | `swarm/task_allocator.py` | energy-aware assignment, priority, urgent preemption |
| Swarm | `swarm/path_deconflict.py` | 3D waypoints, hazard detours, geofence clamp, altitude layers |
| Swarm | `swarm/fault_rtb.py` | heartbeat/battery/comm faults, RTL decisions, ground transitions |
| Mission | `mission/controller.py` | lifecycle, observations, dynamic PoIs, completion |
| Observability | `observability/audit_log.py` | append-only hash-chained journal |
| Observability | `observability/metrics.py` | measured KPIs, `None` without evidence |
| UI | `ui/cli.py` | operator run controls, dashboard, audit verification |

## 3. Coordinate contract

- Everything above the HAL uses **local ENU metres** (`Vec3(x=East, y=North,
  z=Up)`) relative to the mission origin.
- HAL backends convert:
  - WGS84 <-> ECEF <-> ENU for telemetry and any global targets;
  - ENU <-> NED for MAVLink setpoints, relative to each vehicle's home.
- Altitudes in the mission/safety envelope are metres above the mission origin
  (a local approximation of AGL). MAVLink telemetry keeps MSL altitude and is
  converted through the WGS84 pipeline.
- PX4/ArduPilot never see ENU directly.

## 4. Time and determinism

- The controller owns the clock. `tick(now_s, dt_s)` advances it by a fixed
  step; the simulation backend uses that same clock.
- The simulation is seeded (`backend.seed`) and all iteration over UAVs, PoIs,
  packets and relays is sorted, so two runs with the same inputs produce
  identical fleet snapshots (covered by `tests/simulation`).
- Hardware/SITL runs are paced with `asyncio.sleep(dt)` so heartbeats, command
  expiry and real time stay consistent. No background threads run in the core.

## 5. HAL boundary

`AutopilotHAL` exposes connect/disconnect, telemetry, heartbeats, setpoints,
commands and camera frames. Backends:

- **Simulation** - integrates position from speed/climb limits, drains the
  battery from the power model, models link outages (no telemetry, stale
  heartbeats), onboard command-age failsafe, landing and charging. It is a
  world model, not a script.
- **ArduPilot / PX4** - one MAVLink connection per UAV (or a shared default),
  ingests `HEARTBEAT`, `GLOBAL_POSITION_INT`, `GPS_RAW_INT`, `BATTERY_STATUS`,
  `SYS_STATUS` and `ATTITUDE`, and transmits `SET_POSITION_TARGET_LOCAL_NED`
  with a position-only type mask plus `COMMAND_LONG`/mode changes. Arming is
  refused unless the HAL's own policy permits it, independent of the kernel.

Backend-specific timing and mode handling are isolated in the HAL: ArduPilot
needs a one-shot takeoff command at climb start; PX4 needs a 10 Hz setpoint
stream, a 10 Hz controller tick and an OFFBOARD request only after the stream
exists. HOLD/LOITER mode changes are throttled to 2 s so they cannot cancel
OFFBOARD.

## 6. Mesh and relays

- The RF model is free-space loss plus a path-loss exponent and per-pair shadow
  term. Packet success is a logistic function of margin; ETX is the expected
  transmissions with bounded retries. A PDR of 1.0 is only ever reported when
  every measured packet was delivered.
- ETX routing is Dijkstra over the link graph. Packets carry TTL, are
  deduplicated by id, and undeliverable packets wait in a bounded
  store-and-forward queue.
- `RelayManager` measures route bottleneck probability. When a node falls below
  `mesh.relay_trigger_quality`, a relay is sent to a computed bridge point.
  Handoff is two-phase: **PREPARE** (incoming relay repositions, backup holds),
  **COMMIT** (link verified, backup released, recovery time recorded), then
  settle. A failed incoming relay is replaced without losing the backup.

## 7. Allocation and planning

- `TaskAllocator` scores feasible UAV/PoI pairs by priority, urgency, ETA and
  battery, and refuses tasks that would eat the emergency reserve after the
  outbound flight, observation hover and return. Urgent PoIs can preempt lower
  priority assignments; the displaced PoI returns to the queue.
- `PathPlanner` assigns altitude layers per UAV, detours around cylindrical
  hazard volumes, clamps to the geofence, and retries at a higher layer when
  the sampled path violates minimum separation from other UAVs' paths.

## 8. Faults and recovery

`FaultAndRTBManager` consumes HAL heartbeats and telemetry:
`COMM_LOST`/`HEARTBEAT_LOST`, `LOW_BATTERY`, `CRITICAL_BATTERY`,
`AUTOPILOT_FAULT`, `RELAY_LOST`. Events are deduplicated while a condition
persists. Actions (`RTL`, `LAND`, `HOLD`, relay reassignment) still go through
the SafetyKernel with an emergency authorization scope. Charging/standby
transitions are recorded from real telemetry modes.

## 9. Observability

- `AuditLog` is an append-only JSONL file. Each record contains the previous
  hash and its own SHA-256, so edits or deletions break `verify()`.
- `MetricsCollector` derives KPIs from the packet tracker, telemetry and command
  acknowledgements. Optional fields remain `None` until measured.

## 10. Extension points

- New autopilot: subclass `MavlinkHAL` or implement `AutopilotHAL`; mission and
  swarm code stay unchanged.
- New planner/allocator: keep the public method signatures used by
  `SwarmController`.
- ROS 2 (optional): wrap the controller in a ROS node outside the core; the core
  imports no ROS packages by design.

## 11. Computer Vision subsystem (Phase 3)

```mermaid
flowchart LR
    CAM[Camera / recorded video] --> CV[CVRunner: preprocess->detect->track]
    CV --> EM[Visual Event Manager: validate, dedup, GPS association]
    EM --> WS[Authenticated WebSocket GCS]
    WS --> DASH[Operator dashboard + review]
    DASH --> MB[CVEventBridge: policy + SafetyKernel]
    MB --> MC[MissionController: audited PoI only]
    MB -. no direct flight commands .-> HAL[AutopilotHAL]
```

CV is a separate process/subsystem. It never imports a HAL for command sending.
All mission influence passes through `CVEventBridge`, `SafetyKernel.validate_visual_event`
and the audited MissionController. Source provenance is preserved end to end.
