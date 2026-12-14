# SS Drone OS - Specification

## 1. Purpose

SS Drone OS is a single-controller disaster-response drone operating system.
The same mission-control core coordinates a fleet in pure simulation,
ArduPilot SITL, PX4 SITL and future hardware. Backends change only how commands
and telemetry cross the AutopilotHAL boundary.

## 2. Functional requirements and status

### 2.1 Core
| Requirement | Implementation | Status |
|---|---|---|
| FleetState | `core/fleet_state.py` | implemented |
| UAV / PoI / HazardZone / Telemetry / Battery / Mission models | `core/models.py` | implemented |
| ENU/NED/WGS84 conversions | `core/geo.py` | implemented, round-trip tested |

### 2.2 Autopilot HAL
| Requirement | Implementation | Status |
|---|---|---|
| Common interface | `hal/base.py` | implemented |
| Deterministic simulation | `hal/simulation.py` | implemented, determinism tested |
| ArduPilot backend | `hal/mavlink.py::ArduPilotHAL` | implemented; MAVLink wire-tested via loopback, live SITL not available |
| PX4 backend | `hal/mavlink.py::PX4HAL` | implemented and validated in PX4 v1.14.3 SITL: telemetry, safety, 10 Hz setpoints, OFFBOARD flight, RTL and landing |
| Telemetry / GPS / battery ingestion | `hal/mavlink.py::_ingest` | implemented and loopback-tested |
| Camera ingestion | `hal/base.py`, simulation | implemented for simulation; MAVLink camera payloads are vendor-specific and not assumed |
| Validated setpoint transmission | `SafetyKernel` + `hal/mavlink.py` | implemented; NED packing loopback-tested |

### 2.3 SafetyKernel
Implemented in `safety/kernel.py`: freshness, NaN/Inf rejection, geofence,
altitude limits, velocity limits, separation, battery reserve, authorization,
command expiration, emergency HOLD, RTL ALL. No command bypass (tested against
the audit journal). Hardware stays disarmed by default. Details in
`docs/SAFETY.md`.

### 2.4 MeshAndRelayManager
Implemented across `mesh/rf_model.py`, `mesh/routing.py`,
`mesh/relay_manager.py`: link budget, range, degradation, ETX, multi-hop,
packet tracking, dedup, TTL, dynamic relay selection, replacement, two-phase
handoff, store-and-forward. PDR is measured, never asserted as 1.0.

### 2.5 TaskAllocator
`swarm/task_allocator.py`: energy-aware, multi-UAV/multi-PoI, priority,
urgent preemption, reassignment, return-energy estimation and reserve
enforcement.

### 2.6 PathDeconflict
`swarm/path_deconflict.py`: 3D waypoints, separation retry, altitude staggering,
hazard/no-fly avoidance, geofence clamping.

### 2.7 FaultAndRTBManager
`swarm/fault_rtb.py`: heartbeat monitoring, failure and comm-loss detection,
battery monitoring, relay-failure notification, RTL decisions and
charging/standby transition recording.

### 2.8 MissionController
`mission/controller.py` plus `controller.py`: initialization, fleet
coordination, observation events, execution, dynamic task updates, completion
evaluation.

### 2.9 Observability
`observability/audit_log.py` (append-only hash-chained journal) and
`observability/metrics.py`. KPI definitions:

| KPI | Definition |
|---|---|
| Coverage | fully observed PoIs / total PoIs |
| Mission completion | sum(min(visits, required)) / sum(required) |
| Packet delivery ratio | unique delivered packets / unique sent packets |
| End-to-end latency | delivery time - creation time (+ hop delay), mean and p95 |
| Minimum UAV separation | minimum 3D distance between airborne UAVs over the run |
| Battery consumption | initial fleet energy - current fleet energy |
| Relay recovery time | time from relay demand to verified handoff commit |
| Mission completion percentage | same as completion above |

A KPI with no evidence is `null` in the metrics document.

## 3. Interfaces

- `AutopilotHAL` (`drone_os/hal/base.py`)
- `SafetyKernel.validate_command / validate_setpoint / emergency_hold /
  request_rtl_all / monitor`
- `MeshNetwork.update / route / send / flush`
- `RelayManager.update -> list[RelayDecision]`
- `TaskAllocator.allocate -> AllocationResult`
- `PathPlanner.plan -> PlannedPath`
- `SwarmController.start / tick / run / emergency_hold / request_rtl_all /
  arm_all / pause_mission / resume_mission / status`

## 4. Acceptance criteria

- A full disaster-response simulation completes all PoIs with measured KPIs
  and a verifiable audit journal.
- Every command acknowledged by a HAL has an approved safety verdict.
- Unsafe commands (unauthorized, expired, NaN, geofence, altitude, speed,
  separation, reserve, stale telemetry) are rejected.
- Relay handoff recovers a disconnected scout in a dedicated drill.
- Store-and-forward recovers packets after a link outage.
- Multi-UAV runs are deterministic and never breach minimum separation.
- Hardware/SITL arming is refused unless explicitly and multiply authorized.

## 5. Non-goals

Real flight authorization, airframe tuning, regulatory certification, and
hardware-in-the-loop validation are outside this build.
