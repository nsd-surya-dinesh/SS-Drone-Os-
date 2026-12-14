# SS Drone OS - Testing

## 1. Running the suite

```powershell
cd "C:\Users\surya\Downloads\SS drone OS"
python -m pytest                 # all tests
python -m pytest tests/unit      # fast unit tests
python -m pytest tests/integration
python -m pytest tests/simulation
```

Requirements: Python 3.11+, `pytest`, `pydantic`, `PyYAML`; `pymavlink` for the
MAVLink loopback tests (they are skipped automatically if it is absent).

## 2. What is covered

### Unit (`tests/unit`)
- WGS84/ENU round trips, NED conversion, bearings, haversine sanity.
- Battery power/energy monotonicity, drain/charge bounds.
- FleetState telemetry ingestion, NaN rejection, geofence, hazards, separation.
- SafetyKernel: valid command, unauthorized, expired, NaN, stale telemetry,
  geofence, altitude, speed, separation, battery reserve, arming state,
  hardware-disarmed default, emergency HOLD authorization, RTL ALL, breach
  deduplication.
- RF path loss/margin/max range, packet success, ETX; ETX multi-hop routing,
  TTL, dedup, store-and-forward recovery and age drop.
- Relay manager: two-phase prepare/commit/release, recovery time, replacement
  of a failed relay, cancellation when connectivity heals.
- Allocator: multi-UAV/multi-PoI, low-battery exclusion, urgent preemption,
  non-urgent non-preemption, relay exclusion.
- Path planner: altitude layers, hazard detour sampling, geofence clamp,
  conflict-driven layer retry.
- Fault/RTB: heartbeat loss, low/critical battery actions, relay loss,
  charging transitions.
- Audit hash chain, tamper detection, reopen-and-append; metrics null without
  evidence and measured values with evidence.
- Simulation HAL: arm gate, expiry, kinematics, battery drain, link outage,
  onboard failsafe, landing/charging, determinism.

### Integration (`tests/integration`)
- Full disaster-response mission: 100% coverage/completion, measured KPIs,
  faults exercised, audit verification, no command bypass.
- Operator HOLD/resume/RTL ALL.
- Link outage + store-and-forward recovery.
- Relay handoff drill: a single scout flies beyond radio range; a relay is
  deployed, handoff commits and a recovery time is recorded.
- MAVLink loopback with a fake autopilot over TCP: telemetry ingestion
  (position, GPS, battery, heading), ENU->home-relative NED setpoint packing,
  ARM command on the wire, and arming refusal when the HAL policy disables it.

### Simulation (`tests/simulation`)
- Bit-identical fleet snapshots across two seeded runs.
- Minimum separation never below the configured limit.
- Finite positions and non-negative battery.

## 3. Safety evidence

`test_no_command_reaches_hal_without_safety_approval` parses the audit journal
produced by a full mission and cross-checks every HAL acknowledgement against an
approved SafetyKernel verdict. This is the executable form of the no-bypass
invariant.

## 4. SITL testing

### ArduPilot SITL (executed)

ArduPilot Copter SITL was built from source and run inside WSL2 Ubuntu 22.04
(commit and firmware in `docs/evidence/ardupilot_sitl/`). Headless invocation:

```bash
sim_vehicle.py -v ArduCopter --no-mavproxy --console
# or, as used here (TCP MAVLink endpoint, no MAVProxy):
arducopter -w --model quad --speedup 1 --slave 0 \
  --defaults Tools/autotest/default_params/copter.parm \
  --serial0 tcp:0.0.0.0:5760 --home 37.7749,-122.4194,15,0
```

`tools/sitl/with_sitl.sh` starts one or four instances, waits for their ports,
runs the probe and terminates only those processes. The controller runtime runs
in WSL alongside SITL (`tools/sitl/install_controller_env.sh`).

Live results (`docs/evidence/ardupilot_sitl/`):

- Genuine heartbeat/telemetry from ArduCopter 4.8.0; required messages present.
- WGS84<->ENU round-trip error 0.0 m against actual SITL position.
- All tested unsafe commands rejected by the SafetyKernel; a HOLD command
  changed the vehicle to LOITER; arming was refused by the HAL when
  `allow_arming=false`.
- Four SITL vehicles with system IDs 1-4 and no cross-vehicle command leakage.
- Bounded flight: armed at 62 s, airborne at 67 s, 29.89 m maximum altitude,
  PoI observed and mission completed at 91 s, RTL and landed, audit verified.

### PX4 SITL (executed with limitations)

PX4-Autopilot v1.14.3 was built from source and run headless with jMAVSim in
WSL2 (`tools/sitl/build_px4.sh`, `tools/sitl/with_px4.sh`). The controller must
tick at 10 Hz for PX4 (`PX4HAL.max_tick_dt_s = 0.1`): PX4 streams several
Mbit/s of MAVLink and a 1 Hz drain loses HEARTBEATs to UDP buffer overflow.

Genuine PX4 telemetry, safety rejections, ARM and OFFBOARD mode requests and
10 Hz position-setpoint streaming, OFFBOARD takeoff, navigation, RTL, landing and
disarm were validated. See `docs/evidence/phase2/px4/`.
Evidence: `docs/evidence/px4_sitl/`.

```bash
make px4_sitl jmavsim
```

## 5. Evidence

Real outputs from the final build are stored in `docs/evidence/`:
`pytest.txt`, `mission_run.txt` and `metrics.json`, plus SITL evidence under
`docs/evidence/ardupilot_sitl/` and `docs/evidence/px4_sitl/`, and validation
records under `docs/evidence/validation/`. They are generated, not
hand-written; see `REPORT.md` for the summary and `DEVELOPMENT_PROGRESS.md` for
phase status.

## 6. Phase 2 additions

New tests cover HOLD throttling, navigation suppression after finalization,
the PX4 10 Hz tick requirement and backend labels in the dashboard.
Full suite: **93 passed** on Windows and WSL.

One-command runs:

```powershell
powershell -ExecutionPolicy Bypass -File tools/demo/quickstart.ps1 -Mode simulation
powershell -ExecutionPolicy Bypass -File tools/demo/quickstart.ps1 -Mode ardupilot
powershell -ExecutionPolicy Bypass -File tools/demo/quickstart.ps1 -Mode px4
```

Phase 2 evidence: `docs/evidence/phase2/` (environment, PX4, ArduPilot, safety,
cross-autopilot, multi-UAV, performance, audit and final report).

## 7. Phase 3 CV tests

New tests cover event models (NaN/Inf, bounding boxes, provenance), IoU tracking,
persistence/dedup, telemetry-gated GPS association, operator review auditing,
SafetyKernel visual-event validation, mission bridge policy, authenticated GCS
endpoints, duplicate/out-of-order rejection and absence of flight endpoints.

Full suite: **111 passed** on Windows. Evidence: `docs/evidence/phase3/`.
Live Raspberry Pi and physical camera tests are NOT_TESTED.
