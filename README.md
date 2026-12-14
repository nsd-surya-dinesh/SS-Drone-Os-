# SS Drone OS

**An AI-enabled, safety-oriented operating system foundation for autonomous and collaborative disaster-response UAV systems.**

> **Project status:** research and development prototype. Software simulation,
> autopilot SITL integration, and laptop computer-vision pipelines are
> validated. Physical flight, Raspberry Pi deployment, hardware-in-the-loop,
> and validated disaster-detection models are **not** validated.
>
> Current version: `0.3.0rc1` · Python `>=3.11` · Branch `main`

---

## 1. Project overview

SS Drone OS is a single-controller software foundation for coordinating a fleet
of small UAVs during disaster response. One mission controller, one fleet state,
one safety kernel, and one autopilot abstraction are shared by every backend.
The same mission logic runs in pure Python simulation, ArduPilot SITL, PX4 SITL,
and—in future—on physical vehicles.

The project addresses a software integration problem: disaster response needs
many aerial vehicles to observe a changing environment, share limited
communication bandwidth, avoid conflicts, respect safety constraints, and keep
a human operator informed. Writing separate mission logic for each autopilot
or simulator makes that difficult to verify and unsafe to extend.

SS Drone OS separates concerns into layers:

- **Mission and swarm intelligence** decide *what* should be observed and by
  whom.
- **Safety** decides whether a proposed command is allowed.
- **HAL** adapts approved commands to an autopilot and converts coordinates.
- **Computer vision** produces *events*, never flight commands.
- **Observability** records what actually happened in an append-only journal.

A laptop computer vision subsystem captures frames from a webcam or recorded
video, detects simple demonstration targets, publishes events and annotated
frames to an authenticated ground control station (GCS), and exposes a browser
viewer. It is a ground prototype, not a deployed drone system.

---

## 2. Problem statement

Disaster areas are difficult to monitor safely and continuously. Aerial systems
can help, but they introduce several engineering problems:

| Operational problem | How SS Drone OS approaches it in software |
|---|---|
| Large areas must be searched quickly | Points of interest are allocated to multiple UAVs using energy-aware scoring and priority. |
| Urgent information changes the plan | Higher-priority and urgent PoIs can preempt lower-priority assignments. |
| Radio links degrade or disappear | A modeled RF link, ETX routing, packet deduplication, TTL, and store-and-forward are implemented. |
| Vehicles can fail or run low on battery | Heartbeat, communication, and battery monitoring drive return-to-base decisions. |
| Paths and vehicles must remain separated | 3D path planning, altitude staggering, hazard volumes, and geofence checks are implemented. |
| Commands must not bypass safety | Every command and setpoint is validated by `SafetyKernel` before HAL transmission. |
| Operators need visibility | CLI dashboard, metrics, audit journal, and a GCS event stream expose measured state. |
| Visual observations need structure | A CV pipeline emits validated events with explicit provenance; it does not command flight. |

These are the problems the software is designed to address. They are distinct
from the capabilities already demonstrated, which are listed in the validation
table in section 14.

---

## 3. Proposed solution

SS Drone OS keeps one authoritative `SwarmController` in the loop. Components
are composed around it rather than running as independent applications:

- `FleetState` holds UAV, PoI, hazard, battery, and telemetry state.
- `MissionController` manages mission lifecycle, observations, and dynamic PoIs.
- `TaskAllocator`, `PathPlanner`, `MeshNetwork`, `RelayManager`, and
  `FaultAndRTBManager` produce decisions.
- `SafetyKernel` validates every decision that can affect an autopilot.
- `AutopilotHAL` converts coordinates and transmits commands to a backend.
- `AuditLog` and `MetricsCollector` record measured outcomes.
- The CV subsystem runs separately and communicates only through events and
  an audited mission bridge.

This design keeps backend-specific logic in `drone_os/hal/` and keeps mission,
safety, and CV logic independent of a particular flight stack.

---

## 4. System architecture

```mermaid
flowchart TD
    OP[Operator CLI / dashboard] --> SC[SwarmController]
    SC --> FS[FleetState]
    SC --> TA[TaskAllocator]
    SC --> MM[MeshNetwork + RelayManager]
    SC --> FR[FaultAndRTBManager]
    SC --> PD[PathPlanner / PathDeconflict]
    SC --> MC[MissionController]
    SC --> SK[SafetyKernel]

    SK --> HAL[AutopilotHAL - ENU boundary]
    HAL --> SIM[Simulation backend]
    HAL --> AP[ArduPilot SITL - MAVLink]
    HAL --> PX[PX4 SITL - MAVLink]
    HAL --> HW[Physical hardware - disabled / not tested]

    SC --> AUD[AuditLog + MetricsCollector]

    CAM[Camera sources: webcam / recorded video / Pi camera adapter] --> CV[CVRunner]
    CV --> EM[Visual Event Manager]
    CV --> PUB[CVPublisher + EventClient]
    PUB --> GCS[FastAPI GCS - WebSocket events/frames]
    GCS --> DASH[Browser viewer / cv-monitor / cv-review]
    EM -. reviewed policy only .-> BR[CVEventBridge]
    BR --> SK
    BR --> MC
```

**Safety boundary:** computer vision never imports a HAL and never sends flight
commands. Events may influence mission state only through `CVEventBridge`,
`SafetyKernel.validate_visual_event`, explicit operator review policy, and the
audited `MissionController` path.

---

## 5. Core features

Status labels: **Implemented** means the source exists; **Tested** means a
runtime or automated test was executed; **Partial** means some aspects are
validated and others are not.

| Feature | Description | Implementation status | Evidence |
|---|---|---|---|
| Unified autopilot abstraction | Common `AutopilotHAL` with telemetry, heartbeat, setpoint, command, and camera interfaces | Implemented and tested | `drone_os/hal/base.py`; MAVLink loopback tests |
| Pure Python simulation | Deterministic multi-UAV kinematics, battery, link outage, failsafe, charging | Implemented and tested | `tests/simulation`, `docs/evidence/validation` |
| ArduPilot SITL | Live MAVLink telemetry, guided setpoints, mode commands, four-vehicle identity, bounded flight | Tested PASS | `docs/evidence/ardupilot_sitl`, `docs/evidence/phase2/ardupilot` |
| PX4 SITL | MAVLink telemetry, safety validation, 10 Hz setpoints, OFFBOARD flight, RTL, landing | Tested PASS | `docs/evidence/px4_sitl`, `docs/evidence/phase2/px4` |
| Mission lifecycle | Initialization, observations, dynamic PoI injection, preemption, completion | Implemented and tested | `tests/integration/test_full_mission.py` |
| Task allocation | Energy-aware scoring, multi-UAV assignment, urgent preemption, reserve enforcement | Implemented and tested | `tests/unit/test_allocator.py` |
| Fleet coordination | One authoritative state, operator controls, CLI dashboard | Implemented and tested | `tests/unit/test_controller_navigation.py` |
| Mesh and relays | RF model, ETX multi-hop routing, TTL, dedup, store-and-forward, two-phase handoff | Implemented and simulated | `tests/unit/test_rf_routing.py`, `tests/unit/test_relay_manager.py` |
| Fault detection and RTL | Heartbeat, comm loss, low/critical battery, relay loss, RTL decisions | Implemented and tested | `tests/unit/test_fault_rtb.py` |
| Path deconfliction | 3D waypoints, altitude staggering, hazard and geofence avoidance | Implemented and tested | `tests/unit/test_path_planner.py` |
| Safety kernel | Authorization, expiry, freshness, NaN/Inf, geofence, altitude, speed, separation, reserve, HOLD/RTL | Implemented and tested | `tests/unit/test_safety.py`, audit cross-check test |
| Audit logging | Append-only SHA-256 hash chain | Implemented and tested | `tests/unit/test_audit_metrics.py`; verified journals |
| CV pipeline | Camera → preprocess → detect → track → event manager → GCS | Implemented; laptop tested | `drone_os/cv`, `docs/evidence/phase3` |
| Camera sources | Video file, synthetic, Pi camera adapter, actual laptop webcam | Implemented; webcam tested, Pi NOT_TESTED | `tests/unit/test_cv_camera_sources.py`, Stage 3 evidence |
| Event management | Validation, persistence, dedup, telemetry-gated GPS association, operator review | Implemented and tested | `tests/unit/test_cv_events.py` |
| Event review | GCS `/review` endpoint and audited operator decisions | Implemented and tested | `tests/unit/test_cv_networking.py` |
| GCS networking | Authenticated REST/WebSocket, health, events, frames, reconnect | Implemented and tested on laptop | `tests/unit/test_cv_networking.py`, Phase 3 network demo |
| Laptop webcam publisher | Webcam → CVRunner → annotated JPEG/events/health → GCS | Webcam tested; live browser demo operator-dependent | `docs/evidence/phase3_live_webcam` |
| Dashboard integration | CLI fleet status and CV event rendering | Implemented and tested | `tests/unit/test_cli_dashboard.py`, `drone_os/ui/cv_dashboard.py` |
| Operational multi-UAV hardware | Physical swarm/mesh field operation | Not implemented / NOT_TESTED | No hardware evidence |

---

## 6. Computer Vision subsystem

The CV subsystem is modular:

```
Camera source -> FrameEnvelope -> Preprocessor -> DetectionAdapter
              -> IoUTracker -> VisualEventManager -> EventClient -> GCS
                            -> CVPublisher -> browser viewer
```

- **Camera input:** `VideoFileSource`, `SyntheticSource`, `PiCameraSource`
  (libcamera/Picamera2), and `LaptopCameraSource` (OpenCV, DirectShow/Media
  Foundation fallback on Windows).
- **Preprocessing:** bounded resizing and frame validity checks; frame sequence
  numbers and capture timestamps are preserved.
- **Detection adapters:** `SyntheticShapeDetector` for pipeline testing and an
  optional `OnnxYoloDetector` requiring an operator-supplied ONNX file.
- **Tracking:** lightweight IoU tracker with stable track IDs, duplication
  suppression, and stale-track expiry.
- **Event management:** confidence, persistence, deduplication, source type,
  model version, validation status, and operator review status.
- **Location rules:** `EventManager` attaches GPS only from genuinely valid,
  timestamp-aligned telemetry with `gps_valid`. Without a telemetry provider,
  `event.location` is `null`. Image coordinates are never projected onto the
  ground.
- **Safety bridge:** `CVEventBridge` applies policy and calls
  `SafetyKernel.validate_visual_event` before any mission proposal.
- **GCS and dashboard:** authenticated FastAPI endpoints, WebSocket event and
  frame transport, and browser rendering with explicit source labels.

**Provenance types:**

| Type | Meaning |
|---|---|
| `SIMULATED` | Deterministic synthetic frames; pipeline validation only. |
| `RECORDED_VIDEO` | Recorded video input; not a live camera. |
| `PHYSICAL_CAMERA` | A real camera source, currently the laptop webcam. Pi camera remains NOT_TESTED. |

**Model status:** the bundled `synthetic_shape` adapter is a demonstration and
test adapter, not a validated disaster-detection model. All model status is
`MODEL_NOT_VALIDATED` until a labelled evaluation dataset is recorded. No claim
is made about real person, fire, smoke, flood, damage, or obstruction detection
accuracy. See `docs/CV_MODELS.md`.

---

## 7. Safety architecture

`SafetyKernel` is the only route from a decision to an autopilot. It validates:

- authorization scope and expiry;
- telemetry freshness and finite numeric values;
- geofence, altitude, speed, hazard volume, separation, and battery reserve;
- arming state and command-specific rules;
- emergency HOLD and RTL ALL requests;
- CV event validity, confidence, freshness, location, and operator review before
  a visual event may propose a mission action.

Fail-closed behavior: rejected commands are audited and never acknowledged by a
HAL. Tests cross-check every HAL acknowledgement against an approved safety
verdict. Hardware arming requires explicit configuration and operator
authorization; default hardware operations are disarmed and non-flight.

CV cannot directly issue flight commands. There are no `/arm`, `/command`,
`/setpoint`, or `/rtl` endpoints on the CV GCS, and unsupported WebSocket
message kinds are rejected.

See `docs/SAFETY.md`.

---

## 8. Technology stack

| Technology | Use | Status / constraint |
|---|---|---|
| Python 3.11+ | Runtime | Windows 3.12.7 and WSL 3.11.18 validated |
| NumPy | Geometry and image arrays | `numpy>=1.26` |
| Pydantic | Configuration and event validation | `pydantic>=2.6` |
| PyYAML | Scenario and config files | `PyYAML>=6.0` |
| pytest | Automated tests | `pytest>=8` |
| OpenCV | Preprocessing, overlays, JPEG encoding, webcam | optional `cv` extra |
| FastAPI | GCS HTTP endpoints | optional `cv` extra |
| Uvicorn | GCS ASGI server | optional `cv` extra |
| WebSockets | Authenticated event/frame transport | optional `cv` extra |
| psutil | Optional CPU/RAM health reporting | optional `cv` extra |
| pymavlink | ArduPilot/PX4 MAVLink backend | optional `mavlink` extra |
| ArduPilot Copter SITL | Autopilot integration testing | 4.8.0 built and tested |
| PX4 SITL | Autopilot integration testing | v1.14.3 built and tested |

No GPU or cloud service is required. ROS 2 is intentionally outside the core.

---

## 9. Repository structure

```text
SS Drone OS/
├── drone_os/
│   ├── core/           models, WGS84/ECEF/ENU geometry, FleetState
│   ├── hal/            HAL interface, simulation, MAVLink adapters
│   ├── safety/         SafetyKernel and authorization policy
│   ├── mesh/           RF model, ETX routing, relay manager
│   ├── swarm/          task allocation, path planning, fault/RTB
│   ├── mission/        mission lifecycle and observation logic
│   ├── observability/  audit journal and metrics
│   ├── cv/             camera, detection, tracking, events, GCS, publisher
│   ├── ui/             operator CLI and CV dashboard helpers
│   ├── config.py       application configuration loader
│   └── controller.py   single SwarmController
├── tests/              unit, integration, and simulation suites
├── configs/            default, CV, and webcam configurations
├── scenarios/          disaster response and SITL scenarios
├── tools/              validation, SITL, Pi, CV, and demo helpers
├── docs/               architecture, safety, testing, deployment guides
├── docs/evidence/      raw validation records and reports
├── pyproject.toml      package metadata and optional dependencies
├── REPORT.md           implementation and validation report
└── DEVELOPMENT_PROGRESS.md
```

---

## 10. Installation

Verified on Windows PowerShell. Python 3.11 or newer is required.

```powershell
cd "C:\Users\surya\Downloads\SS drone OS"

python --version

python -m venv .venv
.\.venv\Scripts\Activate.ps1

python -m pip install --upgrade pip
python -m pip install -e ".[dev]"
```

Optional extras:

```powershell
# MAVLink / SITL integrations
python -m pip install -e ".[mavlink]"

# Computer vision, GCS, webcam publisher
python -m pip install -e ".[cv]"
```

Common issues:

- If the virtual environment activation is blocked, run
  `Set-ExecutionPolicy -Scope Process Bypass`.
- SITL binaries and WSL setup are not installed by pip; see
  `docs/SITL_INTEGRATION.md`.
- The `ss-drone` console script is exposed by `pyproject.toml`; the verified
  command form is `python -m drone_os.ui.cli`.

---

## 11. Quick start

```powershell
cd "C:\Users\surya\Downloads\SS drone OS"
.\.venv\Scripts\Activate.ps1

# Deterministic simulation
python -m drone_os.ui.cli run --scenario scenarios/disaster_response.yaml --out runs/demo

# Verify the audit hash chain
python -m drone_os.ui.cli verify --audit runs/demo/audit.jsonl

# Print metrics
python -m drone_os.ui.cli metrics --file runs/demo/metrics.json

# Full test suite
python -m pytest

# CV server and monitor
python -m drone_os.ui.cli cv-server --config configs/cv_default.yaml
python -m drone_os.ui.cli cv-monitor --once

# Laptop webcam publisher (requires the GCS server)
python -m drone_os.ui.cli cv-publish --config configs/cv_laptop_webcam.yaml
```

Operator controls available on `run`: `--hold-at`, `--resume-at`, `--rtl-at`,
`--arm-at`, `--duration`, `--dt`, `--backend`, `--quiet`, and `--json`.

---

## 12. Simulation and autopilot integration

- **Simulation:** no hardware or SITL required. The deterministic backend
  models kinematics, battery use, link outages, onboard failsafe, and charging.
- **ArduPilot SITL:** built from source in WSL2 and connected over genuine
  MAVLink. Telemetry, system identity, GPS, battery, mode acknowledgements,
  four-vehicle isolation, and a bounded armed flight are recorded.
- **PX4 SITL:** built from source and connected headlessly with jMAVSim.
  Genuine telemetry, safety rejection, ARM/OFFBOARD/RTL acknowledgements,
  10 Hz setpoint streaming, takeoff, navigation, RTL, landing, and disarm are
  recorded.
- **Real hardware:** the HAL remains disarmed by default; no physical vehicle
  was connected.

See `docs/SITL_INTEGRATION.md`.

---

## 13. Validation and test results

Latest audit run:

| Category | Result | Evidence |
|---|---|---|
| Full pytest suite | `127 passed`, 1 deprecation warning | `docs/evidence/phase3_live_webcam/full_tests.txt` |
| CV-focused tests | `34 passed`, 1 deprecation warning | audit run |
| Simulation quick-start | PASS; mission completed, 100% coverage | `docs/evidence/mission_run.txt` |
| Audit verification | All journals verified; latest publisher journal 10 records | `docs/evidence/phase3_live_webcam/audit_verification.txt` |
| ArduPilot SITL | PASS | `docs/evidence/ardupilot_sitl`, `docs/evidence/phase2/ardupilot` |
| PX4 SITL | PASS for connection, safety, flight, RTL, landing | `docs/evidence/px4_sitl`, `docs/evidence/phase2/px4` |
| Multi-UAV simulation | PASS; 4 UAVs, modeled RF, 100% coverage | `docs/evidence/validation`, `docs/evidence/phase2/multi_uav` |
| CV recorded-video pipeline | PASS | `docs/evidence/phase3/computer_vision` |
| GCS networking | PASS; authenticated events/frames, reconnect | `docs/evidence/phase3/networking` |
| Laptop webcam capture | PASS; PHYSICAL_CAMERA frames and health | `docs/evidence/phase3_live_webcam` |
| Live browser/GCS stream | NOT_TESTED from the audit session; operator demonstration required | Stage 3 evidence |
| Raspberry Pi camera / inference | NOT_TESTED | `docs/evidence/phase3/environment` |
| Disaster model accuracy | NOT_VALIDATED | `docs/CV_MODELS.md` |
| HIL and physical flight | NOT_TESTED | No hardware evidence |

Historical Phase 1/2 metrics are preserved in their original evidence files and
are not presented as new results.

---

## 14. Hardware status

- A **Raspberry Pi 4 (2 GB)** is owned but has not yet been booted or deployed
  for this project.
- No physical drone hardware is available for validation.
- No physical flight tests have been performed.
- Hardware-in-the-loop testing has not been completed.
- Laptop webcam testing is **not** Raspberry Pi camera testing.
- Any future hardware work must keep real motors, arming, and flight under the
  existing safety and authorization architecture.

---

## 15. Known limitations and roadmap

Current limitations:

- No validated disaster-detection model or labelled evaluation dataset.
- No camera calibration or ground projection; no invented GPS location.
- Simulated RF/mesh metrics are not real radio measurements.
- Backend-specific timing requires a 10 Hz PX4 control tick.
- Physical Pi deployment, multi-UAV hardware, HIL, and field testing remain
  unvalidated.
- License terms are pending; no license file has been added.

Roadmap:

| Milestone | Status |
|---|---|
| Software foundation and single controller | Completed |
| Pure Python simulation validation | Completed |
| ArduPilot SITL validation | Completed |
| PX4 SITL validation | Completed |
| CV pipeline and laptop recorded-video validation | Completed |
| Laptop webcam capture and publisher | Completed (browser demo operator-dependent) |
| Raspberry Pi deployment | Planned |
| Ground prototype with Pi camera | Planned |
| Flight hardware integration | Planned, not authorized |
| Field validation | Planned |

---

## 16. Safety and responsible use

This is a development and research platform. It is **not** a certified
search-and-rescue system, not a production autonomous aircraft, and not a
flight-ready controller. Physical deployment requires appropriate hardware,
regulatory compliance, risk assessment, supervised testing, and explicit
authorization. Real flight and motor activation are out of scope for the current
repository.

---

## 17. Contributing

1. Read `docs/ARCHITECTURE.md`, `docs/SAFETY.md`, and `docs/TESTING.md`.
2. Create a feature branch.
3. Install with `python -m pip install -e ".[dev,cv,mavlink]"`.
4. Add tests for behavior changes.
5. Run `python -m pytest` and relevant integration scripts.
6. Preserve audit integrity and source provenance; never fabricate evidence.
7. Open a pull request describing validation and limitations.

See `CONTRIBUTING.md` after repository publication.

---

## 18. License

No `LICENSE` file currently exists. A license decision is pending, and public
reuse terms remain undefined until a license is added. Do not assume permissive
reuse rights.

---

## 19. Contact and project ownership

Project owner contact details: **[TO BE PROVIDED BY MAINTAINER]**.

No email address, website, or social profile is asserted here.

---

## Further documentation

- `docs/PROJECT_STATUS.md` — one-page evaluator summary
- `docs/ARCHITECTURE.md` — module and safety architecture
- `docs/SAFETY.md` — command and event validation rules
- `docs/TESTING.md` — test procedures
- `docs/CV_MODELS.md` — model registry and provenance
- `docs/PI_DEPLOYMENT.md` — future Pi deployment
- `docs/evidence/README.md` — evidence index
- `REPORT.md`, `DEVELOPMENT_PROGRESS.md`, `RELEASE_NOTES.md`
