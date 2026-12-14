# SS Drone OS 0.2.0rc1 - Release Candidate

Status: **PASS_WITH_LIMITATIONS** (laptop-only prototype)

## Scope

Single-controller multi-UAV Swarm OS with one authoritative FleetState,
MissionController, SafetyKernel, AutopilotHAL and hash-chained audit journal.
Backends: pure Python simulation, ArduPilot SITL, PX4 SITL.

## Validated in this release

- 93 automated tests pass on Windows and WSL2.
- ArduPilot SITL: telemetry, safety, four-vehicle isolation and a bounded armed
  flight with PoI observation, RTL and landing. Regression re-run in Phase 2.
- PX4 SITL v1.14.3: genuine telemetry, safety rejections, ARM/OFFBOARD/RTL
  acknowledgements, mission-driven takeoff to 30.26 m, navigation, RTL, landing
  and disarm. OFFBOARD sustained 10.0-23.5 s; audit chain verified.
- Four-UAV pure simulation: 100% coverage, PDR 0.98, 21.21 m minimum separation,
  398.7 Wh consumed, urgent preemption, critical-battery RTL, store-and-forward.
- Relay drill: three handoffs, recovery 2-3 s, PDR 0.759.
- One-command demos and dashboard backend labels.

## Fixes in 0.2.0rc1

- Root cause of PX4 OFFBOARD failure identified: the no-goal HOLD fallback
  re-sent LOITER every controller tick (100 ms), overriding OFFBOARD. Mode
  commands are now throttled to 2 s by `HAL.hold_refresh_s`.
- Navigation is skipped after mission finalization so RTL is not overridden.
- PX4 enforces a 10 Hz control tick (`max_tick_dt_s`) and streams position
  setpoints at 10 Hz; OFFBOARD is requested only after the stream exists.
- Real mode transitions, COMMAND_ACK records and OFFBOARD loss are tracked.

## Limitations

Hardware-in-the-loop: **NOT_TESTED**. Real-world flight: **NOT_TESTED**.
No camera feed from MAVLink; MAVLink camera payloads are vendor-specific.
Separation/battery-reserve rejection with live airborne vehicles was not
exercised (unit-tested only).

## Quick start

```powershell
powershell -ExecutionPolicy Bypass -File tools/demo/quickstart.ps1 -Mode simulation
powershell -ExecutionPolicy Bypass -File tools/demo/quickstart.ps1 -Mode ardupilot
powershell -ExecutionPolicy Bypass -File tools/demo/quickstart.ps1 -Mode px4
```

See `docs/TROUBLESHOOTING.md` and `docs/evidence/phase2/final_report/README.md`.

## 0.3.0rc1 - CV ground prototype (Phase 3)

Status: **PASS_WITH_LIMITATIONS**. Adds the modular `drone_os/cv/` subsystem,
authenticated WebSocket GCS, recorded-video fallback, mission bridge with
SafetyKernel visual-event validation, operator review and audited evidence.
111 tests pass. No physical Pi/camera was reachable: live camera, Pi inference
and hardware-in-the-loop are NOT_TESTED. No labelled dataset:
MODEL_NOT_VALIDATED. See `docs/evidence/phase3/final_report/README.md`.
