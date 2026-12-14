# SS Drone OS — project status

**Version:** 0.3.0rc1 · **Python:** >=3.11 · **Branch:** `main`
**Last verified:** 2026-12-14

## One-page evaluator summary

SS Drone OS is a single-controller UAV software foundation. One
`SwarmController` owns the authoritative fleet state, mission lifecycle, safety
validation, observability, and backend-independent command path. Computer
vision is a separate event producer and cannot command an autopilot.

| Area | Status | Evidence |
|---|---|---|
| Single-controller architecture | PASSED | 56 source modules; `tests/` integration suite |
| Pure Python multi-UAV simulation | PASSED | deterministic four-UAV run, 100% coverage |
| ArduPilot SITL | PASSED | genuine telemetry, four identities, bounded flight, RTL/landing |
| PX4 SITL | PASSED | 10 Hz setpoints, OFFBOARD flight, RTL, landing, disarm |
| SafetyKernel / no-bypass | PASSED | safety verdicts cross-checked against HAL acknowledgements |
| Append-only audit journal | PASSED | all evidence journals verify |
| CV pipeline (recorded video) | PASSED | pipeline and GCS networking evidence |
| CV model accuracy | NOT_VALIDATED | no labelled disaster dataset |
| Laptop webcam capture | PASSED | PHYSICAL_CAMERA frames and health in Stage 3 evidence |
| Browser live stream | NOT_TESTED in audit session | operator must run GCS + proxy + viewer |
| Raspberry Pi deployment | NOT_TESTED | Pi owned but not booted/deployed |
| HIL / physical flight | NOT_TESTED | no hardware connected |

## Latest verification

- Full pytest suite: **127 passed**, 1 deprecation warning.
- CV-focused suite: **34 passed**, 1 deprecation warning.
- CLI help, package imports, and `git diff --check`: clean.
- Latest simulation quick-start: mission completed, 100% coverage, audit chain
  verified.

## What is deliberately not claimed

- No validated person/fire/smoke/flood/damage detection accuracy.
- No operational swarm hardware or real RF measurement.
- No Raspberry Pi camera capture or Pi inference result.
- No hardware-in-the-loop or real-world flight result.
- No certified search-and-rescue capability.

See `README.md`, `REPORT.md`, and `docs/evidence/README.md` for details.
