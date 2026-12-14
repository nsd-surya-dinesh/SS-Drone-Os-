# Phase 3 completion report

Date: 2026-12-12
Scope: laptop-only Raspberry Pi/CV ground prototype. No physical flight.

| Status category | Result |
|---|---|
| Recorded-video testing (laptop) | **PASS** |
| Laptop inference | **PASS** |
| Raspberry Pi inference | **NOT_TESTED** (no Pi found) |
| Live Pi camera capture | **NOT_TESTED** (no Pi/camera found) |
| Laptop-Pi integration | **PASS_WITH_LIMITATIONS** (loopback/authenticated WebSocket, no physical Pi) |
| SITL integration | PASS (historical Phase 2, unchanged) |
| Hardware-in-the-loop | **NOT_TESTED** |
| Real-world flight | **NOT_TESTED** |
| Disaster-classification accuracy | **MODEL_NOT_VALIDATED** (no labelled data) |

## Delivered

- `drone_os/cv/`: camera sources, preprocessing, detection adapters, IoU
  tracking, event manager, inference runner, authenticated communication,
  mission bridge, dashboard rendering.
- Explicit source provenance: SIMULATED / RECORDED_VIDEO / PHYSICAL_CAMERA.
- SafetyKernel visual-event validation and audited operator review.
- One-command scripts for video generation, laptop pipeline, network demo and
  benchmark; Pi deployment and companion runtime (deployment-ready, untested).
- 111 automated tests pass on Windows (was 93 before Phase 3).

## Measured results

- Laptop recorded-video pipeline: 40 frames processed, 6 SIMULATED events;
  recorded-video run produced 1 reviewed event with telemetry-derived location,
  accepted as a PoI; audit chains verify.
- Laptop benchmark: 9.26 inference FPS, p50 3.52 ms, p95 5.12 ms, mean video
  delay 0.30 ms, 66.7% frame drop due to configured frame skipping, CPU 6%,
  RAM 58 MB. GPU unused.
- Network: 3/3 events delivered, ~22.8 ms delivery latency, offline event
  delivered after restart, 1 reconnect; no flight command endpoints.
- Pi discovery: no Pi on `raspberrypi.local`, `raspberrypi`, `pi4`; live camera
  and Pi inference NOT_TESTED.

## Root causes fixed during implementation

- FastAPI treated `WebSocket` as a query parameter under deferred annotations,
  producing 403 on handshake; server module now uses concrete annotations.
- CV wall-clock timestamps did not align with controller telemetry time; frame
  sources now accept an injected clock, so GPS association uses genuinely
  valid telemetry without inventing coordinates.
- Event client required its own asyncio loop thread so reconnection runs while
  the main thread drives the demonstration.

## Limitations

No pretrained disaster model, no labelled dataset, no physical Pi, no physical
camera, no real telemetry from a companion computer, and no flight. Detections
are `MODEL_NOT_VALIDATED`; a person-like target is never a confirmed survivor.
