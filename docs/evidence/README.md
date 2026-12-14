# Evidence index

Evidence is preserved as generated. Audit journals are append-only and must
never be edited to change results. Backups are historical implementation copies,
not the active source.

| Category | Location | What it demonstrates | Limitations |
|---|---|---|---|
| Simulation baseline | `validation/`, `phase2/multi_uav/` | deterministic simulation, four-UAV coordination, relay drill, measured KPIs | RF/mesh values are modeled, not real radio |
| ArduPilot SITL | `ardupilot_sitl/`, `phase2/ardupilot/` | genuine heartbeat/telemetry, four system IDs, armed flight, RTL, landing | simulator only |
| PX4 SITL | `px4_sitl/`, `phase2/px4/` | PX4 telemetry, 10 Hz stream, OFFBOARD takeoff, navigation, RTL, landing | simulator only |
| Phase 2 reports | `phase2/` | environment, safety, cross-autopilot, performance, final report | historical phase record |
| CV pipeline | `phase3/computer_vision/` | recorded/synthetic frame processing, events, audit | synthetic detector, no labelled accuracy |
| Networking | `phase3/networking/` | authenticated WebSocket delivery, health, review, reconnect | laptop loopback |
| Performance | `phase3/performance/` | laptop CPU/RAM, latency, FPS | no Pi measurement |
| CV safety | `phase3/safety/` | event validation, no direct flight command | unit/test-level |
| Laptop webcam Stage 3 | `phase3_live_webcam/` | 20-frame webcam smoke test, PHYSICAL_CAMERA health, queue metrics | live browser demo operator-dependent |
| Live demo assets | `phase3_live_demo_20261213_115509/` | existing proxy and viewer used for browser stream | contains safe token placeholder only |
| Implementation backups | `webcam_implementation_backup_*`, `webcam_publisher_backup_*`, `repository_audit_backup_*` | historical source snapshots | not final implementation; excluded from Git |

## Security note

Only safe placeholder tokens appear in evidence. Bearer token strings are
authentication construction patterns, not live credentials. No actual secret
value is published here. Large temporary binary stream captures are not needed
for reproducibility and should remain local.

## Reading order for evaluators

1. `phase2/final_report/README.md`
2. `phase3/final_report/README.md`
3. `phase3_live_webcam/README.md`
4. `validation/README.md`
5. Relevant raw JSON/JSONL records
