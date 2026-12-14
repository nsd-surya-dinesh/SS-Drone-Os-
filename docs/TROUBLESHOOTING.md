# Troubleshooting (Phase 2)

## Environment

- Python 3.11+ is required. Windows has 3.12; WSL has 3.11 in
  `/opt/ss-drone-venv`.
- `pymavlink` is optional for simulation but required for SITL and loopback
  tests: `pip install -e ".[dev,mavlink]"`.

## Simulation

| Symptom | Cause / fix |
|---|---|
| `ValueError: no base position` | Use a scenario with `mission.base`, or keep `fleet.base` in `configs/default.yaml`. |
| `pdr` is `null` | No packets have been sent yet; it becomes measurable after the first tick. |
| Relay recovery is `null` | No relay handoff occurred. Run `scenarios/relay_drill.yaml` to force one. |
| Non-deterministic output | Use the seeded backend (`backend.seed`) and fixed `dt_s`. |

## ArduPilot SITL

| Symptom | Cause / fix |
|---|---|
| `Connection refused` on `tcp:127.0.0.1:5760` from Windows | WSL2 TCP forwarding is unavailable here. Run the controller inside the same WSL instance via `tools/sitl/with_sitl.sh`. |
| ARM refused with "arming disabled by HAL policy" | `backend.mavlink.allow_arming` is false. Use a supervised SITL-only profile. |
| `PreArm: Need Position Estimate` | EKF/GPS was not ready. Wait ~30-60 s before arming (`--arm-at 60`). |
| Vehicle stays on ground | ArduPilot needs `NAV_TAKEOFF`; the HAL issues it once when the first climb setpoint arrives. |

## PX4 SITL

| Symptom | Cause / fix |
|---|---|
| Heartbeats lost, HAL reconnects | The control tick must be <= 0.1 s (`PX4HAL.max_tick_dt_s`). Use `scenarios/px4_single.yaml` (`dt_s: 0.1`). |
| Vehicle leaves OFFBOARD | A HOLD/LOITER request was sent at setpoint rate. Mode changes are throttled by `hold_refresh_s = 2.0`; after mission finalization navigation is skipped. |
| `COMMAND_ACK 176 result 1` | Wrong DO_SET_MODE parameters. Use `conn.set_mode` (pymavlink `px4_map`). |
| jMAVSim will not start | `ant` and a JDK are required; install them and check `HEADLESS=1`. |
| PX4 console log grows without bound | PX4 writes carriage-return progress; use `tools/sitl/finalize_px4_excerpt.sh`. |

## Cleanup

`with_sitl.sh` and `with_px4.sh` terminate only the processes they start and
write `shutdown.txt`. If an interrupted run leaves a process, verify with
`pgrep -a arducopter` / `pgrep -a px4` inside WSL and stop only the matching
PID. Never kill unrelated processes.

## Phase 3: CV / Pi / networking

| Symptom | Cause / fix |
|---|---|
| No Pi found | Run `python tools/pi/discover_pi.py`. The current laptop has no discoverable Pi; live camera testing is NOT_TESTED. |
| `Picamera2 is not installed` | Use `camera.source: video_file` fallback; do not assume legacy camera stack. |
| WebSocket 403 from GCS | Token mismatch. The server reads `?token=`; use the same `network.api_token` on Pi and laptop. Deferred annotations on the FastAPI `WebSocket` parameter also break route injection - keep `server.py` without `from __future__ import annotations`. |
| Events rejected by mission bridge | Default policy requires `RECORDED_VIDEO`/`PHYSICAL_CAMERA`, operator review, valid telemetry location and fresh timestamp. SIMULATED events are intentionally rejected. |
| No GPS in event | Telemetry must have `gps_valid` and a timestamp within `events.telemetry_match_s`; no coordinate is invented. |
| Watchdog/stall in CV client loop | The client task must run on its own event loop thread; the GCS demo uses one for this reason. |
| Low FPS | Set `camera.frame_skip >= 2`, 320x240 resolution, and one detector only. Measure with `tools/cv/benchmark_cv.py`. |
