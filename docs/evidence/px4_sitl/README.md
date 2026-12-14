# PX4 SITL evidence

Run date: 2026-12-10
Environment: Windows 11 + WSL2 Ubuntu 22.04, PX4-Autopilot v1.14.3 built from
source, jMAVSim headless (`HEADLESS=1`), Python 3.11 controller runtime.

Firmware: PX4 v1.14.3, commit `1dacb4cdef2d7145754fc788fa8dc482eed74b40`
(`build.log` records the build; `probe.json` records the live
`AUTOPILOT_VERSION`).

## Files

| File | Produced by | Content |
|---|---|---|
| `build.log` | `make px4_sitl_default` | PX4 SITL build |
| `px4_startup_excerpt.log` | PX4 console (trimmed) | headless jMAVSim startup, GPS/EKF readiness, arm/takeoff messages |
| `probe.json` | `tools/sitl/px4_probe.py` | live telemetry, home, safety cases, ARM/OFFBOARD stream, final state |
| `probe_audit.jsonl` | hash-chained journal | SafetyKernel verdicts and HAL acknowledgements |
| `rate_test.txt` | `tools/sitl/px4_rate_test.py` | 10 Hz vs 1 Hz drain evidence |
| `rate_test_audit.jsonl` | journal from the rate test | safety records |
| `heartbeat_count.txt` | `tools/sitl/px4_heartbeat_count.py` | PX4 heartbeat rate on the onboard link |
| `resource_usage.txt`, `shutdown.txt` | `tools/sitl/with_px4.sh` | resource use and clean shutdown |

## Results

- **Connection/telemetry: PASS_WITH_LIMITATIONS.** Genuine PX4 heartbeat,
  position, attitude, GPS (10 satellites), battery, HOME_POSITION and
  AUTOPILOT_VERSION; system id 1; WGS84/ENU round-trip error ~0 m; home aligned
  with the mission origin.
- **Controller rate: PASS.** PX4 needs a 10 Hz control tick; at 1 Hz the UDP
  buffer overflows and HEARTBEATs are lost (reconnects observed). This is now
  enforced by `PX4HAL.max_tick_dt_s = 0.1`.
- **Safety: PASS.** Autonomy ARM, expired commands, NaN targets and geofence
  violations were rejected by the SafetyKernel; the audit chain verifies.
- **Command path: PASS_WITH_LIMITATIONS.** ARM (`COMMAND_ACK 400 = 0`),
  DO_SET_MODE OFFBOARD (`176 = 0`) and 10 Hz position setpoints were accepted.
  PX4 reported "Armed by external command" and "Takeoff detected".
- **Flight: FAIL.** No altitude change was measured in PX4 telemetry
  (`max_altitude_m = 0.01`) and OFFBOARD was not sustained, so PX4 flight is
  **not validated**. The cause was not isolated; headless jMAVSim physics is the
  prime suspect. No claim of a successful PX4 flight is made.

## Real vs modeled

- Real: PX4 SITL autopilot, MAVLink messages, command acknowledgements, mode
  requests and arming.
- Modeled: jMAVSim physics (headless), SS Drone OS RF mesh, mission geometry.
- No real hardware or sensors were involved.
