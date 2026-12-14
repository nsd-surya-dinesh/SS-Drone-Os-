# Safety validation - Phase 2

Evidence: `px4_safety.json`, `px4_safety_audit.jsonl` in this directory;
`../px4/px4_mission.json` and `../ardupilot/*`.

## Genuinely exercised in PX4 SITL

| Scenario | Method | Result |
|---|---|---|
| Unauthorized arming (autonomy scope) | SafetyKernel verdict during live PX4 session | PASS - rejected, reason `authorization: scope mission_autonomy not allowed for arm` |
| Operator arming | `controller.arm_all` -> SafetyKernel -> HAL, COMMAND_ACK 400 result 0 | PASS - armed confirmed by HEARTBEAT |
| Expired command | live SafetyKernel verdict | PASS - rejected, `not_expired` |
| NaN target | live SafetyKernel verdict | PASS - rejected, `finite` |
| Geofence violation | live SafetyKernel verdict | PASS - rejected, `geofence` |
| Emergency HOLD | `controller.emergency_hold` during OFFBOARD flight | PASS - accepted, PX4 entered LOITER, `offboard_losses = 1`, mission paused |
| OFFBOARD loss detection | real HEARTBEAT mode transition OFFBOARD -> LOITER | PASS - detected and recorded |
| Resume after HOLD | `controller.resume_mission` | PASS - re-entered OFFBOARD and completed mission |
| RTL | mission finalization at completion | PASS - PX4 entered RTL, descended, landed and disarmed |
| No command bypass | 133 HAL acknowledgements cross-checked against approved SafetyKernel verdicts | PASS - zero bypasses |
| Audit integrity | SHA-256 hash chain verification | PASS |

## Exercised in other real-runtime environments

| Scenario | Where | Result |
|---|---|---|
| Stale telemetry | MAVLink loopback + unit tests | PASS - rejected, `telemetry_fresh` |
| Invalid/Inf setpoint | unit tests | PASS - rejected, `finite` |
| Stale/expired setpoint | MAVLink loopback + unit tests | PASS - rejected, `not_expired` |
| Lost MAVLink connection and reconnection | pymavlink loopback with a genuine disconnect | PASS - HAL reconnected and resumed telemetry |
| Altitude/speed/separation/battery-reserve rejection | unit tests (`tests/unit/test_safety.py`) | PASS |
| Low/critical battery -> RTL | four-UAV pure simulation (`../multi_uav/`) | PASS - RTL commands recorded |
| RTL failure handling | unit tests and simulation fault manager | PASS (simulation) |

## Not exercised with PX4 SITL

Stale-heartbeat recovery was not triggered on a live PX4 link because tearing
down the autopilot mid-flight would end the bounded mission; it is covered by
the loopback reconnection test. Four simultaneous SITL vehicles were exercised
with ArduPilot only. Hardware-in-the-loop and real-world flight remain
**NOT_TESTED**.
