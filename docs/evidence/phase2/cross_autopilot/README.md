# Cross-autopilot compatibility - Phase 2

Both backends ran the same controller-level mission interface: load config ->
`SwarmController` -> allocator/planner -> SafetyKernel -> `AutopilotHAL`. No
mission logic differs between them.

| Capability | ArduPilot SITL | PX4 SITL | Evidence |
|---|---|---|---|
| Vehicle discovery / identity | PASS (system id 1-4 unique) | PASS (system id 1) | `../ardupilot/multi_uav.json`, `../px4/px4_mission.json` |
| Genuine heartbeat | PASS | PASS | both live probes |
| Position/GPS/battery telemetry | PASS | PASS | both live probes |
| Mode transitions | LOITER/RTL observed | OFFBOARD/RTL/LOITER observed | mode transition records |
| COMMAND_ACK tracking | PASS | PASS (400, 176, 511, 512) | `command_acks` fields |
| Setpoint scheduling | 1 s ArduPilot refresh | 0.1 s PX4 stream, OFFBOARD requested after stream | HAL backend settings |
| Mission state transitions | PASS | PASS (completed, 100%) | mission summaries |
| Safety rejection | PASS | PASS | `../ardupilot/live_probe.json`, `../safety/px4_safety.json` |
| RTL + landing | PASS | PASS | flight validation JSONs |
| Shutdown/cleanup | PASS | PASS | no SITL processes remained |

## Genuine interface differences (kept in adapters)

- ArduPilot leaves the ground only after `MAV_CMD_NAV_TAKEOFF`; the HAL issues
  it once and defers position targets until airborne.
- PX4 derives `offboard_control_mode` from position setpoints and requires a
  continuous stream at >= 2 Hz (10 Hz used here) and a 10 Hz controller tick to
  drain its high-rate MAVLink link. OFFBOARD is requested only after the stream
  exists and re-requested if lost.
- ArduPilot HOLD is `LOITER`; PX4 HOLD is also `LOITER` but re-requesting it at
  setpoint rate kicks the vehicle out of OFFBOARD. Mode changes are therefore
  throttled by `HAL.hold_refresh_s = 2.0`.
- RTL commands use each firmware's own mode mapping via pymavlink
  `conn.set_mode`.

These differences live entirely in `drone_os/hal/mavlink.py`; mission and safety
code is shared.
