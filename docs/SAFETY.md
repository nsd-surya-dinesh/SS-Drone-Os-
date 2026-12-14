# SS Drone OS - Safety

## 1. Invariant

**No command reaches an autopilot without an approved SafetyKernel verdict.**

- `SwarmController` only transmits through `_dispatch_command` /
  `_dispatch_setpoint`, both of which call the kernel first.
- Operator actions (`emergency_hold`, `request_rtl_all`, `arm_all`) validate
  through the kernel before sending.
- The invariant is checked in `tests/integration/test_full_mission.py` by
  replaying the audit journal: every `hal.command_ack` / `hal.setpoint_ack`
  command id must have an approved `safety.verdict`, and no rejected verdict may
  have reached the HAL.

## 2. Checks performed on every command / setpoint

| Check | Applies to | Rule |
|---|---|---|
| `uav_exists` | all | target UAV is registered |
| `authorization` | all | scope valid at `now` and allowed for the command kind |
| `not_expired` | all | `expires_at >= now` and `expires_at > issued_at` (TTL 3 s by default) |
| `finite` | all | target and speed are not NaN/Inf |
| `telemetry_fresh` | GOTO, TAKEOFF, ARM | last telemetry within `safety.telemetry_stale_s` |
| `armed_state` | all | ARM only on ground and disarmed; DISARM only on ground; GOTO/TAKEOFF require armed |
| `altitude_limits` | GOTO, TAKEOFF | target altitude within `[min_altitude_m, min(safety.max, spec.max)]` |
| `geofence` | GOTO, TAKEOFF | target inside the base-centred geofence radius |
| `hazard_volume` | GOTO, TAKEOFF | target not inside a no-fly/obstacle/hazard cylinder |
| `velocity_limit` | GOTO, TAKEOFF, setpoints | `0 <= speed <= min(safety.max_speed, spec.max_speed)` |
| `separation` | GOTO, TAKEOFF | target at least `min_separation_m` (3D) from every airborne UAV |
| `battery_reserve` | GOTO, TAKEOFF | remaining - estimated return >= max(spec/Safety reserve) * capacity |

Movement checks are deliberately skipped for recovery actions (HOLD, RTL,
LAND) - a UAV must be able to stop or come home even when it is outside the
geofence, low on battery, or already too close to another UAV. Authorization,
expiry, existence and finiteness are still enforced for those actions.

## 3. Authorization scopes

| Scope | Allowed command kinds |
|---|---|
| `OPERATOR` | any command (the only scope that can authorize arming/takeoff on hardware) |
| `MISSION_AUTONOMY` | mission commands when `safety.autonomy_enabled`; ARM/TAKEOFF only if the kernel was constructed with `allow_autonomous_arming` |
| `EMERGENCY` | HOLD, RTL, LAND only |
| `NONE` | nothing |

`allow_autonomous_arming` is only true when the mission declares
`autonomous_arming: true` **and** the HAL is the pure simulation. It is never
true for MAVLink/hardware backends.

## 4. Hardware posture

- Real hardware starts **disarmed and non-flight**.
- The SafetyKernel treats a non-SITL MAVLink backend as hardware: ARM, TAKEOFF
  and GOTO are refused unless `hardware_confirmed: true` is set in
  configuration.
- Independently, `MavlinkHAL` refuses ARM/TAKEOFF unless
  `backend.mavlink.allow_arming: true` and either the link is declared SITL or
  hardware is confirmed. Safety checks are duplicated in depth, not bypassed.
- Connecting to a vehicle only requests data streams. It never arms, spins
  motors, uploads a mission or sends flight commands.
- The CLI has no arming control by default; `--arm-at` is an explicit operator
  action for supervised SITL runs.

## 5. Emergency actions

- **HOLD** (`emergency_hold`): operator-authorized HOLD to every airborne UAV,
  mission paused. Hold setpoints are refreshed every 2 s so the onboard
  command-age failsafe stays fed.
- **RTL ALL** (`request_rtl_all`): operator-authorized RTL to every active UAV,
  mission aborted; the controller finalizes with RTL as needed.
- Fault-driven RTL/LAND/HOLD uses the `EMERGENCY` scope and the same kernel.
- Simulation has an onboard failsafe: 30 s without a delivered command while
  airborne triggers autonomous RTL. Real autopilot failsafes (RC/GCS/data-link)
  must be configured in the autopilot itself; SS Drone OS does not assume they
  are enabled.

## 6. Command and telemetry hygiene

- Expired commands and setpoints are rejected by both the kernel and the HAL.
- Non-finite telemetry frames are discarded by `FleetState`.
- Non-finite targets are rejected by the kernel and again by the HAL.
- The battery reserve is enforced before any task assignment and before any
  moving command; the allocator also refuses tasks that cannot be completed
  with reserve remaining.

## 8. Known limits

- Separation is checked at the commanded target against current airborne
  positions, not against the full future trajectory. Path planning reduces
  conflicts with altitude layers, and the runtime monitors breaches, but this is
  not a formal collision-avoidance proof.
- The geofence is a cylinder around the base, not an arbitrary polygon.
- Altitude limits use metres above the mission origin (local approximation).
- The battery/energy model is deterministic and conservative but not identified
  from a real airframe.
- Real hardware has not been flight-tested; ArduPilot and PX4 SITL flights are
  documented in `docs/evidence/ardupilot_sitl/` and `docs/evidence/px4_sitl/`.

## 9. Phase 2 safety evidence

- All PX4 SITL commands (ARM, OFFBOARD/RTL/LOITER mode changes, setpoints)
  passed the SafetyKernel. 133 HAL acknowledgements were cross-checked against
  approved verdicts with zero bypasses.
- Emergency HOLD during OFFBOARD produced a genuine PX4 LOITER transition,
  recorded `offboard_losses = 1`, paused the mission, and was followed by a
  verified re-entry into OFFBOARD and mission completion.
- OFFBOARD loss is now detected from real HEARTBEAT mode transitions, not from
  the requested mode.
- Terminal mission state no longer runs the no-goal HOLD fallback, so RTL is not
  overwritten.
- Stale-heartbeat recovery and live airborne separation/battery-reserve
  rejection remain unit/loopback-tested only (see
  `docs/evidence/phase2/safety/README.md`).
