# ArduPilot SITL integration

This document records how SS Drone OS is connected to a genuine ArduCopter
SITL and how to reproduce it. Evidence is in `docs/evidence/ardupilot_sitl/`.

## 1. Environment

- Windows 11 with WSL2 (no Linux distribution initially installed).
- Ubuntu 22.04 installed via `wsl --install -d Ubuntu-22.04 --no-launch`.
- ArduPilot source at `/opt/ardupilot` (commit recorded in evidence).
- Unprivileged build user `ardupilot` (ArduPilot's installer refuses root).
- SS Drone OS controller runtime in `/opt/ss-drone-venv` (Python 3.11).

SITL and the controller run in the same WSL instance because Windows -> WSL
TCP forwarding was not available in this environment. This keeps the MAVLink
link on `127.0.0.1`.

## 2. Build

```bash
sudo apt-get update
sudo apt-get install -y git python3-pip python3-dev gcc g++ make sudo
git clone --depth 1 https://github.com/ArduPilot/ardupilot.git /opt/ardupilot
cd /opt/ardupilot
git submodule update --init --recursive
Tools/environment_install/install-prereqs-ubuntu.sh -y   # as a non-root user
./waf configure --board sitl
./waf copter
```

The resulting binary is `build/sitl/bin/arducopter`.

## 3. Running SITL

`tools/sitl/with_sitl.sh` starts one or more SITL instances, waits for their
MAVLink TCP ports, runs a command, then terminates only the processes it
started:

```bash
bash tools/sitl/with_sitl.sh --vehicles 1 -- \
  /opt/ss-drone-venv/bin/python tools/sitl/live_probe.py
```

Each vehicle gets its own work directory, EEPROM, SYSID and MAVLink port
(`5760 + 10*i`).

## 4. Connecting SS Drone OS

`scenarios/sitl_single.yaml`, `sitl_multi.yaml` and `sitl_flight.yaml` configure
the MAVLink backend:

```yaml
backend:
  type: ardupilot
  mavlink:
    connection: tcp:127.0.0.1:5760
    sitl: true
    allow_arming: false   # true only for the bounded flight profile
```

The HAL converts WGS84/NED telemetry into local ENU and ENU setpoints into
home-relative NED. Safety remains in front of every command.

## 5. Verified results

See `REPORT.md` and `docs/evidence/ardupilot_sitl/README.md`. Summary:

- Genuine heartbeat, GPS, battery, attitude, VFR_HUD, EXTENDED_SYS_STATE and
  AUTOPILOT_VERSION from ArduCopter 4.8.0.
- Coordinate round-trip error 0.0 m.
- Safety rejections: expired command/authorization/setpoint, NaN/Inf targets,
  geofence, altitude, speed, stale telemetry, unauthorized mode change and
  unauthorized arming.
- Authorized HOLD changed the vehicle to LOITER; operator ARM was accepted by
  the kernel and refused by the HAL while `allow_arming=false`.
- Four SITL vehicles with unique system IDs (1-4) and no cross-vehicle command
  leakage.
- Bounded flight: armed at t=62 s, airborne at t=67 s, max altitude 29.89 m,
  PoI observed and mission completed at t=91 s, RTL and landing, audit verified.

PX4 SITL (v1.14.3, headless jMAVSim) evidence in `docs/evidence/px4_sitl/`:

- Genuine PX4 HEARTBEAT, position, attitude, GPS (10 satellites), battery,
  HOME_POSITION and AUTOPILOT_VERSION; WGS84/ENU round-trip ~0 m.
- PX4 streams several Mbit/s; the controller must tick at 10 Hz
  (`PX4HAL.max_tick_dt_s = 0.1`). At 1 Hz heartbeats were lost to UDP buffer
  overflow and the HAL reconnected.
- Safety rejections (autonomy ARM, expired command, NaN, geofence) hold and the
  audit chain verifies.
- ARM and OFFBOARD mode requests were acknowledged, and position setpoints were
  streamed at 10 Hz; PX4 reported "Armed by external command" and "Takeoff
  detected".
- **PX4 flight is validated** in this phase: mission-driven takeoff to 30.26 m,
  navigation, RTL, landing and disarm, with OFFBOARD sustained from t=10.0 s to
  t=23.5 s and a verified audit chain. Evidence in
  `docs/evidence/phase2/px4/px4_mission.json`.
- Root cause of the earlier PX4 failure: the controller's no-goal HOLD fallback
  re-requested LOITER every 100 ms, repeatedly cancelling OFFBOARD. Mode
  commands are now throttled (`HAL.hold_refresh_s = 2.0`) and navigation is
  skipped after finalization.
- PX4 requires a 10 Hz controller tick and 10 Hz setpoint stream; this is
  enforced by `PX4HAL.max_tick_dt_s = 0.1`.

## 6. Not verified

- Hardware-in-the-loop and real-world flight (NOT_TESTED).
- Live separation/battery-reserve rejection (requires two airborne vehicles or
  a depleted airborne battery); covered by unit tests and pure simulation.
