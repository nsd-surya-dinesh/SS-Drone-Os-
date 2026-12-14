# ArduPilot SITL evidence

Run date: 2026-12-09
Environment: Windows 11 + WSL2 Ubuntu 22.04, ArduPilot Copter SITL built from
source, Python 3.11.18 controller runtime.

Firmware: ArduPilot Copter `4.8.0` (MAVLink `AUTOPILOT_VERSION`),
source commit `92585c34f0edc5ec3b5a7d4fb238478b0ade4a07`
(`firmware_version.txt`).

## Files

| File | Produced by | Content |
|---|---|---|
| `firmware_version.txt` | `git log`, `ls -l build/sitl/bin/arducopter` | source commit and SITL binary |
| `build.log` | `./waf copter` | SITL build summary |
| `sitl_startup.log` | ArduCopter SITL stdout | vehicle startup on TCP 5760 |
| `live_probe.json` | `tools/sitl/live_probe.py` | live telemetry, firmware, message coverage, coordinate round-trip, SafetyKernel cases |
| `audit.jsonl` | hash-chained journal from the live probe | every safety verdict and HAL acknowledgement |
| `multi_uav.json` | `tools/sitl/multi_probe.py` | four SITL system IDs, per-vehicle state, command isolation |
| `multi_audit.jsonl` | journal from the multi-UAV probe | per-vehicle safety verdicts |
| `flight/flight_validation.json` | `tools/sitl/flight_validation.py` | bounded SITL flight: arming, takeoff, PoI observation, completion, landing, audit check |
| `flight/audit.jsonl` | journal from the bounded flight | safety/command/mission record |
| `flight_timeline.json` | `tools/sitl/flight_probe.py` | diagnostic altitude/armed/mode timeline |
| `flight_audit.jsonl` | journal from diagnostic runs | pre-fix and post-fix flight attempts |
| `resource_usage.txt` | `tools/sitl/with_sitl.sh` | CPU/RAM of SITL during the flight run |
| `shutdown.txt` | `tools/sitl/with_sitl.sh` | proof no SITL process remained |

## Reproduce

```powershell
# Controller runtime inside WSL (SITL runs in the same Linux environment)
wsl -d Ubuntu-22.04 -u root -- bash "/mnt/c/Users/surya/Downloads/SS drone OS/tools/sitl/install_controller_env.sh"

# Single-vehicle live validation
wsl -d Ubuntu-22.04 -u root -- bash "/mnt/c/Users/surya/Downloads/SS drone OS/tools/sitl/with_sitl.sh" --vehicles 1 -- /opt/ss-drone-venv/bin/python tools/sitl/live_probe.py

# Four-vehicle identity/isolation
wsl -d Ubuntu-22.04 -u root -- bash "/mnt/c/Users/surya/Downloads/SS drone OS/tools/sitl/with_sitl.sh" --vehicles 4 -- /opt/ss-drone-venv/bin/python tools/sitl/multi_probe.py

# Bounded flight (operator arms at t=60 s)
wsl -d Ubuntu-22.04 -u root -- bash "/mnt/c/Users/surya/Downloads/SS drone OS/tools/sitl/with_sitl.sh" --vehicles 1 -- /opt/ss-drone-venv/bin/python tools/sitl/flight_validation.py
```

## Real vs modeled

- **Real:** ArduPilot SITL vehicle dynamics, MAVLink messages, command
  acknowledgements, mode changes, arming and the bounded flight.
- **Modeled:** SS Drone OS RF mesh measurements (internal RF model, not a radio),
  mission PoI geometry (virtual points), battery figures from SITL's simulated
  battery, and no camera sensor (proximity observation).
- No real hardware or real sensor was involved.
