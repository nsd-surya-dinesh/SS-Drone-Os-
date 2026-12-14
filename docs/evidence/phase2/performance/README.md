# Performance and resource control - Phase 2

Target laptop: 16 GB RAM, NVIDIA RTX 3050 6 GB; Windows 11 + WSL2 Ubuntu 22.04.
Preference: CPU-first, no GPU dependency.

| Run | Wall time | CPU time | Peak RSS | Result |
|---|---|---|---|---|
| Four-UAV disaster simulation (325 s simulated) | 1.389 s | 0.469 s | 41.78 MB | PASS |
| PX4 SITL mission (72.85 s real, incl. RTL/landing) | 72.85 s | - | - | PASS |
| ArduPilot SITL flight | bounded by mission duration | - | - | PASS |
| Full pytest suite (93 tests) | ~16 s | - | - | PASS |

The controller is asyncio-based, single-threaded and CPU-only; it uses NumPy
for geometry and does not import a GPU library. Simulation is deterministic
and bounded by `mission.duration_s` plus a landing grace period.

## Process control

`tools/sitl/with_sitl.sh` and `tools/sitl/with_px4.sh` start SITL only for the
duration of a command, then kill only the matching processes and write
`shutdown.txt`. Final verification found no `arducopter`, `px4` or `jmavsim`
processes. WSL was restarted once after an interrupted PX4 wrapper; no user
processes were stopped.

## Evidence

- `../multi_uav/four_uav_mission.json` - resources block.
- `../px4/px4_mission.json` - wall time.
- `../ardupilot/*` and `../px4/*` shutdown records (historical `px4_sitl/`).
