# Laptop-only validation evidence

All records here are from the current build. They are **pure software
simulation** unless a file explicitly says otherwise - no SITL and no hardware
was involved. (ArduPilot/PX4 SITL evidence lives in
`docs/evidence/ardupilot_sitl/` and `docs/evidence/px4_sitl/`.)

| File | What it is |
|---|---|
| `git_status.txt` | repo branch/head/untracked state at baseline |
| `python_env.txt` | Python and dependency versions |
| `pytest_baseline.txt` | full suite at baseline: 86 passed |
| `sitl_identity.txt` | ArduPilot source commit and SITL binary identity |
| `four_uav_mission.json` | four-UAV disaster mission: KPIs, checks, resources, audit |
| `four_uav_audit.jsonl` | hash-chained journal from that mission |
| `relay_drill.json` | relay handoff drill: phases, recoveries, PDR, latency |
| `relay_drill_audit.jsonl` | hash-chained journal from the relay drill |

## Four-UAV mission (pure simulation)

Four vehicles (3 scouts + 1 relay), standard disaster scenario:
mission completed in 325 s, 100% coverage/completion, PDR 0.98, mean
end-to-end latency 1.16 s, minimum separation 21.21 m, 398.7 Wh consumed,
one urgent preemption, a link outage with store-and-forward, a critical
battery event with RTL, and a verified audit chain. Resources: 1.57 s wall,
0.68 s CPU, 42 MB peak RSS.

## Relay drill (pure simulation)

A lone scout flies beyond radio range; relays hand off three times with
recovery times 2-3 s, PDR 0.759, mean latency 0.21 s, store-and-forward used
and the audit chain verified. The RF mesh is an internal model, not measured
radio hardware.

## Reproduce

```powershell
python -m pytest
# in WSL for the resource metrics:
wsl -d Ubuntu-22.04 -u root -- bash -lc "cd '/mnt/c/Users/surya/Downloads/SS drone OS' && /opt/ss-drone-venv/bin/python tools/validation/four_uav_mission.py"
wsl -d Ubuntu-22.04 -u root -- bash -lc "cd '/mnt/c/Users/surya/Downloads/SS drone OS' && /opt/ss-drone-venv/bin/python tools/validation/relay_drill.py"
```
