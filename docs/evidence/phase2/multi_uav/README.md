# Four-UAV integration - Phase 2 (pure software simulation)

`four_uav_mission.json`: four vehicles (3 scouts + 1 relay), full disaster
scenario. Result **PASS**: mission completed at 325 s, 100% coverage/completion,
PDR 0.980, mean end-to-end latency 1.16 s, minimum separation 21.21 m, battery
398.7 Wh, one urgent preemption, `comm_lost`/`heartbeat_lost`/`critical_battery`
faults, store-and-forward used, geofence clean, audit verified. Resource use:
1.39 s wall, 0.47 s CPU, 41.78 MB peak RSS.

`relay_drill.json`: two vehicles, one scout out of radio range. Result **PASS**:
prepare/commit handoff phases observed, three recovery times (3, 3, 2 s), PDR
0.759, mean latency 0.21 s, store-and-forward used, audit verified.

These runs use the internal RF link model; the PDR and latency values are
measured from packet events in that model, **not** from real RF hardware.
No four simultaneous autopilot SITL flights were performed.
