# Integration evidence (Phase 3)

`../computer_vision/simulated/laptop_pipeline.json`: 40 frames processed, 6
events, SIMULATED source, mission decision **rejected** by default policy.

`../computer_vision/recorded/laptop_pipeline.json`: 40 frames processed, 1
operator-reviewed event with telemetry-derived location, RECORDED_VIDEO source,
mission decision **accepted** as a PoI; audit chain verifies (37 records).

Both journals are separate so evidence from one run never overwrites the other.
No flight command was issued by the CV path.
