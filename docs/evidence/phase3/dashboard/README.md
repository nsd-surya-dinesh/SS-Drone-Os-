# Dashboard evidence (Phase 3)

`drone_os/ui/cv_dashboard.py` renders every event with an explicit source tag:
`[SIMULATED]`, `[RECORDED_VIDEO]`, `[PHYSICAL_CAMERA]` (or `[UNKNOWN_SOURCE]`).
It also shows class, confidence, track ID, bbox, telemetry-derived location
(or "unavailable (no valid telemetry)"), review status and model version.

Examples from the GCS demo are in `../networking/network_demo.json`
(`rendered_events`). Operator review is submitted with
`python -m drone_os.ui.cli cv-review ...` and audited as `cv.operator_review`.

No camera frame from a physical device is present in this evidence.
