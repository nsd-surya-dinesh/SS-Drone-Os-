# CV safety validation (Phase 3)

Genuinely exercised in software on the laptop:

| Scenario | Evidence |
|---|---|
| NaN/Inf confidence and timestamps rejected | `tests/unit/test_cv_models.py` |
| Bounding box NaN and ordering validation | `tests/unit/test_cv_models.py` |
| Persistence checks and duplicate suppression | `tests/unit/test_cv_events.py` |
| No GPS without `gps_valid` and timestamp alignment | `tests/unit/test_cv_events.py` |
| Operator review written to audit journal | `tests/unit/test_cv_events.py` |
| Low-confidence / SIMULATED / unreviewed / stale mission events rejected | `tests/unit/test_cv_mission_bridge.py` |
| Reviewed RECORDED_VIDEO event with valid location accepted as PoI | `tests/unit/test_cv_mission_bridge.py`, `../computer_vision/recorded/` |
| No flight command issued by CV path | `tests/unit/test_cv_mission_bridge.py` (HAL send methods mocked and asserted unused) |
| Unauthenticated API rejected (401) | `tests/unit/test_cv_networking.py` |
| No `/arm`, `/command`, `/setpoint`, `/rtl` endpoints (404) | `tests/unit/test_cv_networking.py` |
| Duplicate/out-of-order events rejected | `tests/unit/test_cv_networking.py`, GCS demo |
| Network loss -> bounded queue -> reconnect | `../networking/network_demo.json` |
| Camera/model failure events emitted | `CVRunner.start()` and invalid-frame path; unit-level |

NOT_TESTED on physical Pi/camera or with real airborne vehicles.
Vision models are `MODEL_NOT_VALIDATED`: no labelled evaluation dataset exists.
