# Phase 3 Stage 3 evidence - live laptop webcam publisher

## Status

| Capability | Status |
|---|---|
| Actual laptop webcam opens through SS Drone OS | **PASS** (`publisher_smoke.txt`) |
| Actual PHYSICAL_CAMERA provenance | **PASS** (`publisher_summary.json`, health samples) |
| CVRunner processes real webcam frames | **PASS** (20 processed, p50 10.6 ms, p95 12.6 ms) |
| Annotated JPEG encoding and enqueue | **PASS** (16 queued frames; 4 dropped by explicit video cap) |
|Authenticated GCS connection | **NOT_TESTED from this session** (no listener on 8765/8766; operator's server was not restarted) |
| GCS accepts PHYSICAL_CAMERA health + annotated frame | **PASS** (authenticated WebSocket TestClient test) |
| Browser displays live stream | **NOT_TESTED from this session** - operator must open the viewer while the GCS and proxy run |
| Event/health not displaced by video | **PASS** (4 health messages preserved; 0 critical failures) |
| No fabricated GPS location | **PASS** (all event locations null) |
| Safety architecture intact | **PASS** (`safety_verification.md`) |
| Graceful shutdown | **PASS** (`shutdown_confirmation.txt`) |

NOT_TESTED overall: Raspberry Pi camera, Pi inference, GPU inference, real
disaster model accuracy, HIL, physical drone flight.

## Files
- `publisher_smoke.txt` - startup diagnostics and final JSON summary.
- `publisher_summary.json` - frame/event/health counts, queue metrics, health samples.
- `publisher_audit.jsonl` - hash-chained audit records (10 records, verified in `audit_verification.txt`).
- `targeted_tests.txt` - 24 passed.
- `full_tests.txt` - 127 passed.
- `audit_verification.txt`, `safety_verification.md`, `shutdown_confirmation.txt`.
- `cv_viewer.html` - browser page; it contains no token.
- `backup_location.txt` - pre-change backup.

## Exact commands (operator)

Terminal 1 - GCS (already running in the operator environment; do not restart):

```powershell
cd "C:\Users\surya\Downloads\SS drone OS"
python -m drone_os.ui.cli cv-server --config configs/cv_laptop_webcam.yaml
```

Terminal 2 - authenticated local video proxy (existing script):

```powershell
cd "C:\Users\surya\Downloads\SS drone OS"
python docs\evidence\phase3_live_demo_20261213_115509\cv_proxy.py
```

Browser URL:

```
file:///C:/Users/surya/Downloads/SS%20drone%20OS/docs/evidence/phase3_live_webcam/cv_viewer.html
```

Terminal 3 - publisher:

```powershell
cd "C:\Users\surya\Downloads\SS drone OS"
python -m drone_os.ui.cli cv-publish --config configs/cv_laptop_webcam.yaml
```

Finite smoke test:

```powershell
python -m drone_os.ui.cli cv-publish --config configs/cv_laptop_webcam.yaml --max-frames 20 --health-every 5
```

Expected live output: annotated webcam video in the browser, `PHYSICAL_CAMERA`
health in `python -m drone_os.ui.cli cv-monitor --once`, and visual events only
when the unvalidated synthetic-shape detector finds its colour targets.
