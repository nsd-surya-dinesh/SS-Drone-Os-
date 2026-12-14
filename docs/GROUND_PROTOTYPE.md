# Ground prototype demonstration guide

Status: **PASS_WITH_LIMITATIONS** — the full chain is demonstrated on the laptop
with recorded/synthetic video; live Pi camera capture is **NOT_TESTED**.

## Sequence (reproducible)

```powershell
cd "C:\Users\surya\Downloads\SS drone OS"
python -m pytest                                      # 111 tests at Phase 3; 127 now

# 1. Deterministic source
python tools/cv/generate_synthetic_video.py --out runs/cv/synthetic_test.mp4

# 2. Laptop CV pipeline: capture -> timestamps -> detect -> track -> events
$env:PYTHONPATH="."
$env:SS_EVIDENCE_DIR="docs/evidence/phase3/computer_vision/recorded"
$env:SS_CV_RECORDED="1"
python -m tools.cv.run_laptop_pipeline

# 3. GCS + client: authenticated events, health, review, video, reconnect
python -m tools.cv.run_network_demo

# 4. Performance
python -m tools.cv.benchmark_cv

# 5. Audit verification
python -c "from drone_os.observability.audit_log import AuditLog; from pathlib import Path; [print(p, AuditLog(p).verify()[0]) for p in Path('docs/evidence/phase3').rglob('*.jsonl')]"
```

## Observed chain

1. Pi registration: validated by the WebSocket demo (`pi-4-001`), not a physical Pi.
2. Camera: `RECORDED_VIDEO` synthetic test video; no physical camera.
3. Feed reaches laptop: event/frame messages over authenticated WebSocket.
4. CV processing: 40 frames processed, 6 events emitted, track IDs assigned.
5. Person/fire events: synthetic colour targets, `MODEL_NOT_VALIDATED`.
6. Events reach SS Drone OS: `visual event` audit records.
7. MissionController: default policy rejects SIMULATED sources; a reviewed
   `RECORDED_VIDEO` event with valid telemetry location was accepted as a PoI.
8. SafetyKernel: `validate_visual_event` checks confidence/variance, freshness,
   location and operator review. No flight command is issued by CV.
9. Operator review: `/review` endpoint writes an audited decision.
10. Audit hash chain verifies for all Phase 3 journals.
11. Network disconnect: client queued an offline event, reconnected and delivered it.

## Explicitly not demonstrated

- Physical Pi boot/registration, live camera capture, Pi inference latency,
  SITL flight driven by CV, hardware-in-the-loop, real-world flight.
