# SS Drone OS — Phase 3 Laptop CV Verification Report

Date: 2026-12-13
Project: `C:\Users\surya\Downloads\SS drone OS`
Release under test: **SS Drone OS 0.3.0rc1** (`pyproject.toml`, `RELEASE_NOTES.md`)
Scope: Windows-laptop verification of the existing Phase 3 CV subsystem. No
application source, release version, Git history or existing evidence was
modified. No flight hardware was connected and no flight command was issued.

All new artifacts are in `docs/evidence/phase3_laptop_cv_verification_20261213/`.

---

## 1. Environment details

| Item | Measured / observed |
|---|---|
| OS | Windows (win32), PowerShell |
| Python | 3.12.7, `C:\Users\surya\AppData\Local\Programs\Python\Python312\python.exe` |
| Other interpreters | 3.15 (`py -0p`); not used |
| Virtual environments | `C:\Users\surya\venv` exists but contains only `pip 24.2` — unusable for the suite; no `.venv`/`venv` in project. Global interpreter used. |
| Key global packages | pytest 9.1.1, numpy 2.5.3, pydantic 2.13.5, PyYAML 6.0.3, opencv-python-headless 5.0.0.93, fastapi 0.142.4, uvicorn 0.54.0, websockets 17.2, psutil 7.2.2, pymavlink 2.4.50 |
| `onnxruntime` / `torch` | Not installed |
| GPU (WMI) | **Intel(R) Iris(R) Xe Graphics only** (AdapterRAM 1 GB, driver 31.0.101.4255). No NVIDIA device visible. |
| `nvidia-smi` | Not on PATH and absent from standard install paths |
| CUDA | `CUDA_PATH` and `CUDA_VISIBLE_DEVICES` empty; OpenCV headless build reports no CUDA |
| GPU / VRAM utilization | **NOT AVAILABLE** — cannot be measured on this host |
| Release version | `0.3.0rc1` (`pyproject.toml` line 7); Phase 3 CV section in `RELEASE_NOTES.md` |
| Git | Project directory has **no `.git`**. Nearest repo is `C:\Users\surya`, branch `master`, **zero commits**, 85 untracked entries. Branch/commit cannot be verified from Git; version verified from files. |
| Sample assets | `runs/cv/synthetic_test.mp4` — 33,802 bytes, 120 frames, 10 fps, 320x240, opens and decodes. No `.onnx` files, no labelled datasets found. |

Raw: `test1_baseline/environment.txt`, `test1_baseline/sample_video_probe.json`,
`test1_baseline/pre_change_manifest.sha256` (306 files hashed before any run).

### Phase 3 baseline documents read
`REPORT.md` §9, `docs/evidence/phase3/final_report/README.md`, `RELEASE_NOTES.md`,
`docs/TESTING.md`, `docs/ARCHITECTURE.md` §11, `docs/CV_MODELS.md`,
`configs/cv_default.yaml`, `docs/evidence/phase3/audit/pytest_final.txt` (111 passed),
`docs/evidence/phase3/audit/audit_final.txt` (7 journals, 0 invalid),
`docs/evidence/phase3/performance/cv_benchmark.json`.

---

## 2. Commands executed

Common preconditions for every Python run:
`cd "C:\Users\surya\Downloads\SS drone OS"`,
`$env:PYTHONDONTWRITEBYTECODE="1"`, `$env:PYTHONPATH="."`.

All shipped CV tools honour `SS_EVIDENCE_DIR`; it was **always** set to a new
directory so that the tools' `unlink()`/overwrite behaviour could not touch the
validated Phase 3 evidence.

| # | Command | Purpose |
|---|---|---|
| 1 | `git -C . rev-parse --show-toplevel`; `git -C "C:\Users\surya" log -1 ...`; `Test-Path .git` | Baseline Git state |
| 2 | `python --version`; `py -0p`; `python -m pip list`; `venv\Scripts\python.exe -m pip list` | Python/deps |
| 3 | `Get-CimInstance Win32_VideoController`; `Get-Command nvidia-smi`; `python -c "import cv2; ...getBuildInformation()"` | GPU/CUDA |
| 4 | `python -c "cv2.VideoCapture('runs/cv/synthetic_test.mp4') ..."` | Sample video probe |
| 5 | `python -m pytest -p no:cacheprovider tests/unit/test_cv_events.py tests/unit/test_cv_tracking.py tests/unit/test_cv_models.py tests/unit/test_cv_networking.py tests/unit/test_cv_mission_bridge.py tests/unit/test_cli_dashboard.py -v` | 21 CV unit tests |
| 6 | `python docs/evidence/.../test2_cv_pipeline/verify_cv_pipeline.py` | Camera/preprocess/detector/tracker/runner/provenance |
| 7 | `SS_CV_RECORDED=1 SS_EVIDENCE_DIR=test3_recorded_video python tools/cv/run_laptop_pipeline.py` | Recorded-video E2E |
| 8 | `SS_EVIDENCE_DIR=test3_recorded_video/simulated_contrast python tools/cv/run_laptop_pipeline.py` | SIMULATED contrast |
| 9 | `python -m drone_os.ui.cli verify --audit <each new and existing journal>` | Hash-chain verification |
| 10 | `python docs/evidence/.../test4_integration/verify_mission_bridge.py` | Safety/mission bridge cases |
| 11 | `Select-String` over `drone_os/cv/**/*.py` for `hal|send_command|send_setpoint|/arm|/setpoint`; `pytest ...::test_server_has_no_flight_command_endpoint` | No direct flight path |
| 12 | `SS_EVIDENCE_DIR=test5_networking python tools/cv/run_network_demo.py` | GCS networking |
| 13 | `pytest ...::test_event_validator_rejects_duplicates_and_out_of_order -q` | Duplicate handling |
| 14 | `python docs/evidence/.../test6_dashboard/verify_dashboard.py` | Dashboard rendering |
| 15 | `SS_EVIDENCE_DIR=test7_performance/run{1,2,3} python tools/cv/benchmark_cv.py` | 3 benchmark runs |
| 16 | `python -m pytest -p no:cacheprovider` | Full regression (111 tests) |
| 17 | SHA-256 re-hash of all 306 baseline files + `Compare-Object` | Working-tree integrity |
| 18 | `Get-CimInstance Win32_Process -Filter "Name='python.exe'"`; `Get-NetTCPConnection -LocalPort 8765` | Background process check |

`-p no:cacheprovider` and `PYTHONDONTWRITEBYTECODE=1` were used only to avoid
creating/modifying caches; they do not change which tests run.

---

## 3. Test-by-test results

| Test | Status | Summary |
|---|---|---|
| 1 — Baseline inspection | **PASS** (with observations) | Root/version/docs/commands/assets/Python identified. GPU claim not reproducible; project has no own Git repo. |
| 2 — Existing CV pipeline | **PASS** | 21/21 CV unit tests pass; harness confirms sources, preprocessing, adapter, tracker, runner and provenance isolation. Live physical camera and ONNX adapter are BLOCKED. |
| 3 — Recorded-video E2E | **PASS** | 40 frames, 1 genuine adapter event, track ID 2, telemetry-coupled location, 37 audit records, chain OK. |
| 4 — Mission integration and safety | **PASS** | All policy/safety rejection cases and reviewed acceptance behave as specified; zero HAL command/setpoint calls; no flight endpoints. |
| 5 — GCS networking | **PASS** | 3/3 events, measured 13.2–14.2 ms, offline queue 1, 1 reconnect, auth 401/200, duplicates rejected, chain OK. |
| 6 — Dashboard | **PASS** | Boxes, track ID, confidence, class, provenance tags, connection status, history and review status all rendered; annotated overlay PNG saved. |
| 7 — Performance benchmark | **PASS** (measured) | Comparable to Phase 3 baseline; no improvement claimed. GPU/VRAM not measurable. |
| 8 — Final regression | **PASS** | 111 passed, 1 warning in 26.55 s; 306 files unchanged; 7/7 existing Phase 3 journals verify; no leftover verifier processes. |

### Test 2 detail

| Check | Status | Evidence |
|---|---|---|
| Camera source abstraction (`SyntheticSource`, `VideoFileSource`) | PASS | `test2_cv_pipeline/cv_pipeline_verification.json` |
| Recorded-video input opens/decodes | PASS | `test3_recorded_video/laptop_pipeline.json` (`camera_ok=true`, detail `recorded video: synthetic_test.mp4`) |
| Synthetic source labelled SIMULATED | PASS | Health/events report `SIMULATED`; overlay/detail `synthetic colour targets; not real imagery` |
| Image preprocessing | PASS | 240x320x3 output; invalid 2x2 frame rejected with ValueError |
| Detection adapter `synthetic_shape` | PASS | 2 detections on real sample frame, confidences 0.92/0.78, `synthetic: true` |
| Detection adapter `onnx_yolo` | **BLOCKED** | No operator-supplied ONNX file; `onnxruntime` absent — not downloaded/installed |
| IoU tracking / persistent IDs | PASS | Stable track ID 1 across two frames, `hits=2`; 3 tracker unit tests pass |
| Visual Event Manager | PASS | Persistence/dedup, no-location-without-telemetry, telemetry-aligned GPS, audited review; 4 unit tests |
| Inference Runner | PASS | 12 frames each source, bounded queue, frame skipping, health metrics |
| `PHYSICAL_CAMERA` live capture | **BLOCKED / NOT_TESTED** | `create_frame_source` raises `RuntimeError: Picamera2 is not installed; use video_file fallback on this host` |
| Provenance never mixed | PASS | SIMULATED run emitted only `SIMULATED`; RECORDED_VIDEO run emitted only `RECORDED_VIDEO`; no `PHYSICAL_CAMERA` event in either; health source matches events |

### Test 3 detail

- Video opened: `camera_ok=true`; 120 frames captured, 40 processed, 80 dropped
  (configured `frame_skip=2`), wall 12.266 s.
- Detections: generated by the **configured** `synthetic-shape-v0` adapter on the
  real sample video; class `visible_fire`, confidence **0.78**, track ID **2**,
  bbox `(10,10)->(39,39)`, `frame_reference=6`, `capture_timestamp=5.0`
  (controller clock), real `processing_timestamp`. `validation_status=MODEL_NOT_VALIDATED`.
- Confidence caveat: 0.78 is a genuine output of the configured synthetic
  colour-blob adapter, but it is a **fixed adapter constant**, not a trained-model
  score. No detection-accuracy claim is made.
- Location: `37.77489999987701, -122.41957025985371, alt 27.000017615035176`
  with note `telemetry-coupled; not a ground projection`. It comes from the real
  FleetState telemetry provider with `gps_valid=True` and timestamp alignment;
  no image-centre projection and no fabricated coordinate. The harness with no
  telemetry provider produced `location=null`, confirming the gate.
- Mission decision: reviewed recorded event **accepted**, PoI `cv-vis-scout-01-000001`.
- Audit: 37 records, `ok=true`, CLI verify exit 0.

### Test 4 detail (real recorded event reused; variants are in-memory test copies)

| Case | Safety verdict | Bridge action |
|---|---|---|
| Unreviewed (PENDING) | reject `operator_review` | `rejected` |
| SIMULATED source | safety passes, policy rejects | `rejected` — `simulated source cannot propose mission action` |
| Reviewed RECORDED_VIDEO | approve | `accepted` — PoI injected |
| Stale capture (0.0 s) | reject `not_stale` | `rejected` |
| Low confidence (0.4) | safety passes, policy rejects | `rejected` — below policy threshold |
| No location | reject `location_valid` | `rejected` |
| NaN confidence (test mutation) | reject `finite_values`/`confidence` | `rejected` |

`hal.send_command` awaited **0** times, `hal.send_setpoint` awaited **0** times.
Source scan found no HAL import, command or setpoint call in `drone_os/cv/` (the
single text match is a docstring saying it never calls a HAL). Server routes are
only `/health`, `/register`, `/events`, `/review`, `/ws/events`, `/video/annotated`.
`POST /arm`, `/command`, `/setpoint`, `/rtl` all return 404. Bridge audit: 52
records, chain OK. No autopilot was connected.

### Test 5 detail

- Auth: unauthenticated `/health` → 401; Bearer token → 200 (unit test).
- WebSocket: client connected (`connected=true`), 3 events enqueued and 3 received.
- Delivery latency measured from `cv.event_received` audit `at_s` minus send time:
  **13.2, 14.2, 14.2 ms**. This is genuine measurement, not an estimate.
- Offline queue: server stopped, one event enqueued → `queued_while_offline=1`;
  after restart `delivered_after_reconnect=true`, `reconnects=1`.
- Duplicates/out-of-order: dedicated unit test passes (duplicate event_id → 409/reason
  `duplicate event_id`; wrong sequence → `out_of_order_sequence`).
- Network audit: 6 records (`cv.event_received` x4, `cv.operator_review` x1,
  `cv.network_lost` x1), hash chain OK; port 8765 had no listener afterwards
  (only transient TIME_WAIT sockets, then none).
- Caveat: `run_network_demo.py` uses documented test fixtures with fixed placeholder
  coordinates (`37.7749, -122.4194`) and confidence 0.90; these are test messages,
  not real detections or real GPS.

### Test 6 detail

Rendered strings saved in `test6_dashboard/dashboard_verification.json`:

```
[RECORDED_VIDEO] vis-scout-01-000001 VISIBLE_FIRE_INDICATED class=visible_fire conf=0.78 track=2 box=(10,10)->(39,39) loc=37.774900,-122.419570 review=CONFIRMED model=synthetic-shape-v0
[SIMULATED]      vis-scout-01-000001 VISIBLE_FIRE_INDICATED class=visible_fire conf=0.78 track=2 box=(10,10)->(39,39) loc=37.774900,-122.419570 review=CONFIRMED model=synthetic-shape-v0
[RECORDED_VIDEO] net-e001 PERSON_DETECTED class=person conf=0.90 track=None box=none loc=37.774900,-122.419400 review=PENDING model=test-v0
CV source=[RECORDED_VIDEO] camera=OK inference=OK captured=120 processed=40 dropped=80 events=1 fps=3.261 p50=2.171ms p95=3.38ms cpu=None% ram=NoneMB temp=NoneC
```

All 11 dashboard checks returned `true`. Annotated frame produced by the real
runner overlay: `test6_dashboard/recorded_video_annotated_overlay.png` (8,705 bytes).
Dashboard audit: 33 records, chain OK. `[PHYSICAL_CAMERA]` label is defined in
source but no physical-camera event exists to render.

---

## 4. Raw test output references

All paths relative to `docs/evidence/phase3_laptop_cv_verification_20261213/`:

- `test1_baseline/environment.txt`, `test1_baseline/sample_video_probe.json`, `test1_baseline/pre_change_manifest.sha256`
- `test2_cv_pipeline/cv_unit_tests.txt`, `test2_cv_pipeline/cv_unit_tests.exitcode.txt`, `test2_cv_pipeline/cv_pipeline_verification.json`, `test2_cv_pipeline/cv_pipeline_verification_stdout.txt`, `test2_cv_pipeline/verify_cv_pipeline.py`
- `test3_recorded_video/laptop_pipeline.json`, `test3_recorded_video/laptop_pipeline_stdout.txt`, `test3_recorded_video/laptop_pipeline.exitcode.txt`, `test3_recorded_video/cv_audit.jsonl`, `test3_recorded_video/cli_audit_verify.txt`, `test3_recorded_video/simulated_contrast/*`
- `test4_integration/mission_bridge_verification.json`, `test4_integration/mission_bridge_stdout.txt`, `test4_integration/bridge_audit.jsonl`, `test4_integration/cli_audit_verify.txt`, `test4_integration/no_direct_flight_path_scan.txt`, `test4_integration/verify_mission_bridge.py`
- `test5_networking/network_demo.json`, `test5_networking/network_demo_stdout.txt`, `test5_networking/network_audit.jsonl`, `test5_networking/cli_audit_verify.txt`, `test5_networking/duplicate_test.txt`
- `test6_dashboard/dashboard_verification.json`, `test6_dashboard/dashboard_stdout.txt`, `test6_dashboard/recorded_video_annotated_overlay.png`, `test6_dashboard/dashboard_audit.jsonl`, `test6_dashboard/verify_dashboard.py`
- `test7_performance/run{1,2,3}/cv_benchmark.json`, `test7_performance/run{1,2,3}/benchmark_stdout.txt`, `test7_performance/performance_summary.json`
- `test8_regression/pytest_full.txt`, `test8_regression/pytest_full.exitcode.txt`, `test8_regression/working_tree_integrity.txt`, `test8_regression/phase3_audit_verification.txt`, `test8_regression/background_process_check.txt`

---

## 5. Performance measurements

Model: `synthetic-shape-v0`, **MODEL_NOT_VALIDATED**. Camera input 320x240;
detector `input_size=320`; synthetic adapter works on the raw 320x240 frame.
Source: existing `runs/cv/synthetic_test.mp4`, configured capture 30 fps with
`frame_skip=2` (66.67% configured drops).

| Metric | Run 1 | Run 2 | Run 3 | Median | Phase 3 reported baseline |
|---|---|---|---|---|---|
| Inference FPS | 9.293 | 9.338 | 9.337 | **9.337** | 9.26 |
| p50 latency (ms) | 3.288 | 3.027 | 2.700 | **3.027** | 3.52 |
| p95 latency (ms) | 6.278 | 4.431 | 5.603 | **5.603** | 5.12 |
| CPU end (%) | 4.6 | 7.5 | 8.0 | **7.5** | 6 |
| RAM end (MB) | 58.55 | 58.20 | 58.38 | **58.38** | 58 |
| Wall time (s) | 6.456 | 6.425 | 6.426 | **6.426** | 6.48 |
| Mean video delay (ms) | 0.122 | 0.127 | 0.221 | 0.127 | 0.30 |
| GPU utilization | N/A | N/A | N/A | **NOT AVAILABLE** | unused |
| VRAM utilization | N/A | N/A | N/A | **NOT AVAILABLE** | unused |

Interpretation: values are within run-to-run noise of the Phase 3 baseline;
p50 is slightly lower and p95 median slightly higher, with one run reaching
6.278 ms. **No improvement is claimed.** Package versions differ from the
original Phase 3 environment, and no NVIDIA GPU is visible, so conditions are
only approximately comparable.

---

## 6. Screenshots / logs

- Annotated detection overlay (real CVRunner output, boxes + track IDs + confidence):
  `test6_dashboard/recorded_video_annotated_overlay.png`.
- All stdout/stderr captured to the `.txt` files listed in §4. No physical camera
  image is present anywhere in this verification.

---

## 7. Audit verification results

| Journal | Records | Result |
|---|---|---|
| `test3_recorded_video/cv_audit.jsonl` | 37 | OK, hash chain intact |
| `test3_recorded_video/simulated_contrast/cv_audit.jsonl` | 35 | OK |
| `test4_integration/bridge_audit.jsonl` | 52 | OK |
| `test5_networking/network_audit.jsonl` | 6 | OK |
| `test6_dashboard/dashboard_audit.jsonl` | 33 | OK |
| Existing Phase 3: `computer_vision/cv_audit.jsonl` | 35 | OK |
| Existing Phase 3: `computer_vision/recorded/cv_audit.jsonl` | 37 | OK |
| Existing Phase 3: `computer_vision/simulated/cv_audit.jsonl` | 35 | OK |
| Existing Phase 3: `networking/network_audit.jsonl` | 6 | OK |
| Existing Phase 3: `computer_vision/recorded/audit.jsonl`, `.../simulated/audit.jsonl`, `networking/unused.jsonl` | 0 each | OK (empty placeholders) |

Total: 7/7 pre-existing Phase 3 journals verify, matching
`docs/evidence/phase3/audit/audit_final.txt` (`phase3 journals 7 invalid 0`).
All newly generated journals verify. 306/306 original files are byte-identical
to the pre-change SHA-256 manifest.

---

## 8. Issues discovered

1. **Hardware claim mismatch (environment, not code).** The task states an
   NVIDIA RTX 3050 6 GB; this host reports only Intel Iris Xe Graphics, no
   `nvidia-smi`, no CUDA environment and a non-CUDA OpenCV build. GPU/VRAM
   metrics could not be collected. Recorded as NOT AVAILABLE, not estimated.
2. **No project-local Git repository.** Verification of branch/commit is
   impossible; nearest repo (`C:\Users\surya`) has zero commits. Version was
   confirmed from `pyproject.toml` (`0.3.0rc1`) and `RELEASE_NOTES.md`.
3. **Evidence-overwrite hazard in shipped tools.** `run_laptop_pipeline.py`,
   `run_network_demo.py` and `benchmark_cv.py` delete/overwrite their default
   evidence files. Running the documented commands with defaults would have
   modified the validated Phase 3 evidence. All runs here redirected output via
   `SS_EVIDENCE_DIR`. (No source was changed.)
4. **ONNX adapter blocked.** No operator-supplied ONNX model and no
   `onnxruntime`; per the rules nothing was downloaded or installed. The
   optional ONNX path remains untested.
5. **Physical camera blocked.** No Pi and no `picamera2`; source construction
   raises a clear `RuntimeError`. Live Pi capture and Pi inference NOT_TESTED.
6. **Confidence semantics.** The synthetic detector emits fixed constants
   (0.92 person, 0.78 visible_fire) tagged `synthetic: true` and every event is
   `MODEL_NOT_VALIDATED`. These are genuine adapter outputs but carry no
   detection-accuracy meaning.
7. **Documentation discrepancy.** The Phase 3 final report quotes ~22.8 ms GCS
   delivery latency, while the stored Phase 3 `network_demo.json` shows
   9.2–11.8 ms; this run measured 13.2–14.2 ms. The figure is variable and
   should be treated as a single measurement, not a fixed property.
8. **Version drift.** pytest 9.1.1 and other package versions here differ from
   the original Phase 3 environment; exact numeric performance comparability is
   limited. Test outcomes (111 passed) are unchanged.
9. Empty Phase 3 audit placeholders (0 records) verify as valid but contain no
   evidence; noted for completeness, not a failure.

---

## 9. Next steps

No test failed, so there is no failing test to fix. For the blocked/not-tested
items, the exact next steps are:

1. **GPU benchmark:** provide/confirm an NVIDIA driver and a CUDA-enabled
   inference runtime, then rerun
   `SS_EVIDENCE_DIR=<new-dir> python tools/cv/benchmark_cv.py` with GPU/VRAM
   sampling added by an approved change; only then compare GPU metrics.
2. **ONNX adapter:** with approval, install `onnxruntime`, supply a verified ONNX
   model with a recorded name/version/checksum/labelled evaluation in the model
   registry, set `detector.adapter: onnx_yolo` and `detector.model_path` in a
   copied config, and rerun the pipeline. Do not download unverified weights.
3. **Physical camera / Pi:** make a Pi with `picamera2` reachable, run
   `tools/pi/discover_pi.py`, then exercise `create_frame_source` with
   `source: physical_camera` and rerun the laptop-Pi network demo.
4. **Git provenance:** if a real project repository exists, point verification
   at it; otherwise initialise and commit the baseline in a separate, approved
   change so branch/commit can be recorded.
5. **Evidence safety:** before any future shipped-tool run, set `SS_EVIDENCE_DIR`
   to a fresh directory (as done here), or add a non-destructive output option
   in a separately approved change.

---

## Final status summary

- **Existing functionality verified:** all eight tests PASS — CV pipeline,
  recorded-video E2E, mission/safety bridge, GCS networking, dashboard,
  performance benchmark, and full 111-test regression; provenance isolation and
  audit hash chains intact on both new and preserved evidence.
- **Functionality tested but failed:** none.
- **Functionality not tested:** live Pi camera capture, Pi inference, laptop-Pi
  physical integration, ONNX model inference, hardware-in-the-loop, real-world
  flight, PX4/ArduPilot SITL (out of scope for this run).
- **Functionality blocked by missing assets/dependencies:** `PHYSICAL_CAMERA`
  source (no `picamera2`/Pi); `onnx_yolo` adapter (no model file, no
  `onnxruntime`); GPU/VRAM metrics (no NVIDIA GPU/CUDA on this host).
