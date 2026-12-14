# Contributing to SS Drone OS

## Before you start

Read:

- `README.md`
- `docs/ARCHITECTURE.md`
- `docs/SAFETY.md`
- `docs/TESTING.md`

Respect the core invariant: no code path may bypass `SafetyKernel`, and computer
vision must never call an autopilot directly.

## Local setup

```powershell
cd "C:\Users\surya\Downloads\SS drone OS"
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -e ".[dev,cv,mavlink]"
python -m pytest
```

## Contribution workflow

1. Create a feature branch from `main`.
2. Make a small, focused change.
3. Add or update tests for behavior changes.
4. Run the relevant tests:
   ```powershell
   python -m pytest
   python -m drone_os.ui.cli --help
   ```
5. If you change CV networking, run the CV tests:
   ```powershell
   python -m pytest tests/unit/test_cv_camera_sources.py tests/unit/test_cv_client_queue.py tests/unit/test_cv_events.py tests/unit/test_cv_models.py tests/unit/test_cv_networking.py tests/unit/test_cv_publisher.py tests/unit/test_cv_tracking.py -q
   ```
6. If you change mission or safety logic, run the integration suite and verify
   an audit journal with `python -m drone_os.ui.cli verify --audit <path>`.

## Rules for evidence

- Never fabricate telemetry, detections, test results, or performance data.
- Never edit an audit journal to improve results.
- Label source provenance explicitly: `SIMULATED`, `RECORDED_VIDEO`, or
  `PHYSICAL_CAMERA`.
- Mark model accuracy as `NOT_VALIDATED` unless a labelled evaluation is added.

## Commit messages

Use a concise imperative summary, for example:

```text
Add explicit FIFO drop counters to CV EventClient
```

Include validation commands and results in the pull request description.
