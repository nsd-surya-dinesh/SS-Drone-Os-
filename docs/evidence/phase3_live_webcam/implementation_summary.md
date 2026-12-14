# Stage 3 implementation summary

## Objective
Use the actual laptop webcam in the existing SS Drone OS CV pipeline and
publish annotated JPEG frames and CV events to the authenticated GCS without
adding any flight-control capability.

## Files created
- `drone_os/cv/publisher.py` - webcam -> CVRunner -> EventClient orchestration.
- `tests/unit/test_cv_publisher.py` - publisher tests.
- `tests/unit/test_cv_client_queue.py` - explicit bounded FIFO queue tests.
- `docs/evidence/phase3_live_webcam/cv_viewer.html` - browser viewer (no token).

## Files modified
- `drone_os/cv/communication/client.py` - explicit bounded FIFO queue, separate
  critical/video limits, drop/overflow counters, audit records, metrics.
- `drone_os/cv/config.py` - `NetworkConfig.critical_queue_max`,
  `NetworkConfig.video_queue_max`.
- `configs/cv_laptop_webcam.yaml`, `configs/cv_default.yaml` - new limits.
- `drone_os/ui/cli.py` - new `cv-publish` subcommand.
- `tests/unit/test_cv_networking.py` - GCS test for PHYSICAL_CAMERA health and
  annotated frame receipt.

No HAL, mission, autopilot or safety-control source file was modified.

## Backup
`C:\Users\surya\AppData\Local\Temp\opencode\ss_drone_stage3_backup_20261213_130651.zip`
(see `backup_location.txt`).

## Queue architecture
One `deque` preserves the exact numbering and FIFO order of all messages.
`deque(maxlen=...)` was removed so nothing is silently evicted.

- Events + health share `critical_queue_max` (128 default) and the overall
  `offline_queue_max` (512). If exceeded, enqueue fails explicitly, increments
  `critical_enqueue_failures`/`dropped_events`/`dropped_health`, and writes
  `cv.queue_critical_failure` audit record.
- Frames are bounded by `video_queue_max` (16 default). When full, the incoming
  frame is dropped, counted in `dropped_video_frames`, and audited as
  `cv.queue_video_dropped`. Pending frames are never replaced, so no numbered
  message can be reordered.
- Duplicate event protection (`_sent`) and authenticated registration/reconnect
  behaviour are unchanged.

Metrics exposed: `queued`, `queued_events`, `queued_health`, `queued_frames`,
`dropped_video_frames`, `critical_enqueue_failures`, `dropped_events`,
`dropped_health`, `reconnects`, `connected`, `queue_metrics`.

## Publisher
`CVPublisher.from_config(...)` loads the configured webcam source through
`CVRunner`, creates `EventManager` with no telemetry provider (therefore all
event locations remain null), starts `EventClient`, encodes annotated frames
with `cv2.imencode('.jpg', ...)`, enqueues frames/events/health, yields to the
event loop between frames, and releases the camera and client in `finally`.

## Safety
CV remains isolated from flight control. `publisher.py` has no HAL import and
no flight command calls. The GCS still rejects unsupported message kinds and
has no `/arm`, `/command`, `/setpoint` or `/rtl` endpoints.
