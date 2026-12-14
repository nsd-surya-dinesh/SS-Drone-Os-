# Camera setup guide

Status: live Pi Camera capture **NOT_TESTED** (no Pi/camera present).

## Supported stack

Use libcamera with Picamera2 on current Raspberry Pi OS. Do not assume the
legacy `raspistill` stack exists. `tools/pi/inspect_pi.sh` checks:

- `/proc/device-tree/model`
- `raspi-config nonint get_camera`
- `cam -l` (libcamera device list)
- `import picamera2`
- temperature and throttled state

`PiCameraSource` in `drone_os/cv/camera/sources.py` starts Picamera2 with an
explicit `RGB888` preview configuration at the configured resolution. If
Picamera2 is absent it raises a clear error; use recorded-video fallback.

## Fallback (validated)

```powershell
python tools/cv/generate_synthetic_video.py --out runs/cv/synthetic_test.mp4
```

Set `camera.source: video_file`, `source_type: RECORDED_VIDEO` and `camera.path`.
The synthetic video contains coloured rectangles, **not** disaster imagery.
Evidence from this path is labelled `RECORDED_VIDEO` or `SIMULATED`, never
`PHYSICAL_CAMERA`.

## Camera health

`CVHealth.camera_ok`, `frames_captured`, `frames_dropped` and `detail` are
measured by the runner. `CAMERA_FAILURE` and `INFERENCE_FAILURE` events are
emitted when the source or model is unavailable. No detections are invented.
