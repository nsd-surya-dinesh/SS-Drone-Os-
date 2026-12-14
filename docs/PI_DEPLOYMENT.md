# Raspberry Pi deployment guide

Status: **NOT_TESTED** on physical hardware in this phase. No Pi was discoverable
from the laptop (`docs/evidence/phase3/environment/pi_discovery.json`).

## Assumptions

- Raspberry Pi 4 (2 GB RAM) running 64-bit Raspberry Pi OS with libcamera.
- Laptop and Pi on the same trusted local network.
- No real flight controller, motors or physical drone are connected.

## Pi setup (only when a real Pi is available)

1. Inspect first; do not reinstall a working OS:

   ```bash
   bash tools/pi/inspect_pi.sh > pi_environment.json
   ```

   Record model, OS, architecture, RAM, temperature, throttling and camera
   detection. Save the JSON on the laptop with `scp`.

2. Copy the project (source + configs only):

   ```powershell
   scp -r drone_os tools configs scenarios pyproject.toml pi@raspberrypi.local:~/ss-drone-os
   ```

3. Create a small venv and install CPU-only dependencies:

   ```bash
   python3 -m venv ~/.venvs/ss-drone
   source ~/.venvs/ss-drone/bin/activate
   pip install numpy pydantic PyYAML opencv-python-headless fastapi uvicorn websockets
   ```

   `pymavlink` and the SITL binaries are only needed on the laptop.

4. Edit `configs/cv_default.yaml` on the Pi:
   - `camera.source: physical_camera`
   - `camera.source_type: PHYSICAL_CAMERA`
   - `network.host: <laptop IP>`, `network.api_token` = shared secret.

5. Run the companion:

   ```bash
   cd ~/ss-drone-os
   PYTHONPATH=. SS_PI_DEVICE_ID=pi4-001 python3 tools/pi/run_companion.py
   ```

## Memory discipline

- One process, one detector, one tracker.
- `camera.width/height` 320x240, `frame_skip >= 2`.
- Bounded queues (`network.offline_queue_max`).
- No CUDA dependency. GPU on the laptop is not required.

## Shutdown

`Ctrl-C` stops the runner and the client task; verify the Pi process is gone
with `pgrep -af run_companion`. No SITL process runs on the Pi.
