# Laptop-Pi networking guide

Status: laptop loopback integration **PASS**; physical Pi **NOT_TESTED**.

- Transport: authenticated WebSocket (`/ws/events?token=...`) for events,
  health, registration and JPEG frames; HTTP `/health`, `/register`, `/events`,
  `/review`; MJPEG `/video/annotated`.
- No autopilot command endpoints exist. `test_server_has_no_flight_command_endpoint`
  asserts `/arm`, `/command`, `/setpoint`, `/rtl` return 404.
- Shared token is compared with `hmac.compare_digest`; override the default in
  `configs/cv_default.yaml` for any real deployment. Bind to a trusted LAN only.
- Pi client keeps a bounded offline queue, deduplicates by `event_id`, validates
  sequence ordering and reconnects with exponential backoff.

Measured laptop result (`docs/evidence/phase3/networking/network_demo.json`):
3/3 events delivered, mean delivery latency ~22 ms, one offline event delivered
after server restart, one reconnect.

## Running the GCS

```powershell
python -m drone_os.ui.cli cv-server --config configs/cv_default.yaml
```

An in-process uvicorn demonstration is also available with
`python -m tools.cv.run_network_demo`.

Operator commands:

```powershell
python -m drone_os.ui.cli cv-monitor --once
python -m drone_os.ui.cli cv-monitor
python -m drone_os.ui.cli cv-review --event-id net-e001 --status CONFIRMED --note "reviewed"
```
