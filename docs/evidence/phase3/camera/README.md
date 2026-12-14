# Camera evidence (Phase 3)

**NOT_TESTED** - no Raspberry Pi or Pi Camera Module was discoverable from the
laptop (`../environment/pi_discovery.json`: `pi_available: false`).

No live camera frame, capture FPS, camera temperature or libcamera device list
was recorded. `tools/pi/inspect_pi.sh` is provided to collect those measurements
on a real Pi; its output must be saved here before any camera claim is made.

Recorded-video evidence is in `../computer_vision/` and is labelled
`RECORDED_VIDEO`, never `PHYSICAL_CAMERA`.
