# Phase 3 performance (laptop only)

From `cv_benchmark.json` (recorded synthetic video, 320x240, CPU-first):

- Inference throughput: **9.26 FPS** for 60 processed frames in 6.48 s.
- p50 latency: **3.52 ms**; p95: **5.12 ms**.
- Mean video delay: 0.30 ms; max 1.33 ms (timestamp-derived, not wall-clock).
- Dropped frames: 120/180 captured (66.7%) due to `frame_skip=2`.
- CPU: 0% -> 6%; RAM: 39.3 MB -> 58.0 MB.
- Temperature: `null` (not exposed on this Windows host).
- Pi CPU/RAM/temperature: **null / NOT_TESTED** (no Pi reachable).

Network from `../networking/network_demo.json`: 3/3 events delivered, mean
delivery latency ~22.8 ms, one event queued offline and delivered after restart,
one reconnect.

Laptop GPU (RTX 3050) was not used and is not a dependency.
