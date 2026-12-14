"""Measured laptop CV benchmark (CPU-first, no GPU dependency).

Records inference latency percentiles, effective FPS, frame drops, CPU/RAM and
video delay from actual recorded-video processing. Missing measurements stay
null; no Pi or camera values are simulated.
"""

from __future__ import annotations

import json
import os
import statistics
import time
from pathlib import Path

from drone_os.core.models import GeoPoint
from drone_os.cv.config import load_cv_config
from drone_os.cv.event_manager.manager import EventManager
from drone_os.cv.inference.runner import CVRunner

EVIDENCE = Path(os.environ.get("SS_EVIDENCE_DIR", "docs/evidence/phase3/performance"))


def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    cfg = load_cv_config("configs/cv_default.yaml")
    cfg.camera.source = "video_file"
    cfg.camera.source_type = "RECORDED_VIDEO"
    cfg.camera.path = "runs/cv/synthetic_test.mp4"
    cfg.camera.fps = 30.0  # fast source: measures engine, not capture sleep

    process = __import__("os").getpid()
    try:
        import psutil

        proc = psutil.Process(process)
        cpu0 = proc.cpu_percent(None)
        ram0 = proc.memory_info().rss / (1024 * 1024)
    except Exception:
        proc = None
        cpu0, ram0 = None, None

    manager = EventManager(cfg.events, GeoPoint(lat=0.0, lon=0.0))
    runner = CVRunner(cfg, manager)
    runner.start()
    delays: list[float] = []
    started = time.perf_counter()
    processed = 0
    for result in runner.process(max_frames=60):
        processed += 1
        delays.append(result.envelope.processing_timestamp - result.envelope.capture_timestamp)
    wall = time.perf_counter() - started
    health = runner.health()
    runner.stop()

    cpu = ram = temp = None
    if proc is not None:
        cpu = proc.cpu_percent(None)
        ram = proc.memory_info().rss / (1024 * 1024)
    try:
        import psutil

        temp = getattr(psutil.sensors_temperatures().get("coretemp", [None]), "__getattr__", lambda *_: None)(0).current
    except Exception:
        temp = None

    report = {
        "host": "laptop (Windows)",
        "source": "RECORDED_VIDEO (synthetic test video; not disaster imagery)",
        "frames_processed": processed,
        "camera_fps_configured": cfg.camera.fps,
        "inference_fps_measured": round(processed / wall, 3) if wall else None,
        "wall_time_s": round(wall, 3),
        "p50_latency_ms": health.p50_latency_ms,
        "p95_latency_ms": health.p95_latency_ms,
        "video_delay_mean_ms": round(statistics.mean(delays) * 1000, 3) if delays else None,
        "video_delay_max_ms": round(max(delays) * 1000, 3) if delays else None,
        "dropped_frames": health.frames_dropped,
        "dropped_frame_pct": round(
            100.0 * health.frames_dropped / max(1, health.frames_captured), 2
        ),
        "cpu_pct_start": cpu0,
        "cpu_pct_end": cpu,
        "ram_mb_start": round(ram0, 2) if ram0 is not None else None,
        "ram_mb_end": round(ram, 2) if ram is not None else None,
        "temperature_c": temp,
        "pi_metrics": None,
        "pi_status": "NOT_TESTED (no Pi reachable)",
    }
    (EVIDENCE / "cv_benchmark.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
