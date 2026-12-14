"""Raspberry Pi companion runtime (deployment-ready; untested without Pi).

Runs a single CV process, streams events/health/JPEG frames to the laptop GCS
over the authenticated WebSocket, and never issues flight commands.
"""

from __future__ import annotations

import asyncio
import os
import sys
import time

from drone_os.core.models import GeoPoint
from drone_os.cv.communication.client import EventClient
from drone_os.cv.config import load_cv_config
from drone_os.cv.event_manager.manager import EventManager
from drone_os.cv.inference.runner import CVRunner


async def main() -> int:
    config_path = os.environ.get("SS_CV_CONFIG", "configs/cv_default.yaml")
    cfg = load_cv_config(config_path)
    device_id = os.environ.get("SS_PI_DEVICE_ID", "pi4-001")
    max_frames = int(os.environ.get("SS_MAX_FRAMES", "0")) or None
    frame_every = int(os.environ.get("SS_FRAME_EVERY", "5"))

    client = EventClient(cfg, device_id=device_id)
    runner: CVRunner | None = None
    try:
        client.start()
        # The Pi uses system time; the laptop must use a synchronized clock or
        # configure a shared clock source for telemetry association.
        manager = EventManager(
            cfg.events,
            GeoPoint(lat=0.0, lon=0.0, alt_msl=0.0),
        )
        runner = CVRunner(cfg, manager)
        runner.start()
        for result in runner.process(max_frames=max_frames):
            for event in result.events:
                client.enqueue_event(event)
            if frame_every and result.envelope.sequence % frame_every == 0:
                import cv2

                ok, encoded = cv2.imencode(".jpg", result.overlay)
                if ok:
                    client.enqueue_frame(
                        encoded.tobytes(),
                        cfg.camera.camera_id,
                        result.envelope.sequence,
                        cfg.camera.show_overlay,
                    )
            client.enqueue_health(runner.health())
            await asyncio.sleep(0)
        return 0
    finally:
        if runner is not None:
            runner.stop()
        await client.stop()


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))
