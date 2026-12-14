"""Laptop webcam -> CVRunner -> authenticated GCS publisher.

This module deliberately has NO HAL, mission-control or flight dependency.
It only processes frames and publishes messages through EventClient. Every CV
event keeps PHYSICAL_CAMERA provenance and an empty GPS location when no valid
telemetry provider is supplied; no coordinate is invented.
"""

from __future__ import annotations

import asyncio
import time
from pathlib import Path
from typing import Optional

from ..core.models import GeoPoint
from ..cv.communication.client import EventClient
from ..cv.config import CVConfig, load_cv_config
from ..cv.event_manager.manager import EventManager
from ..cv.inference.runner import CVRunner
from ..cv.models import EventType, SourceType


class CVPublisher:
    def __init__(
        self,
        config: CVConfig,
        client: Optional[EventClient] = None,
        event_manager: Optional[EventManager] = None,
        runner: Optional[CVRunner] = None,
        audit=None,
        health_every: int = 10,
        device_id: str = "laptop-cv-01",
    ) -> None:
        self._cfg = config
        self._audit = audit
        self._health_every = max(1, health_every)
        self._client = client or EventClient(config, device_id=device_id, audit=audit)
        if event_manager is None:
            # The origin is only an internal reference for a telemetry provider.
            # No telemetry provider is supplied here, so no location is produced.
            event_manager = EventManager(
                config.events, GeoPoint(lat=0.0, lon=0.0, alt_msl=0.0), None, audit
            )
        self._events = event_manager
        self._runner = runner or CVRunner(config, self._events)
        self._errors: list[str] = []
        self._frames_published = 0
        self._events_published = 0
        self._health_published = 0
        self._health_samples: list[dict] = []
        self._started_at = 0.0

    @classmethod
    def from_config(
        cls,
        path: str | Path,
        audit=None,
        health_every: int = 10,
        device_id: str = "laptop-cv-01",
    ) -> "CVPublisher":
        return cls(
            load_cv_config(path),
            audit=audit,
            health_every=health_every,
            device_id=device_id,
        )

    @property
    def client(self) -> EventClient:
        return self._client

    @property
    def runner(self) -> CVRunner:
        return self._runner

    @property
    def event_manager(self) -> EventManager:
        return self._events

    @property
    def errors(self) -> list[str]:
        return list(self._errors)

    def diagnostics(self) -> dict:
        return {
            "source": self._cfg.camera.source,
            "source_type": str(self._cfg.camera.source_type),
            "camera_index": self._cfg.camera.camera_index,
            "resolution": [self._cfg.camera.width, self._cfg.camera.height],
            "fps": self._cfg.camera.fps,
            "frame_skip": self._cfg.camera.frame_skip,
            "model_version": self._cfg.detector.model_version,
            "detector": self._cfg.detector.adapter,
            "gcs": f"ws://{self._cfg.network.host}:{self._cfg.network.port}{self._cfg.network.ws_path}",
        }

    async def run(self, max_frames: Optional[int] = None) -> dict:
        """Process frames and publish until max_frames or cancellation."""
        self._started_at = time.time()
        self._client.start()
        try:
            self._runner.start()
        except Exception as exc:
            message = f"CV startup failed: {exc}"
            self._errors.append(message)
            failure = self._events.failure_event(
                EventType.CAMERA_FAILURE,
                self._cfg.camera.vehicle_id,
                self._cfg.camera.camera_id,
                message,
                source_type=self._cfg.camera.source_type,
            )
            self._client.enqueue_event(failure)
            await self._client.stop()
            raise RuntimeError(message) from exc

        processed = 0
        try:
            for result in self._runner.process(max_frames=max_frames):
                processed += 1
                for event in result.events:
                    if self._client.enqueue_event(event):
                        self._events_published += 1
                    assert event.location is None, "no telemetry provider: location must be null"
                    assert event.source_type is self._cfg.camera.source_type or (
                        event.source_type.value == str(self._cfg.camera.source_type)
                    )

                import cv2

                ok, encoded = cv2.imencode(".jpg", result.overlay)
                if not ok:
                    self._errors.append(
                        f"JPEG encode failed at frame {result.envelope.sequence}"
                    )
                else:
                    if self._client.enqueue_frame(
                        encoded.tobytes(),
                        self._cfg.camera.camera_id,
                        result.envelope.sequence,
                        self._cfg.camera.show_overlay,
                    ):
                        self._frames_published += 1

                if processed % self._health_every == 0:
                    health = self._resource_health()
                    self._client.enqueue_health(health)
                    self._health_samples.append(health.model_dump())
                    self._health_published += 1

                # Let the WebSocket sender task run between frames.
                await asyncio.sleep(0)
        except Exception as exc:
            message = f"CV processing failed: {exc}"
            self._errors.append(message)
            failure = self._events.failure_event(
                EventType.INFERENCE_FAILURE,
                self._cfg.camera.vehicle_id,
                self._cfg.camera.camera_id,
                message,
                source_type=self._cfg.camera.source_type,
            )
            self._client.enqueue_event(failure)
            raise
        finally:
            self._runner.stop()
            await self._client.stop()

        return self.summary(processed)

    def _resource_health(self):
        health = self._runner.health()
        try:
            import psutil

            proc = psutil.Process()
            health.cpu_pct = proc.cpu_percent(None)
            health.ram_mb = round(proc.memory_info().rss / (1024 * 1024), 2)
        except Exception:
            pass
        return health

    def summary(self, processed: int = 0) -> dict:
        health = self._runner.health() if self._runner is not None else None
        return {
            "source_type": str(self._cfg.camera.source_type),
            "camera_detail": self._runner._source.detail if self._runner._source else "",
            "frames_processed": processed,
            "frames_published": self._frames_published,
            "events_published": self._events_published,
            "health_published": self._health_published,
            "health": health.model_dump() if health is not None else None,
            "health_samples": list(self._health_samples),
            "queue": self._client.queue_metrics,
            "errors": self.errors,
            "elapsed_s": round(time.time() - self._started_at, 3),
        }
