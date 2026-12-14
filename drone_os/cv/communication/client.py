"""Event client with an explicit bounded FIFO queue and reconnection.

Policy (important for CV event integrity):

* One FIFO deque keeps the exact order in which messages were numbered.
* Video frames are bounded by ``network.video_queue_max``. When that limit (or
  the overall queue limit) is reached, the *incoming* frame is dropped and
  counted; a pending frame is never replaced, so no already-numbered message
  can be reordered.
* Events and health messages are bounded by ``network.critical_queue_max``.
  If that capacity is exhausted the enqueue fails explicitly, increments a
  counter and writes an audit record. Critical messages are never silently
  discarded and never displaced by video.
"""

from __future__ import annotations

import asyncio
import json
import time
from collections import deque
from typing import Optional

import websockets

from ..config import CVConfig
from ..models import CVHealth, VisualEvent
from .protocol import EventMessage, FrameMessage, HealthMessage, Registration


class EventClient:
    def __init__(self, config: CVConfig, device_id: str, audit=None) -> None:
        self._cfg = config
        self._device_id = device_id
        self._audit = audit
        # Deliberately unbounded container: limits are enforced explicitly so
        # deque(maxlen=...) can never silently evict an event or health message.
        self._queue: deque[dict] = deque()
        self._sequence = 0
        self._sent: set[str] = set()
        self._connected = False
        self._reconnects = 0
        self._last_error = ""
        self._task: Optional[asyncio.Task] = None
        self._dropped_video_frames = 0
        self._critical_enqueue_failures = 0
        self._dropped_events = 0
        self._dropped_health = 0

    # -- public metrics ---------------------------------------------------

    @property
    def connected(self) -> bool:
        return self._connected

    @property
    def reconnects(self) -> int:
        return self._reconnects

    @property
    def queued(self) -> int:
        return len(self._queue)

    @property
    def queued_events(self) -> int:
        return self._count("event")

    @property
    def queued_health(self) -> int:
        return self._count("health")

    @property
    def queued_frames(self) -> int:
        return self._count("frame")

    @property
    def dropped_video_frames(self) -> int:
        return self._dropped_video_frames

    @property
    def critical_enqueue_failures(self) -> int:
        return self._critical_enqueue_failures

    @property
    def dropped_events(self) -> int:
        return self._dropped_events

    @property
    def dropped_health(self) -> int:
        return self._dropped_health

    @property
    def queue_metrics(self) -> dict:
        return {
            "queued": self.queued,
            "queued_events": self.queued_events,
            "queued_health": self.queued_health,
            "queued_frames": self.queued_frames,
            "dropped_video_frames": self.dropped_video_frames,
            "critical_enqueue_failures": self.critical_enqueue_failures,
            "dropped_events": self.dropped_events,
            "dropped_health": self.dropped_health,
            "reconnects": self.reconnects,
            "connected": self.connected,
        }

    def _count(self, kind: str) -> int:
        return sum(1 for payload in self._queue if payload.get("kind") == kind)

    def _critical_capacity_available(self) -> bool:
        return (
            self._count("event") + self._count("health") < self._cfg.network.critical_queue_max
            and len(self._queue) < self._cfg.network.offline_queue_max
        )

    def _next_sequence(self) -> int:
        self._sequence += 1
        return self._sequence

    # -- enqueue path -----------------------------------------------------

    def enqueue_event(self, event: VisualEvent) -> bool:
        """Enqueue an event; returns False if it is a duplicate or capacity failed."""
        if event.event_id in self._sent:
            return False
        if not self._critical_capacity_available():
            self._fail_critical("event", event.event_id)
            return False
        message = EventMessage(
            device_id=self._device_id,
            sent_at=time.time(),
            sequence=self._next_sequence(),
            event=event,
        )
        self._queue.append(message.model_dump(mode="json"))
        self._sent.add(event.event_id)
        return True

    def enqueue_health(self, health: CVHealth) -> bool:
        if not self._critical_capacity_available():
            self._fail_critical("health", "health")
            return False
        message = HealthMessage(
            device_id=self._device_id,
            sent_at=time.time(),
            sequence=self._next_sequence(),
            health=health,
        )
        self._queue.append(message.model_dump(mode="json"))
        return True

    def enqueue_frame(
        self, jpeg_bytes: bytes, camera_id: str, frame_reference: int, annotated: bool
    ) -> bool:
        """Enqueue a frame; drops the incoming frame when video capacity is full."""
        import base64

        if (
            self._count("frame") >= self._cfg.network.video_queue_max
            or len(self._queue) >= self._cfg.network.offline_queue_max
        ):
            self._dropped_video_frames += 1
            self._append_audit(
                "cv.queue_video_dropped",
                {
                    "camera_id": camera_id,
                    "frame_reference": frame_reference,
                    "queued_frames": self.queued_frames,
                    "dropped_total": self._dropped_video_frames,
                },
            )
            return False
        message = FrameMessage(
            device_id=self._device_id,
            sent_at=time.time(),
            sequence=self._next_sequence(),
            camera_id=camera_id,
            frame_reference=frame_reference,
            annotated=annotated,
            jpeg_b64=base64.b64encode(jpeg_bytes).decode("ascii"),
        )
        self._queue.append(message.model_dump(mode="json"))
        return True

    def _fail_critical(self, kind: str, identity: str) -> None:
        self._critical_enqueue_failures += 1
        if kind == "event":
            self._dropped_events += 1
        else:
            self._dropped_health += 1
        self._append_audit(
            "cv.queue_critical_failure",
            {
                "kind": kind,
                "identity": identity,
                "critical_failures": self._critical_enqueue_failures,
                "queued_events": self.queued_events,
                "queued_health": self.queued_health,
            },
        )

    # -- network task -----------------------------------------------------

    def start(self) -> None:
        if self._task is None:
            self._task = asyncio.create_task(self._run())

    async def stop(self) -> None:
        if self._task is not None:
            self._task.cancel()
            await asyncio.gather(self._task, return_exceptions=True)
            self._task = None
            self._connected = False

    async def _run(self) -> None:
        url = (
            f"ws://{self._cfg.network.host}:{self._cfg.network.port}"
            f"{self._cfg.network.ws_path}?token={self._cfg.network.api_token}"
        )
        backoff = self._cfg.network.reconnect_backoff_s
        while True:
            try:
                async with websockets.connect(url, open_timeout=3, ping_interval=None) as ws:
                    self._connected = True
                    await ws.send(
                        Registration(
                            device_id=self._device_id,
                            source_type=str(self._cfg.camera.source_type),
                            model_version=self._cfg.detector.model_version,
                        ).model_dump_json()
                    )
                    while True:
                        if not self._queue:
                            await asyncio.sleep(0.05)
                            continue
                        payload = self._queue[0]
                        await ws.send(json.dumps(payload))
                        self._queue.popleft()
                        backoff = self._cfg.network.reconnect_backoff_s
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self._connected = False
                self._reconnects += 1
                self._last_error = str(exc)
                self._append_audit(
                    "cv.network_lost",
                    {"error": str(exc), "queued": len(self._queue)},
                )
                await asyncio.sleep(backoff)
                backoff = min(backoff * 2, self._cfg.network.max_backoff_s)

    def _append_audit(self, kind: str, payload: dict) -> None:
        if self._audit is not None:
            self._audit.append(kind, payload, time.time(), actor="cv-client")
