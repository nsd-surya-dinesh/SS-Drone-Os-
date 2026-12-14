"""Camera -> timestamp -> preprocess -> detect -> track -> event pipeline.

Runs CPU-first with a bounded queue, configurable frame skipping and explicit
health reporting. Inference is independent of flight control: this runner never
imports or calls a HAL.
"""

from __future__ import annotations

import statistics
import time
from dataclasses import dataclass
from typing import Iterator, Optional

import numpy as np

from ..models import CVHealth, EventType, FrameEnvelope, SourceType, VisualEvent
from ..camera.sources import FrameSource, create_frame_source
from ..config import CVConfig, CameraConfig
from ..detection.adapters import DetectionAdapter, ModelUnavailable, create_detector
from ..event_manager.manager import EventManager
from ..preprocessing.pipeline import Preprocessor
from ..tracking.tracker import IoUTracker


@dataclass
class ProcessedFrame:
    envelope: FrameEnvelope
    overlay: np.ndarray
    events: list[VisualEvent]


class CVRunner:
    def __init__(
        self,
        config: CVConfig,
        event_manager: EventManager,
        source: Optional[FrameSource] = None,
        detector: Optional[DetectionAdapter] = None,
        clock=None,
    ) -> None:
        self._cfg = config
        self._events = event_manager
        self._clock = clock or time.time
        self._source = source
        self._detector = detector
        self._tracker = IoUTracker(config.tracker)
        self._pre = Preprocessor(config.camera)
        self._latencies: list[float] = []
        self._captured = 0
        self._processed = 0
        self._dropped = 0
        self._events_emitted = 0
        self._last_seq = 0
        self._last_capture = 0.0
        self._running = False
        self._detail = ""
        self._started_at = time.time()

    def start(self) -> None:
        if self._source is None:
            self._source = create_frame_source(self._cfg.camera)
        self._source.set_clock(self._clock)
        if self._detector is None:
            try:
                self._detector = create_detector(self._cfg.detector)
            except ModelUnavailable as exc:
                self._detail = str(exc)
                self._events.failure_event(
                    EventType.INFERENCE_FAILURE,
                    self._cfg.camera.vehicle_id,
                    self._cfg.camera.camera_id,
                    str(exc),
                    source_type=self._cfg.camera.source_type,
                )
                raise
        self._started_at = time.time()
        self._running = True

    def process(self, max_frames: Optional[int] = None) -> Iterator[ProcessedFrame]:
        if not self._running or self._source is None or self._detector is None:
            raise RuntimeError("CVRunner must be started before processing")
        camera_cfg: CameraConfig = self._cfg.camera
        for raw in self._source.frames():
            if max_frames is not None and self._processed >= max_frames:
                break
            if raw is None:
                self._dropped += 1
                continue
            envelope = self._source.envelope(raw, self._captured)
            self._captured += 1
            self._last_seq = envelope.sequence
            self._last_capture = envelope.capture_timestamp

            if envelope.sequence % (camera_cfg.frame_skip + 1) != 0:
                self._dropped += 1
                continue

            started = time.perf_counter()
            try:
                image = self._pre.prepare(envelope)
            except ValueError as exc:
                self._dropped += 1
                self._events.failure_event(
                    EventType.INFERENCE_FAILURE,
                    camera_cfg.vehicle_id,
                    camera_cfg.camera_id,
                    str(exc),
                    envelope.sequence,
                    camera_cfg.source_type,
                )
                continue

            envelope.processing_timestamp = time.time()
            detections = self._detector.detect(image)
            tracks = self._tracker.update(detections, envelope.sequence)
            emitted: list[VisualEvent] = []
            for track in tracks:
                event = self._events.process_track(
                    track,
                    envelope.sequence,
                    envelope.capture_timestamp,
                    envelope.processing_timestamp,
                    camera_cfg.source_type,
                    camera_cfg.camera_id,
                    camera_cfg.vehicle_id,
                    self._cfg.detector.model_version,
                )
                if event is not None:
                    emitted.append(event)
                    self._events_emitted += 1
            latency_ms = (time.perf_counter() - started) * 1000.0
            self._latencies.append(latency_ms)
            if len(self._latencies) > 1000:
                self._latencies.pop(0)
            self._processed += 1

            overlay = image.copy()
            if camera_cfg.show_overlay:
                import cv2

                for track in tracks:
                    x1, y1 = int(track.bbox.x1), int(track.bbox.y1)
                    x2, y2 = int(track.bbox.x2), int(track.bbox.y2)
                    cv2.rectangle(overlay, (x1, y1), (x2, y2), (0, 255, 0), 1)
                    cv2.putText(
                        overlay,
                        f"{track.class_name}:{track.track_id}:{track.confidence:.2f}",
                        (max(0, x1), max(12, y1 - 3)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.35,
                        (0, 255, 0),
                        1,
                    )
            yield ProcessedFrame(envelope=envelope, overlay=overlay, events=emitted)

    def stop(self) -> None:
        self._running = False
        if self._source is not None:
            self._source.close()

    def health(
        self,
        cpu_pct: Optional[float] = None,
        ram_mb: Optional[float] = None,
        temperature_c: Optional[float] = None,
    ) -> CVHealth:
        samples = sorted(self._latencies)
        elapsed = max(1e-9, time.time() - self._started_at)
        return CVHealth(
            source_type=self._cfg.camera.source_type,
            camera_ok=bool(self._source and self._source.ok),
            inference_ok=bool(self._detector is not None),
            frames_captured=self._captured,
            frames_processed=self._processed,
            frames_dropped=self._dropped,
            events_emitted=self._events_emitted,
            last_frame_sequence=self._last_seq,
            last_capture_timestamp=self._last_capture,
            inference_fps=round(self._processed / elapsed, 3) if self._processed else None,
            p50_latency_ms=round(statistics.median(samples), 3) if samples else None,
            p95_latency_ms=round(
                samples[min(len(samples) - 1, int(0.95 * (len(samples) - 1)))], 3
            ) if samples else None,
            cpu_pct=cpu_pct,
            ram_mb=ram_mb,
            temperature_c=temperature_c,
            model_version=self._cfg.detector.model_version,
            detail=self._detail or (self._source.detail if self._source else ""),
        )
