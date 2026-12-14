"""Visual event manager: validation, persistence, dedup and telemetry association.

No GPS coordinate is invented. A location is attached only when the caller
supplies genuinely valid, timestamp-aligned telemetry with ``gps_valid`` set.
The image centre is never projected to a ground position.
"""

from __future__ import annotations

import math
import time
from typing import Callable, Optional, Protocol

from ...core.geo import enu_to_geodetic
from ...core.models import GeoPoint, TelemetryFrame
from ..config import EventConfig
from ..models import (
    BoundingBox,
    EventType,
    GeoLocation,
    ReviewStatus,
    SourceType,
    Track,
    ValidationStatus,
    VisualEvent,
)


class AuditSink(Protocol):
    def append(self, kind: str, payload: dict, at_s: float, actor: str = "system") -> int: ...


TelemetryProvider = Callable[[str], Optional[TelemetryFrame]]


def event_type_for(class_name: str, hits: int) -> Optional[EventType]:
    mapping = {
        "person": EventType.PERSON_DETECTED,
        "visible_fire": EventType.VISIBLE_FIRE_INDICATED,
        "smoke": EventType.SMOKE_INDICATED,
        "flood": EventType.FLOOD_AREA_DETECTED,
        "water": EventType.FLOOD_AREA_DETECTED,
        "building_damage": EventType.BUILDING_DAMAGE_INDICATED,
        "debris": EventType.ROAD_OBSTRUCTION_DETECTED,
        "road_obstruction": EventType.ROAD_OBSTRUCTION_DETECTED,
    }
    event_type = mapping.get(class_name.lower())
    if event_type is None:
        return None
    if event_type == EventType.PERSON_DETECTED and hits > 1:
        return EventType.PERSON_TRACK_UPDATED
    return event_type


class EventManager:
    def __init__(
        self,
        config: EventConfig,
        origin: GeoPoint,
        telemetry_provider: Optional[TelemetryProvider] = None,
        audit: Optional[AuditSink] = None,
        clock: Callable[[], float] = time.time,
    ) -> None:
        self._cfg = config
        self._origin = origin
        self._telemetry = telemetry_provider
        self._audit = audit
        self._clock = clock
        self._persistence: dict[tuple[str, str, int], tuple[int, float]] = {}
        self._last_event: dict[tuple[str, str, EventType, int], float] = {}
        self._events: dict[str, VisualEvent] = {}
        self._sequence = 0

    def process_track(
        self,
        track: Track,
        frame_sequence: int,
        capture_timestamp: float,
        processing_timestamp: float,
        source_type: SourceType,
        camera_id: str,
        vehicle_id: str,
        model_version: str,
    ) -> Optional[VisualEvent]:
        event_type = event_type_for(track.class_name, track.hits)
        if event_type is None or track.confidence < self._cfg.confidence_threshold:
            return None
        if not math.isfinite(track.confidence):
            return None

        key = (vehicle_id, camera_id, track.track_id)
        count, last_at = self._persistence.get(key, (0, 0.0))
        if capture_timestamp - last_at > 1.0:
            count = 0
        count += 1
        self._persistence[key] = (count, capture_timestamp)
        if count < self._cfg.persistence_frames:
            return None

        dedup_key = (vehicle_id, camera_id, event_type, track.track_id)
        if capture_timestamp - self._last_event.get(dedup_key, -math.inf) < self._cfg.dedup_window_s:
            return None

        self._sequence += 1
        location = self._associate_location(vehicle_id, capture_timestamp)
        event = VisualEvent(
            event_id=f"vis-{vehicle_id}-{self._sequence:06d}",
            vehicle_id=vehicle_id,
            camera_id=camera_id,
            event_type=event_type,
            class_name=track.class_name,
            confidence=track.confidence,
            bounding_box=BoundingBox(
                x1=track.bbox.x1, y1=track.bbox.y1, x2=track.bbox.x2, y2=track.bbox.y2
            ),
            track_id=track.track_id,
            capture_timestamp=capture_timestamp,
            processing_timestamp=processing_timestamp,
            frame_reference=frame_sequence,
            source_type=source_type,
            location=location,
            model_version=model_version,
            validation_status=ValidationStatus.MODEL_NOT_VALIDATED,
            operator_review_status=ReviewStatus.PENDING,
            details={"persistence_frames": count, "class_id": track.class_name},
        )
        self._events[event.event_id] = event
        self._last_event[dedup_key] = capture_timestamp
        self._append_audit("cv.event", event.model_dump(mode="json"), "cv-engine")
        return event

    def failure_event(
        self,
        event_type: EventType,
        vehicle_id: str,
        camera_id: str,
        detail: str,
        frame_reference: int = -1,
        source_type: SourceType = SourceType.RECORDED_VIDEO,
    ) -> VisualEvent:
        self._sequence += 1
        now = self._clock()
        event = VisualEvent(
            event_id=f"vis-fail-{self._sequence:06d}",
            vehicle_id=vehicle_id,
            camera_id=camera_id,
            event_type=event_type,
            confidence=0.0,
            capture_timestamp=now,
            processing_timestamp=now,
            frame_reference=frame_reference,
            source_type=source_type,
            model_version="none",
            validation_status=ValidationStatus.REJECTED,
            details={"detail": detail},
        )
        self._events[event.event_id] = event
        self._append_audit("cv.failure", event.model_dump(mode="json"), "cv-engine")
        return event

    def review(
        self, event_id: str, status: ReviewStatus, note: str, actor: str = "operator"
    ) -> Optional[VisualEvent]:
        event = self._events.get(event_id)
        if event is None:
            return None
        updated = event.model_copy(
            update={"operator_review_status": status, "operator_note": note}
        )
        self._events[event_id] = updated
        self._append_audit(
            "cv.review",
            {"event_id": event_id, "status": status.value, "note": note, "actor": actor},
            actor,
        )
        return updated

    def events(self) -> list[VisualEvent]:
        return list(self._events.values())

    def _associate_location(
        self, vehicle_id: str, capture_timestamp: float
    ) -> Optional[GeoLocation]:
        if self._telemetry is None:
            return None
        frame = self._telemetry(vehicle_id)
        if frame is None or not frame.gps_valid or not frame.is_finite():
            return None
        if abs(frame.timestamp_s - capture_timestamp) > self._cfg.telemetry_match_s:
            return None
        geo = enu_to_geodetic(frame.position, self._origin)
        if not all(math.isfinite(v) for v in (geo.lat, geo.lon, geo.alt_msl)):
            return None
        return GeoLocation(lat=geo.lat, lon=geo.lon, alt_msl=geo.alt_msl)

    def _append_audit(self, kind: str, payload: dict, actor: str) -> None:
        if self._audit is None:
            return
        self._audit.append(kind, payload, self._clock(), actor=actor)
