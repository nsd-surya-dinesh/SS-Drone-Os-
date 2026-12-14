"""Data contracts for visual intelligence events.

Events are immutable, serialisable and validated on ingestion. GPS coordinates
are attached only from genuinely valid, timestamp-aligned telemetry; the
image centre is never treated as an object's ground location.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Optional

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator


class EventType(str, Enum):
    PERSON_DETECTED = "PERSON_DETECTED"
    POSSIBLE_SURVIVOR_SIGHTING = "POSSIBLE_SURVIVOR_SIGHTING"
    PERSON_TRACK_UPDATED = "PERSON_TRACK_UPDATED"
    FLOOD_AREA_DETECTED = "FLOOD_AREA_DETECTED"
    BUILDING_DAMAGE_INDICATED = "BUILDING_DAMAGE_INDICATED"
    ROAD_OBSTRUCTION_DETECTED = "ROAD_OBSTRUCTION_DETECTED"
    VISIBLE_FIRE_INDICATED = "VISIBLE_FIRE_INDICATED"
    SMOKE_INDICATED = "SMOKE_INDICATED"
    CAMERA_FAILURE = "CAMERA_FAILURE"
    INFERENCE_FAILURE = "INFERENCE_FAILURE"


class SourceType(str, Enum):
    SIMULATED = "SIMULATED"
    RECORDED_VIDEO = "RECORDED_VIDEO"
    PHYSICAL_CAMERA = "PHYSICAL_CAMERA"


class ValidationStatus(str, Enum):
    UNVALIDATED = "UNVALIDATED"
    MODEL_NOT_VALIDATED = "MODEL_NOT_VALIDATED"
    VALIDATED = "VALIDATED"
    REJECTED = "REJECTED"


class ReviewStatus(str, Enum):
    PENDING = "PENDING"
    CONFIRMED = "CONFIRMED"
    REJECTED = "REJECTED"
    UNCERTAIN = "UNCERTAIN"


class BoundingBox(BaseModel):
    model_config = ConfigDict(frozen=True)

    x1: float
    y1: float
    x2: float
    y2: float

    @property
    def area(self) -> float:
        return max(0.0, self.x2 - self.x1) * max(0.0, self.y2 - self.y1)

    def iou(self, other: "BoundingBox") -> float:
        ix1 = max(self.x1, other.x1)
        iy1 = max(self.y1, other.y1)
        ix2 = min(self.x2, other.x2)
        iy2 = min(self.y2, other.y2)
        inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
        union = self.area + other.area - inter
        return inter / union if union > 0 else 0.0

    @field_validator("x1", "y1", "x2", "y2")
    @classmethod
    def finite(cls, v: float) -> float:
        if not math.isfinite(v):
            raise ValueError("bounding box coordinate must be finite")
        return v

    @model_validator(mode="after")
    def ordered(self) -> "BoundingBox":
        if self.x2 < self.x1 or self.y2 < self.y1:
            raise ValueError("bounding box must be ordered (x1<=x2, y1<=y2)")
        return self


@dataclass(slots=True)
class Detection:
    class_name: str
    confidence: float
    bbox: BoundingBox
    class_id: int = 0
    attributes: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not math.isfinite(self.confidence) or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("confidence must be finite and in [0, 1]")


@dataclass(slots=True)
class Track:
    track_id: int
    bbox: BoundingBox
    class_name: str
    confidence: float
    hits: int = 1
    age: int = 0
    last_frame: int = 0


@dataclass
class FrameEnvelope:
    """One processed frame with provenance and timing."""

    frame: np.ndarray
    source_type: SourceType
    camera_id: str
    vehicle_id: str
    sequence: int
    capture_timestamp: float
    source_frame_id: int
    processing_timestamp: float = 0.0
    width: int = 0
    height: int = 0

    def __post_init__(self) -> None:
        self.height, self.width = self.frame.shape[:2]


class GeoLocation(BaseModel):
    model_config = ConfigDict(frozen=True)

    lat: float = Field(ge=-90.0, le=90.0)
    lon: float = Field(ge=-180.0, le=180.0)
    alt_msl: float = 0.0
    accuracy_note: str = "telemetry-coupled; not a ground projection"


class VisualEvent(BaseModel):
    """Unified visual event forwarded between Pi, GCS and SS Drone OS."""

    model_config = ConfigDict(frozen=True)

    event_id: str
    vehicle_id: str
    camera_id: str
    event_type: EventType
    class_name: str = "unknown"
    confidence: float = Field(ge=0.0, le=1.0)
    bounding_box: Optional[BoundingBox] = None
    track_id: Optional[int] = None
    capture_timestamp: float
    processing_timestamp: float
    frame_reference: int
    source_type: SourceType
    location: Optional[GeoLocation] = None
    model_version: str
    validation_status: ValidationStatus = ValidationStatus.MODEL_NOT_VALIDATED
    operator_review_status: ReviewStatus = ReviewStatus.PENDING
    operator_note: str = ""
    details: dict[str, Any] = Field(default_factory=dict)

    @field_validator("capture_timestamp", "processing_timestamp")
    @classmethod
    def finite_time(cls, v: float) -> float:
        if not math.isfinite(v) or v < 0:
            raise ValueError("timestamp must be finite and non-negative")
        return v

    @field_validator("confidence")
    @classmethod
    def finite_confidence(cls, v: float) -> float:
        if not math.isfinite(v):
            raise ValueError("confidence must be finite")
        return v

    @field_validator("track_id")
    @classmethod
    def positive_track(cls, v: Optional[int]) -> Optional[int]:
        if v is not None and v < 0:
            raise ValueError("track_id must be non-negative")
        return v


class CVHealth(BaseModel):
    """Runtime health record; every field is measured, never inferred."""

    source_type: SourceType
    camera_ok: bool = False
    inference_ok: bool = False
    frames_captured: int = 0
    frames_processed: int = 0
    frames_dropped: int = 0
    events_emitted: int = 0
    last_frame_sequence: int = 0
    last_capture_timestamp: float = 0.0
    inference_fps: Optional[float] = None
    p50_latency_ms: Optional[float] = None
    p95_latency_ms: Optional[float] = None
    cpu_pct: Optional[float] = None
    ram_mb: Optional[float] = None
    temperature_c: Optional[float] = None
    model_version: str = "none"
    detail: str = ""

    def to_dict(self) -> dict[str, Any]:
        return self.model_dump()
