"""Authenticated laptop-Pi message protocol.

No autopilot commands are accepted on this channel. Payloads are validated
VisualEvent documents with sequence and timestamp metadata.
"""

from __future__ import annotations

import hmac
from typing import Any

from pydantic import BaseModel, ConfigDict, Field, field_validator

from ..models import CVHealth, VisualEvent


class EventMessage(BaseModel):
    model_config = ConfigDict(extra="forbid")

    kind: str = "event"
    device_id: str
    sent_at: float = Field(ge=0)
    sequence: int = Field(ge=0)
    event: VisualEvent


class HealthMessage(BaseModel):
    model_config = ConfigDict(extra="forbid")

    kind: str = "health"
    device_id: str
    sent_at: float = Field(ge=0)
    sequence: int = Field(ge=0)
    health: CVHealth


class FrameMessage(BaseModel):
    model_config = ConfigDict(extra="forbid")

    kind: str = "frame"
    device_id: str
    sent_at: float = Field(ge=0)
    sequence: int = Field(ge=0)
    camera_id: str
    frame_reference: int
    annotated: bool = False
    jpeg_b64: str

    @field_validator("jpeg_b64")
    @classmethod
    def non_empty(cls, v: str) -> str:
        if not v:
            raise ValueError("empty frame")
        return v


class Registration(BaseModel):
    model_config = ConfigDict(extra="forbid")

    kind: str = "register"
    device_id: str
    role: str = "companion"
    model_version: str = "unknown"
    source_type: str = "RECORDED_VIDEO"


MESSAGE_TYPES = {"event", "health", "register", "frame"}


def check_token(provided: str | None, expected: str) -> bool:
    if not provided:
        return False
    return hmac.compare_digest(provided, expected)


def parse_message(
    raw: dict[str, Any],
) -> EventMessage | HealthMessage | FrameMessage | Registration:
    kind = raw.get("kind")
    if kind not in MESSAGE_TYPES:
        raise ValueError("unsupported message kind")
    if kind == "event":
        return EventMessage.model_validate(raw)
    if kind == "health":
        return HealthMessage.model_validate(raw)
    if kind == "frame":
        return FrameMessage.model_validate(raw)
    return Registration.model_validate(raw)


class EventValidator:
    """Sequence and duplicate validation for received events."""

    def __init__(self) -> None:
        self._seen: set[str] = set()
        self._last_sequence: dict[str, int] = {}

    def accept(self, message: EventMessage) -> tuple[bool, str]:
        event = message.event
        if event.event_id in self._seen:
            return False, "duplicate event_id"
        device = message.device_id
        last = self._last_sequence.get(device, -1)
        if message.sequence <= last:
            return False, "out_of_order_sequence"
        self._last_sequence[device] = message.sequence
        self._seen.add(event.event_id)
        return True, "accepted"
