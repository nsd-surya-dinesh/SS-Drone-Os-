"""Bridge from visual events to the existing mission/safety control path.

CV never issues flight commands. A visual event may only propose a PoI, and
only after SafetyKernel validation of the event plus explicit mission policy.
Every proposal, acceptance and rejection is audited.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Optional

from pydantic import BaseModel, ConfigDict, Field

from ..core.models import GeoPoint, MissionStatus, PoI
from .models import EventType, VisualEvent


class CVEventPolicy(BaseModel):
    model_config = ConfigDict(extra="forbid")

    enabled: bool = True
    min_confidence: float = Field(default=0.75, ge=0.0, le=1.0)
    require_operator_review: bool = True
    reject_simulated_sources: bool = True
    urgent_types: list[EventType] = Field(
        default_factory=lambda: [EventType.VISIBLE_FIRE_INDICATED, EventType.SMOKE_INDICATED]
    )


@dataclass
class BridgeResult:
    event_id: str
    action: str  # proposed | accepted | rejected | ignored
    reason: str
    poi_id: Optional[str] = None


class CVEventBridge:
    def __init__(self, controller, policy: Optional[CVEventPolicy] = None) -> None:
        self._controller = controller
        self._policy = policy or CVEventPolicy()

    def process(self, event: VisualEvent, now_s: Optional[float] = None) -> BridgeResult:
        now = time.time() if now_s is None else now_s
        audit = self._controller.audit

        def record(action: str, reason: str, poi_id: str | None = None) -> BridgeResult:
            result = BridgeResult(event.event_id, action, reason, poi_id)
            audit.append("cv.mission_bridge", result.__dict__, now, actor="cv-event-bridge")
            return result

        if not self._policy.enabled:
            return record("ignored", "CV mission integration disabled")
        if event.confidence < self._policy.min_confidence:
            return record("rejected", "confidence below policy threshold")
        if (
            self._policy.reject_simulated_sources
            and event.source_type.value == "SIMULATED"
        ):
            return record("rejected", "simulated source cannot propose mission action")
        if self._controller.mission.status != MissionStatus.RUNNING:
            return record("rejected", f"mission not running: {self._controller.mission.status.value}")

        verdict = self._controller.safety.validate_visual_event(
            event, now, require_operator_review=self._policy.require_operator_review
        )
        if not verdict.approved:
            return record("rejected", "; ".join(verdict.reasons))

        assert event.location is not None
        urgent = event.event_type in self._policy.urgent_types
        poi = PoI(
            id=f"cv-{event.event_id}",
            name=f"CV {event.event_type.value}",
            location=GeoPoint(
                lat=event.location.lat,
                lon=event.location.lon,
                alt_msl=event.location.alt_msl,
            ),
            priority=9 if urgent else 5,
            urgent=urgent,
            radius_m=20.0,
            description=f"Visual event {event.event_id}; confidence {event.confidence:.2f}",
        )
        if self._controller.mission.inject_poi(poi, now):
            return record("accepted", "visual PoI injected for allocation", poi.id)
        return record("ignored", "PoI already present")
