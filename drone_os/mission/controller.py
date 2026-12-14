"""Mission lifecycle: initialization, observations, dynamic updates, completion."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

from ..core.fleet_state import FleetState
from ..core.models import (
    CameraFrame,
    MissionSpec,
    MissionStatus,
    ObservationEvent,
    PoI,
    ScenarioEvent,
)
from ..swarm.task_allocator import AllocationResult, TaskAllocator


@dataclass
class MissionUpdate:
    observations: list[ObservationEvent] = field(default_factory=list)
    scenario_events: list[ScenarioEvent] = field(default_factory=list)
    released: list[str] = field(default_factory=list)
    status: MissionStatus = MissionStatus.RUNNING


class MissionController:
    def __init__(
        self,
        mission: MissionSpec,
        fleet: FleetState,
        allocator: TaskAllocator,
        audit=None,
    ) -> None:
        self.mission = mission
        self.fleet = fleet
        self.allocator = allocator
        self.audit = audit
        self.status = MissionStatus.INIT
        self.started_at_s: Optional[float] = None
        self.finished_at_s: Optional[float] = None
        self.assignments: dict[str, str] = {}
        self.poi_visits: dict[str, set[str]] = {}
        self.observed: set[str] = set()
        self.observation_events: list[ObservationEvent] = []
        self.injected_events: list[ScenarioEvent] = []
        self.camera_evidence: list[dict] = []
        self.preemptions: list[tuple[str, str, str]] = []
        self.abort_reason = ""
        self._scheduled = sorted(mission.events, key=lambda e: (e.at_s, e.type))
        self._event_index = 0
        self._camera_hits: dict[tuple[str, str], float] = {}

    # -- lifecycle --------------------------------------------------------

    def initialize(self, now_s: float) -> None:
        for poi in self.mission.pois:
            if poi.id not in self.fleet.pois:
                self.fleet.add_poi(poi)
            self.poi_visits.setdefault(poi.id, set())
        for hazard in self.mission.hazards:
            if hazard.id not in self.fleet.hazards:
                self.fleet.add_hazard(hazard)
        self.started_at_s = now_s
        self.status = MissionStatus.RUNNING
        self._append_audit(
            "mission.initialized",
            {
                "mission_id": self.mission.id,
                "pois": sorted(self.fleet.pois),
                "hazards": sorted(self.fleet.hazards),
                "uavs": sorted(self.fleet.uavs),
            },
            now_s,
        )

    def process_events(self, now_s: float) -> list[ScenarioEvent]:
        due: list[ScenarioEvent] = []
        while self._event_index < len(self._scheduled):
            event = self._scheduled[self._event_index]
            if event.at_s > now_s:
                break
            self._event_index += 1
            due.append(event)
            self.injected_events.append(event)
            if event.type == "inject_poi" and event.poi is not None:
                self.inject_poi(event.poi, now_s)
        return due

    def inject_poi(self, poi: PoI, now_s: float) -> bool:
        if poi.id in self.fleet.pois:
            return False
        self.fleet.add_poi(poi)
        self.mission.pois.append(poi)
        self.poi_visits[poi.id] = set()
        self._append_audit(
            "mission.poi_injected",
            {"poi_id": poi.id, "priority": poi.priority, "urgent": poi.urgent},
            now_s,
        )
        return True

    def abort(self, reason: str, now_s: float) -> None:
        if self.status in (MissionStatus.COMPLETED, MissionStatus.ABORTED):
            return
        self.status = MissionStatus.ABORTED
        self.abort_reason = reason
        self.finished_at_s = now_s
        self._append_audit("mission.aborted", {"reason": reason}, now_s)

    # -- observations -----------------------------------------------------

    def ingest_camera(self, frames: list[CameraFrame]) -> None:
        for frame in frames:
            for det in frame.detections:
                if det.poi_id is None:
                    continue
                self._camera_hits[(det.poi_id, frame.uav_id)] = frame.timestamp_s
                self.camera_evidence.append(
                    {
                        "poi_id": det.poi_id,
                        "uav_id": frame.uav_id,
                        "at_s": frame.timestamp_s,
                        "confidence": round(det.confidence, 3),
                        "frame_id": frame.frame_id,
                    }
                )

    def update_observations(self, now_s: float) -> list[ObservationEvent]:
        events: list[ObservationEvent] = []
        for poi_id in sorted(self.fleet.pois):
            if poi_id in self.observed:
                continue
            poi = self.fleet.pois[poi_id]
            pos = self.fleet.poi_positions[poi_id]
            for uav in sorted(self.fleet.airborne(), key=lambda u: u.uav_id):
                if uav.mode.value in ("landing", "rtl"):
                    continue
                near = (
                    uav.position.horizontal_distance_to(pos) <= poi.radius_m
                    and abs(uav.position.z - pos.z) <= 150.0
                )
                cam_hit = self._camera_hits.get((poi_id, uav.uav_id), -1e9)
                camera = (
                    now_s - cam_hit <= 2.0
                    and uav.position.horizontal_distance_to(pos) <= 60.0
                )
                if not (near or camera):
                    continue
                visits = self.poi_visits.setdefault(poi_id, set())
                if uav.uav_id in visits:
                    continue
                visits.add(uav.uav_id)
                uav.visited_pois.add(poi_id)
                event = ObservationEvent(
                    poi_id=poi_id,
                    uav_id=uav.uav_id,
                    at_s=now_s,
                    visit_count=len(visits),
                    evidence="proximity" if near else "camera",
                )
                events.append(event)
                self.observation_events.append(event)
                self._append_audit(
                    "mission.observation",
                    {
                        "poi_id": poi_id,
                        "uav_id": uav.uav_id,
                        "visits": len(visits),
                        "required": poi.required_visits,
                        "evidence": event.evidence,
                    },
                    now_s,
                )
                if len(visits) >= poi.required_visits:
                    self.observed.add(poi_id)
                    self._append_audit(
                        "mission.poi_completed",
                        {"poi_id": poi_id, "uav_id": uav.uav_id},
                        now_s,
                    )
                if self.assignments.get(uav.uav_id) == poi_id:
                    del self.assignments[uav.uav_id]
                    uav.assigned_poi = None
                    uav.current_path.clear()
                break
        return events

    # -- assignment -------------------------------------------------------

    def pending_pois(self) -> list[str]:
        assigned = set(self.assignments.values())
        return [
            pid
            for pid in sorted(self.fleet.pois)
            if pid not in self.observed and pid not in assigned
        ]

    def apply_allocation(self, result: AllocationResult, now_s: float) -> list[str]:
        changed: list[str] = []
        for uav_id, assignment in sorted(result.assignments.items()):
            old = self.assignments.get(uav_id)
            if old == assignment.poi_id:
                continue
            self.assignments[uav_id] = assignment.poi_id
            uav = self.fleet.uavs[uav_id]
            uav.assigned_poi = assignment.poi_id
            uav.current_path.clear()
            changed.append(uav_id)
        for uav_id, old_poi, new_poi in result.preemptions:
            self.preemptions.append((uav_id, old_poi, new_poi))
            self._append_audit(
                "mission.preemption",
                {"uav_id": uav_id, "from_poi": old_poi, "to_poi": new_poi},
                now_s,
            )
        return changed

    def release_unavailable(self, now_s: float) -> list[str]:
        released: list[str] = []
        for uav_id, poi_id in list(self.assignments.items()):
            uav = self.fleet.uavs.get(uav_id)
            if uav is None:
                del self.assignments[uav_id]
                continue
            if uav.mode.value in ("rtl", "landing", "charging", "fault") or uav.link_outage:
                del self.assignments[uav_id]
                uav.assigned_poi = None
                uav.current_path.clear()
                released.append(uav_id)
                self._append_audit(
                    "mission.assignment_released",
                    {"uav_id": uav_id, "poi_id": poi_id, "mode": uav.mode.value},
                    now_s,
                )
        return released

    # -- evaluation -------------------------------------------------------

    def evaluate(self, now_s: float) -> MissionStatus:
        if self.status != MissionStatus.RUNNING:
            return self.status
        if self.fleet.pois and len(self.observed) >= len(self.fleet.pois):
            self.status = MissionStatus.COMPLETED
            self.finished_at_s = now_s
            self._append_audit(
                "mission.completed",
                {"observed": len(self.observed), "elapsed_s": now_s - (self.started_at_s or 0)},
                now_s,
            )
            return self.status
        if self.started_at_s is not None and now_s - self.started_at_s >= self.mission.duration_s:
            self.abort("mission duration elapsed", now_s)
        return self.status

    # -- KPIs -------------------------------------------------------------

    def coverage_pct(self) -> Optional[float]:
        total = len(self.fleet.pois)
        if total == 0:
            return None
        return len(self.observed) / total * 100.0

    def completion_pct(self) -> Optional[float]:
        total_required = sum(p.required_visits for p in self.fleet.pois.values())
        if total_required == 0:
            return None
        done = sum(
            min(len(self.poi_visits.get(pid, set())), p.required_visits)
            for pid, p in self.fleet.pois.items()
        )
        return done / total_required * 100.0

    def summary(self) -> dict:
        return {
            "mission_id": self.mission.id,
            "status": self.status.value,
            "started_at_s": self.started_at_s,
            "finished_at_s": self.finished_at_s,
            "pois_total": len(self.fleet.pois),
            "pois_observed": len(self.observed),
            "coverage_pct": self.coverage_pct(),
            "completion_pct": self.completion_pct(),
            "observations": len(self.observation_events),
            "assignments": dict(sorted(self.assignments.items())),
            "preemptions": len(self.preemptions),
            "camera_detections": len(self.camera_evidence),
            "abort_reason": self.abort_reason,
        }

    def _append_audit(self, kind: str, payload: dict, at_s: float) -> None:
        if self.audit is not None:
            self.audit.append(kind, payload, at_s, actor="mission-controller")
