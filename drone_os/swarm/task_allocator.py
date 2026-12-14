"""Energy-aware, priority-based task allocation with urgent preemption."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

from ..config import SafetyConfig
from ..core.fleet_state import FleetState
from ..core.models import PoI, UAVState, Vec3


@dataclass
class Assignment:
    uav_id: str
    poi_id: str
    score: float
    eta_s: float
    mission_energy_wh: float
    feasible: bool = True
    reason: str = ""

    def to_dict(self) -> dict:
        return {
            "uav_id": self.uav_id,
            "poi_id": self.poi_id,
            "score": round(self.score, 3),
            "eta_s": round(self.eta_s, 1),
            "mission_energy_wh": round(self.mission_energy_wh, 2),
            "feasible": self.feasible,
            "reason": self.reason,
        }


@dataclass
class AllocationResult:
    assignments: dict[str, Assignment] = field(default_factory=dict)
    unassigned: dict[str, str] = field(default_factory=dict)
    preemptions: list[tuple[str, str, str]] = field(default_factory=list)

    def to_dict(self) -> dict:
        return {
            "assignments": {k: v.to_dict() for k, v in self.assignments.items()},
            "unassigned": self.unassigned,
            "preemptions": self.preemptions,
        }


class TaskAllocator:
    """Greedy priority/energy allocator with urgent preemption.

    A UAV is only assigned a task when it can reach the PoI, observe it and
    return home while keeping the emergency battery reserve.
    """

    def __init__(
        self,
        safety: SafetyConfig,
        reserve_fraction: Optional[float] = None,
        observation_time_s: float = 10.0,
        preemption_priority_gap: int = 1,
    ) -> None:
        self.safety = safety
        self.reserve_fraction = (
            safety.battery_reserve_fraction
            if reserve_fraction is None
            else reserve_fraction
        )
        self.observation_time_s = observation_time_s
        self.preemption_priority_gap = preemption_priority_gap

    # -- energy estimation ------------------------------------------------

    def estimate_mission_energy(self, uav: UAVState, poi_pos: Vec3) -> float:
        bm = uav.battery_model
        speed = uav.spec.cruise_speed_mps
        outbound = uav.position.distance_to(poi_pos)
        go_wh = bm.energy_for_distance_wh(outbound, speed)
        return_wh = bm.estimate_return_wh(poi_pos, uav.home, speed)
        hover_wh = bm.power_w(0.0) * self.observation_time_s / 3600.0
        return go_wh + return_wh + hover_wh

    def reserve_wh(self, uav: UAVState) -> float:
        fraction = max(uav.spec.reserve_fraction, self.reserve_fraction)
        return fraction * uav.spec.capacity_wh

    def can_accept(self, uav: UAVState, poi_pos: Vec3) -> bool:
        if uav.battery.remaining_wh <= self.reserve_wh(uav):
            return False
        return (
            uav.battery.remaining_wh - self.estimate_mission_energy(uav, poi_pos)
            >= self.reserve_wh(uav)
        )

    # -- allocation -------------------------------------------------------

    def allocate(
        self,
        fleet: FleetState,
        pois: dict[str, PoI],
        pending: list[str],
        current: dict[str, str],
        relay_ids: set[str],
        now_s: float,
    ) -> AllocationResult:
        result = AllocationResult()
        available = [
            u
            for u in fleet.uavs.values()
            if u.uav_id not in relay_ids
            and u.mode.value not in ("fault", "charging")
            and u.battery.remaining_wh > self.reserve_wh(u)
        ]
        if not available:
            for poi_id in pending:
                result.unassigned[poi_id] = "no available UAV"
            return result

        # Keep valid existing assignments.
        assigned: dict[str, str] = {}
        for uav_id, poi_id in current.items():
            uav = fleet.uavs.get(uav_id)
            if uav is not None and poi_id in pois and uav.mode.value not in ("fault", "charging"):
                assigned[uav_id] = poi_id

        queue = sorted(
            (poi_id for poi_id in pending if poi_id in pois and poi_id not in assigned.values()),
            key=lambda pid: (-pois[pid].priority, not pois[pid].urgent, pid),
        )
        guard = 0
        while queue and guard < 200:
            guard += 1
            poi_id = queue.pop(0)
            poi = pois[poi_id]
            poi_pos = fleet.poi_positions[poi_id]

            candidates: list[tuple[float, UAVState, bool]] = []
            for uav in available:
                feasible = self.can_accept(uav, poi_pos)
                if not feasible:
                    continue
                eta = (
                    uav.position.distance_to(poi_pos) / max(1.0, uav.spec.cruise_speed_mps)
                    + self.observation_time_s
                )
                busy = uav.uav_id in assigned
                urgency = 1.5 if poi.urgent else 1.0
                score = (
                    (poi.priority * urgency)
                    / (1.0 + eta / 120.0)
                    * (0.5 + 0.5 * uav.battery.fraction)
                    * (0.45 if busy else 1.0)
                )
                candidates.append((score, uav, busy))

            if not candidates:
                result.unassigned[poi_id] = "no UAV can reach with reserve"

            candidates.sort(key=lambda c: (-c[0], c[1].uav_id))
            placed = False
            for score, uav, busy in candidates:
                old_poi = assigned.get(uav.uav_id)
                if busy and old_poi is not None:
                    old = pois.get(old_poi)
                    old_priority = old.priority if old else 0
                    is_urgent = poi.urgent or poi.priority >= 8
                    if not (is_urgent and poi.priority > old_priority + self.preemption_priority_gap):
                        continue
                    # Preempt: the old PoI goes back to the queue.
                    result.preemptions.append((uav.uav_id, old_poi, poi_id))
                    del assigned[uav.uav_id]
                    if old_poi not in queue and old_poi not in result.unassigned:
                        queue.append(old_poi)
                        queue.sort(
                            key=lambda pid: (-pois[pid].priority, not pois[pid].urgent, pid)
                        )
                eta = (
                    uav.position.distance_to(poi_pos) / max(1.0, uav.spec.cruise_speed_mps)
                    + self.observation_time_s
                )
                assigned[uav.uav_id] = poi_id
                result.assignments[uav.uav_id] = Assignment(
                    uav_id=uav.uav_id,
                    poi_id=poi_id,
                    score=score,
                    eta_s=eta,
                    mission_energy_wh=self.estimate_mission_energy(uav, poi_pos),
                )
                placed = True
                break
            if not placed and poi_id not in result.unassigned:
                result.unassigned[poi_id] = "all capable UAVs are committed to higher-priority tasks"

        # Existing assignments that were not part of this round stay in place.
        for uav_id, poi_id in assigned.items():
            if uav_id not in result.assignments:
                uav = fleet.uavs[uav_id]
                poi_pos = fleet.poi_positions[poi_id]
                result.assignments[uav_id] = Assignment(
                    uav_id=uav_id,
                    poi_id=poi_id,
                    score=0.0,
                    eta_s=uav.position.distance_to(poi_pos) / max(1.0, uav.spec.cruise_speed_mps),
                    mission_energy_wh=self.estimate_mission_energy(uav, poi_pos),
                    reason="retained",
                )
        return result
