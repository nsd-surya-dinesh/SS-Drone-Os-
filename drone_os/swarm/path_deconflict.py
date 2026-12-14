"""3D waypoint planning with hazard avoidance, geofencing and deconfliction.

UAVs are staggered across altitude layers.  If a planned path still comes
within the minimum separation of another UAV's current or planned path, the
planner retries at a higher layer.  Hazard volumes are treated as cylinders.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

from ..config import SafetyConfig
from ..core.fleet_state import FleetState
from ..core.models import HazardZone, UAVState, Vec3


@dataclass
class PlannedPath:
    uav_id: str
    waypoints: list[Vec3] = field(default_factory=list)
    cruise_alt_m: float = 0.0
    length_m: float = 0.0
    conflicts_resolved: bool = True
    warnings: list[str] = field(default_factory=list)

    def to_dict(self) -> dict:
        return {
            "uav_id": self.uav_id,
            "waypoints": [w.to_dict() for w in self.waypoints],
            "cruise_alt_m": self.cruise_alt_m,
            "length_m": round(self.length_m, 1),
            "conflicts_resolved": self.conflicts_resolved,
            "warnings": self.warnings,
        }


def _closest_point_on_segment_2d(a: Vec3, b: Vec3, p: Vec3) -> tuple[Vec3, float]:
    abx, aby = b.x - a.x, b.y - a.y
    denom = abx * abx + aby * aby
    if denom < 1e-9:
        return Vec3(a.x, a.y, a.z), math.hypot(p.x - a.x, p.y - a.y)
    t = ((p.x - a.x) * abx + (p.y - a.y) * aby) / denom
    t = max(0.0, min(1.0, t))
    cx, cy = a.x + abx * t, a.y + aby * t
    return Vec3(cx, cy, a.z), math.hypot(p.x - cx, p.y - cy)


def _sample_polyline(points: list[Vec3], step_m: float = 5.0) -> list[Vec3]:
    samples: list[Vec3] = []
    for a, b in zip(points, points[1:]):
        seg = a.distance_to(b)
        n = max(1, int(math.ceil(seg / step_m)))
        for i in range(n):
            t = i / n
            samples.append(a + (b - a) * t)
    if points:
        samples.append(points[-1])
    return samples


class PathPlanner:
    def __init__(
        self,
        fleet: FleetState,
        safety: SafetyConfig,
        base_alt_m: float = 30.0,
        stagger_m: float = 15.0,
        max_layers: int = 6,
        hazard_margin_m: float = 10.0,
    ) -> None:
        self.fleet = fleet
        self.safety = safety
        self.base_alt_m = base_alt_m
        self.stagger_m = stagger_m
        self.max_layers = max_layers
        self.hazard_margin_m = hazard_margin_m

    # -- altitude layers --------------------------------------------------

    def layer_for(self, uav_id: str) -> int:
        ids = sorted(self.fleet.uav_ids())
        try:
            return ids.index(uav_id) % self.max_layers
        except ValueError:
            return 0

    def cruise_altitude(self, uav_id: str, attempt: int = 0) -> float:
        uav = self.fleet.uav(uav_id)
        max_alt = min(self.safety.max_altitude_m, uav.spec.max_altitude_m) - 2.0
        alt = self.base_alt_m + (self.layer_for(uav_id) + attempt) % self.max_layers * self.stagger_m
        return max(uav.spec.min_altitude_m + 2.0, min(alt, max_alt))

    # -- planning ---------------------------------------------------------

    def plan(
        self,
        uav: UAVState,
        goal: Vec3,
        other_paths: Optional[dict[str, list[Vec3]]] = None,
        now_s: float = 0.0,
        exact_altitude: bool = False,
    ) -> PlannedPath:
        other_paths = other_paths or {}
        other_samples = self._other_samples(uav.uav_id, other_paths)
        last: Optional[PlannedPath] = None
        for attempt in range(self.max_layers):
            alt = self.cruise_altitude(uav.uav_id, attempt)
            waypoints = self._build_route(uav, goal, alt, exact_altitude)
            length = sum(a.distance_to(b) for a, b in zip(waypoints, waypoints[1:]))
            planned = PlannedPath(
                uav_id=uav.uav_id,
                waypoints=waypoints,
                cruise_alt_m=alt,
                length_m=length,
            )
            conflict = self._conflicts(waypoints, other_samples)
            if not conflict:
                return planned
            planned.conflicts_resolved = False
            planned.warnings.append(
                f"separation conflict at {alt:.0f} m layer; trying a higher layer"
            )
            last = planned
        if last is not None:
            last.warnings.append("no conflict-free altitude layer available")
        return last or PlannedPath(uav.uav_id)

    def _other_samples(
        self, self_id: str, other_paths: dict[str, list[Vec3]]
    ) -> list[list[Vec3]]:
        samples: list[list[Vec3]] = []
        for uid, path in other_paths.items():
            if uid == self_id:
                continue
            samples.append(_sample_polyline(path) if len(path) > 1 else list(path))
        for uid, other in self.fleet.uavs.items():
            if uid == self_id or not other.is_airborne:
                continue
            samples.append([other.position])
        return samples

    def _build_route(self, uav: UAVState, goal: Vec3, alt: float, exact_altitude: bool = False) -> list[Vec3]:
        start = Vec3(uav.position.x, uav.position.y, uav.position.z)
        max_alt = min(self.safety.max_altitude_m, uav.spec.max_altitude_m) - 2.0
        target_alt = alt
        if goal.z >= self.safety.min_altitude_m:
            if exact_altitude:
                target_alt = min(max(goal.z, self.safety.min_altitude_m), max_alt)
            elif goal.z > alt:
                target_alt = min(goal.z, max_alt)
        target = Vec3(goal.x, goal.y, target_alt)
        points: list[Vec3] = [Vec3(start.x, start.y, alt), target]
        points = [self._clamp_geofence(p) for p in points]

        for _ in range(8):
            inserted = False
            for a, b in zip(points, points[1:]):
                detour = self._first_hazard_detour(a, b, alt)
                if detour is not None:
                    idx = points.index(b)
                    points.insert(idx, detour)
                    inserted = True
                    break
            if not inserted:
                break

        # Remove near-duplicate consecutive points.
        deduped: list[Vec3] = []
        for p in points:
            if not deduped or deduped[-1].distance_to(p) > 1.0:
                deduped.append(p)
        return deduped

    def _first_hazard_detour(self, a: Vec3, b: Vec3, alt: float) -> Optional[Vec3]:
        for hazard_id in sorted(self.fleet.hazards):
            hazard: HazardZone = self.fleet.hazards[hazard_id]
            center = self.fleet.hazard_centers[hazard_id]
            if not (hazard.floor_m <= alt <= hazard.ceiling_m):
                continue
            closest, dist = _closest_point_on_segment_2d(a, b, center)
            clearance = hazard.radius_m + self.hazard_margin_m
            if dist >= clearance:
                continue
            dx, dy = b.x - a.x, b.y - a.y
            norm = math.hypot(dx, dy) or 1.0
            perp = Vec3(-dy / norm, dx / norm, 0.0)
            to_center = Vec3(center.x - closest.x, center.y - closest.y, 0.0)
            if perp.x * to_center.x + perp.y * to_center.y > 0:
                perp = perp * -1.0
            detour = Vec3(
                closest.x + perp.x * (clearance + 5.0),
                closest.y + perp.y * (clearance + 5.0),
                alt,
            )
            detour = self._clamp_geofence(detour)
            # If the detour itself is in another hazard, push out further.
            for _ in range(4):
                hit = self.fleet.hazard_containing(detour)
                if hit is None:
                    break
                hc = self.fleet.hazard_centers[hit.id]
                v = Vec3(detour.x - hc.x, detour.y - hc.y, 0.0)
                n = v.horizontal_norm() or 1.0
                detour = Vec3(
                    detour.x + v.x / n * (hit.radius_m + self.hazard_margin_m + 5.0),
                    detour.y + v.y / n * (hit.radius_m + self.hazard_margin_m + 5.0),
                    detour.z,
                )
                detour = self._clamp_geofence(detour)
            return detour
        return None

    def _clamp_geofence(self, p: Vec3) -> Vec3:
        base = self.fleet.base_enu
        limit = max(1.0, self.fleet.geofence_radius_m - 2.0)
        dx, dy = p.x - base.x, p.y - base.y
        dist = math.hypot(dx, dy)
        if dist <= limit:
            return p
        scale = limit / dist
        return Vec3(base.x + dx * scale, base.y + dy * scale, p.z)

    def _conflicts(self, waypoints: list[Vec3], others: list[list[Vec3]]) -> bool:
        if len(waypoints) < 2:
            return False
        samples = _sample_polyline(waypoints)
        sep = self.safety.min_separation_m
        for other in others:
            for a in samples:
                for b in other:
                    if a.distance_to(b) < sep:
                        return True
        return False
