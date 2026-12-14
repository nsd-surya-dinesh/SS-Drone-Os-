"""Dynamic relay management with two-phase handoff and store-and-forward.

A relay UAV is repositioned to bridge disconnected nodes.  The handoff is
two-phase:

* **PREPARE** - the incoming relay flies to the bridge point while the backup
  relay stays on station, so coverage is never intentionally dropped.
* **COMMIT** - once the link is verified from the new position, the backup is
  released and the handoff settles.

If the situation heals on its own, or the incoming relay fails, the handoff is
cancelled or replaced without losing the backup.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

from ..core.models import Vec3
from .rf_model import RFConfig, margin_db
from .routing import BASE_NODE, MeshGraph


@dataclass
class RelayHandoff:
    relay_id: str
    backup_relay_id: Optional[str]
    target: Vec3
    phase: str  # prepare | commit
    started_at_s: float
    disconnected_at_s: float
    target_nodes: list[str] = field(default_factory=list)
    committed_at_s: Optional[float] = None


@dataclass
class RelayDecision:
    relay_id: str
    action: str  # goto | hold | release
    target: Optional[Vec3]
    phase: str
    reason: str


class RelayManager:
    def __init__(
        self,
        relay_ids: list[str],
        rf: RFConfig,
        base_pos: Vec3,
        seed: int = 42,
        handoff_margin_db: float = 4.0,
        settle_time_s: float = 5.0,
        min_relay_alt_m: float = 40.0,
        max_relay_alt_m: float = 100.0,
        arrival_radius_m: float = 15.0,
        min_route_quality: float = 0.35,
    ) -> None:
        self.relay_ids = sorted(relay_ids)
        self.rf = rf
        self.base_pos = base_pos
        self.seed = seed
        self.handoff_margin_db = handoff_margin_db
        self.settle_time_s = settle_time_s
        self.min_relay_alt_m = min_relay_alt_m
        self.max_relay_alt_m = max_relay_alt_m
        self.arrival_radius_m = arrival_radius_m
        self.min_route_quality = min_route_quality
        self.handoff: Optional[RelayHandoff] = None
        self.recovery_times_s: list[float] = []
        self._positions: dict[str, Vec3] = {}
        self._healthy: set[str] = set()
        self._available_relays: set[str] = set(self.relay_ids)

    # -- public API -------------------------------------------------------

    def update(
        self,
        positions: dict[str, Vec3],
        healthy: set[str],
        now_s: float,
        available_relays: Optional[set[str]] = None,
    ) -> list[RelayDecision]:
        self._positions = dict(positions)
        self._healthy = set(healthy)
        if available_relays is not None:
            self._available_relays = set(available_relays) & set(self.relay_ids)

        decisions: list[RelayDecision] = []
        disconnected = self._disconnected_nodes()
        if not disconnected:
            return self._handle_healed(now_s, decisions)

        if self.handoff is None:
            self._start_handoff(disconnected, now_s, decisions)
            return decisions

        h = self.handoff
        relay_pos = self._positions.get(h.relay_id)
        if h.relay_id not in self._healthy or relay_pos is None:
            # Incoming relay failed: replace it, keep the backup and clock.
            self._replace_relay(disconnected, now_s, decisions)
            return decisions

        if h.phase == "prepare":
            if relay_pos.distance_to(h.target) <= self.arrival_radius_m:
                if self._connectivity_restored_with(h.relay_id, relay_pos):
                    h.phase = "commit"
                    h.committed_at_s = now_s
                    self.recovery_times_s.append(now_s - h.disconnected_at_s)
                    decisions.append(
                        RelayDecision(
                            h.relay_id, "hold", h.target, "commit",
                            "new relay on station, link verified",
                        )
                    )
                    if h.backup_relay_id:
                        decisions.append(
                            RelayDecision(
                                h.backup_relay_id, "release", None, "commit",
                                "backup relay released after verified handoff",
                            )
                        )
                else:
                    decisions.append(
                        RelayDecision(
                            h.relay_id, "goto", h.target, "prepare",
                            "relay arrived but link not verified yet",
                        )
                    )
            else:
                decisions.append(
                    RelayDecision(
                        h.relay_id, "goto", h.target, "prepare",
                        "repositioning while backup holds",
                    )
                )
                if h.backup_relay_id:
                    decisions.append(
                        RelayDecision(
                            h.backup_relay_id, "hold", None, "prepare",
                            "backup stays on station during handoff",
                        )
                    )
            return decisions

        # commit phase
        if h.committed_at_s is not None and now_s - h.committed_at_s >= self.settle_time_s:
            decisions.append(
                RelayDecision(h.relay_id, "hold", h.target, "complete", "handoff settled")
            )
            self.handoff = None
        else:
            decisions.append(
                RelayDecision(h.relay_id, "hold", h.target, "commit", "settling handoff")
            )
        return decisions

    @property
    def has_handoff(self) -> bool:
        return self.handoff is not None

    def summary(self) -> dict:
        return {
            "handoff": None
            if self.handoff is None
            else {
                "relay_id": self.handoff.relay_id,
                "backup": self.handoff.backup_relay_id,
                "phase": self.handoff.phase,
                "target": self.handoff.target.to_dict(),
                "age_s": None,
            },
            "recovery_times_s": list(self.recovery_times_s),
            "mean_recovery_s": (
                sum(self.recovery_times_s) / len(self.recovery_times_s)
                if self.recovery_times_s
                else None
            ),
        }

    # -- internals --------------------------------------------------------

    def _nodes(self, override: Optional[dict[str, Vec3]] = None) -> dict[str, Vec3]:
        nodes = {
            uid: pos
            for uid, pos in self._positions.items()
            if uid in self._healthy
        }
        nodes[BASE_NODE] = self.base_pos
        if override:
            nodes.update(override)
        return nodes

    def _connected_map(
        self, override: Optional[dict[str, Vec3]] = None
    ) -> dict[str, float]:
        """Return node -> route bottleneck probability (0.0 when unreachable)."""
        graph = MeshGraph(self._nodes(override), self.rf, self.seed)
        result: dict[str, float] = {}
        for uid in graph.nodes:
            if uid == BASE_NODE:
                continue
            route = graph.shortest_etx_route(uid, BASE_NODE)
            result[uid] = route.bottleneck_p if route.reachable else 0.0
        return result

    def _disconnected_nodes(self) -> list[str]:
        connected = self._connected_map()
        return sorted(
            uid
            for uid, quality in connected.items()
            if quality < self.min_route_quality and uid not in self.relay_ids
        )

    def _connectivity_restored_with(self, relay_id: str, pos: Vec3) -> bool:
        connected = self._connected_map({relay_id: pos})
        targets = self.handoff.target_nodes if self.handoff else self._disconnected_nodes()
        return all(
            connected.get(uid, 0.0) >= self.min_route_quality for uid in targets
        )

    def _disconnected_nodes_at_start(self) -> list[str]:
        if self.handoff is not None:
            return list(self.handoff.target_nodes)
        return self._disconnected_nodes()

    def _choose_target(self, disconnected: list[str]) -> Vec3:
        points = [self._positions[uid] for uid in disconnected if uid in self._positions]
        if not points:
            return self.base_pos
        best: tuple[float, Vec3] | None = None
        for frac in (0.25, 0.35, 0.5, 0.65, 0.75):
            for alt in (self.min_relay_alt_m, (self.min_relay_alt_m + self.max_relay_alt_m) / 2, self.max_relay_alt_m):
                px = sum(p.x for p in points) / len(points)
                py = sum(p.y for p in points) / len(points)
                candidate = Vec3(
                    px + (self.base_pos.x - px) * frac,
                    py + (self.base_pos.y - py) * frac,
                    alt,
                )
                worst = math.inf
                for p in points:
                    to_relay = margin_db(p.distance_to(candidate), self.rf)
                    to_base = margin_db(candidate.distance_to(self.base_pos), self.rf)
                    worst = min(
                        worst,
                        to_relay - 1.28 * self.rf.shadow_sigma_db,
                        to_base - 1.28 * self.rf.shadow_sigma_db,
                    )
                # Prefer targets that need less relay travel when scores tie.
                relay_dist = min(
                    (
                        self._positions[r].distance_to(candidate)
                        for r in self._available_relays
                        if r in self._positions
                    ),
                    default=0.0,
                )
                score = worst - 0.001 * relay_dist
                if best is None or score > best[0]:
                    best = (score, candidate)
        return best[1] if best else self.base_pos

    def _start_handoff(
        self, disconnected: list[str], now_s: float, decisions: list[RelayDecision]
    ) -> None:
        target = self._choose_target(disconnected)
        relay = self._pick_relay(target, exclude=set())
        if relay is None:
            return
        backup = self._pick_backup(target, exclude={relay})
        self.handoff = RelayHandoff(
            relay_id=relay,
            backup_relay_id=backup,
            target=target,
            phase="prepare",
            started_at_s=now_s,
            disconnected_at_s=now_s,
            target_nodes=list(disconnected),
        )
        decisions.append(
            RelayDecision(relay, "goto", target, "prepare", "bridging disconnected nodes")
        )
        if backup:
            decisions.append(
                RelayDecision(backup, "hold", None, "prepare", "backup holds during handoff")
            )

    def _replace_relay(
        self, disconnected: list[str], now_s: float, decisions: list[RelayDecision]
    ) -> None:
        assert self.handoff is not None
        old = self.handoff
        target = self._choose_target(disconnected)
        relay = self._pick_relay(target, exclude={old.relay_id})
        if relay is None:
            decisions.append(
                RelayDecision(old.relay_id, "release", None, "prepare", "no relay available")
            )
            self.handoff = None
            return
        backup = old.backup_relay_id
        if backup == relay:
            backup = self._pick_backup(target, exclude={relay})
        self.handoff = RelayHandoff(
            relay_id=relay,
            backup_relay_id=backup,
            target=target,
            phase="prepare",
            started_at_s=now_s,
            disconnected_at_s=old.disconnected_at_s,
            target_nodes=list(old.target_nodes),
        )
        decisions.append(
            RelayDecision(relay, "goto", target, "prepare", "replacing failed relay")
        )
        if backup:
            decisions.append(
                RelayDecision(backup, "hold", None, "prepare", "backup continues holding")
            )

    def _handle_healed(
        self, now_s: float, decisions: list[RelayDecision]
    ) -> list[RelayDecision]:
        if self.handoff is not None:
            h = self.handoff
            if h.phase == "prepare":
                relay_pos = self._positions.get(h.relay_id)
                on_station = (
                    relay_pos is not None
                    and relay_pos.distance_to(h.target) <= self.arrival_radius_m
                )
                if on_station:
                    # Connectivity is back and the incoming relay is on station:
                    # commit the handoff and release the backup.
                    h.phase = "commit"
                    h.committed_at_s = now_s
                    self.recovery_times_s.append(now_s - h.disconnected_at_s)
                    decisions.append(
                        RelayDecision(
                            h.relay_id, "hold", h.target, "commit",
                            "connectivity restored, handoff committed",
                        )
                    )
                    if h.backup_relay_id:
                        decisions.append(
                            RelayDecision(
                                h.backup_relay_id, "release", None, "commit",
                                "backup released after verified handoff",
                            )
                        )
                else:
                    decisions.append(
                        RelayDecision(
                            h.relay_id, "release", None, "prepare",
                            "connectivity restored without handoff",
                        )
                    )
                    if h.backup_relay_id:
                        decisions.append(
                            RelayDecision(
                                h.backup_relay_id, "release", None, "prepare",
                                "backup released",
                            )
                        )
                    self.handoff = None
            else:
                if h.committed_at_s is not None and now_s - h.committed_at_s >= self.settle_time_s:
                    self.handoff = None
                else:
                    decisions.append(
                        RelayDecision(h.relay_id, "hold", h.target, "commit", "settling handoff")
                    )
        return decisions

    def _pick_relay(self, target: Vec3, exclude: set[str]) -> Optional[str]:
        candidates = [
            r
            for r in self._available_relays
            if r not in exclude and r in self._positions and r in self._healthy
        ]
        if not candidates:
            return None
        return min(candidates, key=lambda r: self._positions[r].distance_to(target))

    def _pick_backup(self, target: Vec3, exclude: set[str]) -> Optional[str]:
        candidates = [
            r
            for r in self._available_relays
            if r not in exclude and r in self._positions and r in self._healthy
        ]
        if not candidates:
            return None
        return min(candidates, key=lambda r: self._positions[r].distance_to(target))
