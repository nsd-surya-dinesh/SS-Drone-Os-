"""Mesh graph, ETX routing and packet delivery tracking.

Routing is ETX-based (expected transmissions per hop, summed over a path).
Packets carry a TTL, are deduplicated by packet id, and undeliverable packets
are held in a store-and-forward queue bounded by age.
"""

from __future__ import annotations

import math
import random
import zlib
from dataclasses import dataclass, field
from typing import Any, Optional

from ..core.models import Vec3
from .rf_model import RFConfig, expected_transmissions, margin_db, success_probability

BASE_NODE = "base"


@dataclass(frozen=True)
class Link:
    a: str
    b: str
    distance_m: float
    margin_db: float
    success_prob: float
    etx: float


@dataclass(frozen=True)
class Route:
    src: str
    dst: str
    path: tuple[str, ...] = ()
    etx: float = math.inf
    bottleneck_p: float = 0.0

    @property
    def reachable(self) -> bool:
        return len(self.path) >= 2

    @property
    def hops(self) -> int:
        return max(0, len(self.path) - 1)


@dataclass
class Packet:
    packet_id: str
    src: str
    dst: str
    created_at_s: float
    kind: str = "data"
    ttl: int = 8
    payload: dict[str, Any] = field(default_factory=dict)
    attempts: int = 0


@dataclass
class Delivery:
    packet_id: str
    delivered: bool
    at_s: float
    path: tuple[str, ...] = ()
    hops: int = 0
    latency_s: Optional[float] = None
    reason: str = ""


class PacketTracker:
    """Measures packet delivery ratio and end-to-end latency from real events."""

    def __init__(self) -> None:
        self.sent: dict[str, Packet] = {}
        self.deliveries: dict[str, Delivery] = {}
        self.duplicate_deliveries = 0
        self.ttl_drops = 0
        self.no_route_drops = 0

    def register_send(self, packet: Packet) -> None:
        self.sent.setdefault(packet.packet_id, packet)

    def record_delivery(self, delivery: Delivery) -> None:
        if delivery.packet_id in self.deliveries:
            self.duplicate_deliveries += 1
            return
        self.deliveries[delivery.packet_id] = delivery

    def record_ttl_drop(self) -> None:
        self.ttl_drops += 1

    def record_no_route_drop(self) -> None:
        self.no_route_drops += 1

    @property
    def pdr(self) -> Optional[float]:
        if not self.sent:
            return None
        return len(self.deliveries) / len(self.sent)

    def latency_stats(self) -> dict[str, float]:
        samples = sorted(
            d.latency_s for d in self.deliveries.values() if d.latency_s is not None
        )
        if not samples:
            return {"count": 0}
        n = len(samples)
        return {
            "count": float(n),
            "mean_s": sum(samples) / n,
            "p95_s": samples[min(n - 1, int(round(0.95 * (n - 1))))],
            "max_s": samples[-1],
        }

    def summary(self) -> dict[str, Any]:
        return {
            "unique_sent": len(self.sent),
            "delivered": len(self.deliveries),
            "pdr": self.pdr,
            "duplicate_deliveries": self.duplicate_deliveries,
            "ttl_drops": self.ttl_drops,
            "no_route_drops": self.no_route_drops,
            "latency": self.latency_stats(),
        }


def _pair_shadow_db(a: str, b: str, cfg: RFConfig, seed: int) -> float:
    """Deterministic pseudo-shadowing per node pair (reproducible across runs)."""
    key = "\x00".join(sorted((a, b))).encode()
    rng = random.Random((seed * 2_654_435_761) ^ zlib.crc32(key))
    return rng.gauss(0.0, cfg.shadow_sigma_db)


class MeshGraph:
    def __init__(self, nodes: dict[str, Vec3], cfg: RFConfig, seed: int = 42) -> None:
        self.nodes = dict(nodes)
        self.cfg = cfg
        self.seed = seed
        self.links: dict[tuple[str, str], Link] = {}
        self._build()

    def _build(self) -> None:
        ids = sorted(self.nodes)
        for i, a in enumerate(ids):
            for b in ids[i + 1:]:
                dist = self.nodes[a].distance_to(self.nodes[b])
                shadow = _pair_shadow_db(a, b, self.cfg, self.seed)
                margin = margin_db(dist, self.cfg, extra_loss_db=shadow)
                p = success_probability(margin, self.cfg)
                etx = expected_transmissions(p, self.cfg.max_retries)
                link = Link(a, b, dist, margin, p, etx)
                self.links[(a, b)] = link
                self.links[(b, a)] = link

    def neighbors(self, node: str) -> list[Link]:
        return [link for (a, _b), link in self.links.items() if a == node]

    def shortest_etx_route(self, src: str, dst: str) -> Route:
        if src not in self.nodes or dst not in self.nodes:
            return Route(src, dst)
        dist: dict[str, float] = {src: 0.0}
        prev: dict[str, str] = {}
        visited: set[str] = set()
        frontier = {src}
        while frontier:
            node = min(frontier, key=lambda n: dist.get(n, math.inf))
            frontier.discard(node)
            if node in visited:
                continue
            visited.add(node)
            if node == dst:
                break
            for link in self.neighbors(node):
                other = link.b if link.a == node else link.a
                if other in visited:
                    continue
                nd = dist[node] + link.etx
                if nd < dist.get(other, math.inf):
                    dist[other] = nd
                    prev[other] = node
                    frontier.add(other)
        if dst not in dist:
            return Route(src, dst)
        path = [dst]
        while path[-1] != src:
            path.append(prev[path[-1]])
        path.reverse()
        bottleneck = 1.0
        for a, b in zip(path, path[1:]):
            bottleneck = min(bottleneck, self.links[(a, b)].success_prob)
        return Route(src, dst, tuple(path), dist[dst], bottleneck)


class MeshNetwork:
    """ETX-routed mesh with TTL, dedup and store-and-forward."""

    def __init__(
        self,
        cfg: RFConfig,
        seed: int = 42,
        ttl: int = 8,
        store_forward_max_age_s: float = 60.0,
        hop_delay_s: float = 0.02,
        base_id: str = BASE_NODE,
    ) -> None:
        self.cfg = cfg
        self.seed = seed
        self.default_ttl = ttl
        self.store_forward_max_age_s = store_forward_max_age_s
        self.hop_delay_s = hop_delay_s
        self.base_id = base_id
        self.tracker = PacketTracker()
        self.positions: dict[str, Vec3] = {}
        self.healthy: set[str] = set()
        self._graph: Optional[MeshGraph] = None
        self._routes: dict[tuple[str, str], Route] = {}
        self._queue: dict[str, Packet] = {}
        self._delivered_ids: set[str] = set()
        self._seq = 0
        self._last_now = 0.0

    # -- topology ---------------------------------------------------------

    def update(
        self, positions: dict[str, Vec3], healthy: Optional[set[str]] = None
    ) -> None:
        self.positions = dict(positions)
        self.healthy = set(positions) if healthy is None else set(healthy)
        self._graph = None
        self._routes.clear()

    def _ensure_graph(self) -> MeshGraph:
        if self._graph is None:
            nodes = {
                uid: pos for uid, pos in self.positions.items() if uid in self.healthy
            }
            self._graph = MeshGraph(nodes, self.cfg, self.seed)
        return self._graph

    def route(self, src: str, dst: str) -> Route:
        key = (src, dst)
        if key not in self._routes:
            self._routes[key] = self._ensure_graph().shortest_etx_route(src, dst)
        return self._routes[key]

    def connected(self, node: str) -> bool:
        return self.route(node, self.base_id).reachable

    # -- packets ----------------------------------------------------------

    def new_packet(
        self,
        src: str,
        dst: str,
        now_s: float,
        kind: str = "data",
        ttl: Optional[int] = None,
        payload: Optional[dict[str, Any]] = None,
    ) -> Packet:
        self._seq += 1
        return Packet(
            packet_id=f"{kind}-{src}-{self._seq:06d}",
            src=src,
            dst=dst,
            created_at_s=now_s,
            kind=kind,
            ttl=self.default_ttl if ttl is None else ttl,
            payload=payload or {},
        )

    def _rng(self, packet_id: str, attempt: int) -> random.Random:
        seed = (
            (self.seed * 1_000_003)
            ^ zlib.crc32(packet_id.encode())
            ^ (attempt * 2_654_435_761)
        )
        return random.Random(seed & 0xFFFFFFFFFFFF)

    def send(self, packet: Packet, now_s: float) -> Delivery:
        """Attempt end-to-end delivery, queueing on failure when appropriate."""
        self._last_now = now_s
        if packet.packet_id in self._delivered_ids:
            self.tracker.record_delivery(
                Delivery(packet.packet_id, False, now_s, reason="duplicate")
            )
            return Delivery(
                packet.packet_id, False, now_s, reason="duplicate (already delivered)"
            )
        self.tracker.register_send(packet)
        return self._attempt(packet, now_s)

    def _attempt(self, packet: Packet, now_s: float) -> Delivery:
        route = self.route(packet.src, packet.dst)
        if not route.reachable:
            if now_s - packet.created_at_s <= self.store_forward_max_age_s:
                self._queue[packet.packet_id] = packet
                return Delivery(
                    packet.packet_id, False, now_s,
                    reason="no route; stored for forwarding",
                )
            self.tracker.record_no_route_drop()
            return Delivery(packet.packet_id, False, now_s, reason="no route; dropped")
        if route.hops > packet.ttl:
            self._queue.pop(packet.packet_id, None)
            self.tracker.record_ttl_drop()
            return Delivery(
                packet.packet_id, False, now_s, route.path, route.hops,
                reason="TTL too small for route",
            )

        packet.attempts += 1
        rng = self._rng(packet.packet_id, packet.attempts)
        travelled: list[str] = [route.path[0]]
        for a, b in zip(route.path, route.path[1:]):
            link = self._ensure_graph().links[(a, b)]
            if rng.random() > link.success_prob:
                packet.ttl -= 1
                if packet.ttl <= 0:
                    self.tracker.record_ttl_drop()
                    self._queue.pop(packet.packet_id, None)
                    return Delivery(
                        packet.packet_id, False, now_s, tuple(travelled),
                        len(travelled) - 1, reason="TTL expired",
                    )
                self._queue[packet.packet_id] = packet
                return Delivery(
                    packet.packet_id, False, now_s, tuple(travelled),
                    len(travelled) - 1, reason=f"link loss {a}->{b}",
                )
            travelled.append(b)

        latency = now_s - packet.created_at_s + route.hops * self.hop_delay_s
        delivery = Delivery(
            packet.packet_id, True, now_s, tuple(travelled), route.hops, latency
        )
        self.tracker.record_delivery(delivery)
        self._delivered_ids.add(packet.packet_id)
        self._queue.pop(packet.packet_id, None)
        return delivery

    def flush(self, now_s: float) -> list[Delivery]:
        """Retry queued packets; drop those older than the store-and-forward bound."""
        self._last_now = now_s
        results: list[Delivery] = []
        for packet_id in sorted(self._queue):
            packet = self._queue[packet_id]
            if now_s - packet.created_at_s > self.store_forward_max_age_s:
                del self._queue[packet_id]
                self.tracker.record_no_route_drop()
                results.append(
                    Delivery(packet_id, False, now_s, reason="store-and-forward age exceeded")
                )
                continue
            results.append(self._attempt(packet, now_s))
        return results

    @property
    def queued(self) -> int:
        return len(self._queue)

    @property
    def queued_ids(self) -> set[str]:
        return set(self._queue)

    def summary(self) -> dict[str, Any]:
        return {
            "nodes": len(self.positions),
            "healthy_nodes": len(self.healthy),
            "queued_packets": self.queued,
            **self.tracker.summary(),
        }
