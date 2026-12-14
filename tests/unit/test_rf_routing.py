import pytest

from drone_os.core.models import Vec3
from drone_os.mesh.rf_model import (
    RFConfig,
    expected_transmissions,
    margin_db,
    max_range_m,
    path_loss_db,
    success_probability,
)
from drone_os.mesh.routing import BASE_NODE, MeshGraph, MeshNetwork


def rf(**overrides) -> RFConfig:
    base = dict(
        frequency_mhz=915,
        tx_power_dbm=20,
        tx_gain_dbi=2,
        rx_gain_dbi=2,
        rx_sensitivity_dbm=-95,
        path_loss_exponent=3.0,
        shadow_sigma_db=0.0,
        loss_curve_db=2.0,
        max_retries=5,
    )
    base.update(overrides)
    return RFConfig(**base)


def test_path_loss_and_margin_decrease_with_distance():
    cfg = rf()
    assert path_loss_db(100, cfg) < path_loss_db(1000, cfg)
    assert margin_db(100, cfg) > margin_db(1000, cfg)


def test_success_probability_bounds():
    cfg = rf()
    near = success_probability(margin_db(10, cfg), cfg)
    far = success_probability(margin_db(1000, cfg), cfg)
    assert 0.001 <= far < near <= 0.999


def test_max_range_has_zero_margin():
    cfg = rf()
    r = max_range_m(cfg)
    assert r > 0
    assert margin_db(r, cfg) == pytest.approx(0.0, abs=1e-6)


def test_etx_penalises_lossy_links():
    good = expected_transmissions(0.95, 5)
    bad = expected_transmissions(0.4, 5)
    assert 1.0 <= good < bad


def chain_graph() -> MeshGraph:
    nodes = {
        BASE_NODE: Vec3(0, 0, 10),
        "mid": Vec3(120, 0, 30),
        "far": Vec3(240, 0, 30),
    }
    return MeshGraph(nodes, rf(rx_sensitivity_dbm=-75))


def test_routing_uses_multi_hop_when_direct_link_absent():
    graph = chain_graph()
    assert graph.links[(BASE_NODE, "far")].success_prob < graph.links[(BASE_NODE, "mid")].success_prob
    route = graph.shortest_etx_route("far", BASE_NODE)
    assert route.reachable
    assert route.path == ("far", "mid", BASE_NODE)


def test_packet_ttl_and_dedup():
    net = MeshNetwork(rf(rx_sensitivity_dbm=-75), seed=7, ttl=4)
    positions = {
        BASE_NODE: Vec3(0, 0, 10),
        "mid": Vec3(120, 0, 30),
        "far": Vec3(240, 0, 30),
    }
    net.update(positions)
    short = net.new_packet("far", BASE_NODE, 0.0, ttl=1)
    delivery = net.send(short, 0.0)
    assert not delivery.delivered
    assert "TTL" in delivery.reason
    assert net.tracker.ttl_drops == 1

    packet = net.new_packet("far", BASE_NODE, 0.0, ttl=4)
    now = 0.0
    result = net.send(packet, now)
    for _ in range(30):
        if result.delivered:
            break
        now += 1.0
        result = net.flush(now)[0] if net.queued else result
    assert result.delivered
    assert net.tracker.pdr == pytest.approx(0.5)  # one delivered of two unique sends

    duplicate = net.send(packet, now + 1)
    assert not duplicate.delivered
    assert "duplicate" in duplicate.reason
    assert net.tracker.duplicate_deliveries == 1


def test_store_and_forward_recovers_when_route_appears():
    net = MeshNetwork(rf(), seed=1, store_forward_max_age_s=60)
    net.update({BASE_NODE: Vec3(0, 0, 10), "a": Vec3(100, 0, 20)})
    packet = net.new_packet("far", BASE_NODE, 0.0)
    first = net.send(packet, 0.0)
    assert not first.delivered
    assert net.queued == 1
    # The far node appears and the stored packet is forwarded.
    net.update({BASE_NODE: Vec3(0, 0, 10), "far": Vec3(100, 0, 20)})
    deliveries = net.flush(1.0)
    assert any(d.delivered for d in deliveries)
    assert net.tracker.pdr == pytest.approx(1.0)


def test_store_and_forward_age_limit_drops_packet():
    net = MeshNetwork(rf(), seed=1, store_forward_max_age_s=10)
    net.update({BASE_NODE: Vec3(0, 0, 10)})
    packet = net.new_packet("far", BASE_NODE, 0.0)
    net.send(packet, 0.0)
    deliveries = net.flush(100.0)
    assert deliveries and not deliveries[0].delivered
    assert "age" in deliveries[0].reason
    assert net.tracker.no_route_drops == 1
