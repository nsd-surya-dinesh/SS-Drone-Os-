import asyncio

import pytest

from drone_os.core.models import CommandKind, FlightCommand, FlightMode, PoseSetpoint, Vec3
from drone_os.hal.simulation import SimulationHAL
from tests.support import make_spec, operator_auth


def run(coro):
    return asyncio.run(coro)


def make_hal(failsafe_timeout_s=30.0, **spec_overrides) -> SimulationHAL:
    spec = make_spec(
        "uav-1",
        capacity_wh=spec_overrides.pop("capacity_wh", 50.0),
        hover_power_w=300.0,
        cruise_power_w=400.0,
        charge_power_w=100.0,
        **spec_overrides,
    )
    hal = SimulationHAL(
        [spec],
        {"uav-1": Vec3()},
        seed=1,
        failsafe_timeout_s=failsafe_timeout_s,
    )
    run(hal.connect())
    return hal


def arm(hal: SimulationHAL, now: float = 0.0):
    cmd = FlightCommand(
        "arm-1", "uav-1", CommandKind.ARM, now, now + 5, operator_auth(now), speed_mps=0.0
    )
    return run(hal.send_command(cmd))


def setpoint(hal: SimulationHAL, pos: Vec3, now: float = 0.0, ttl: float = 5.0):
    sp = PoseSetpoint("uav-1", pos, 10.0, now, now + ttl, operator_auth(now))
    return run(hal.send_setpoint(sp))


def advance(hal: SimulationHAL, seconds: int, start: float = 0.0):
    now = start
    for _ in range(seconds):
        now += 1.0
        run(hal.advance(1.0, now))
    return now


def test_setpoint_requires_arming():
    hal = make_hal()
    ack = setpoint(hal, Vec3(10, 0, 10))
    assert not ack.accepted
    assert "disarmed" in ack.reason
    assert arm(hal).accepted
    assert setpoint(hal, Vec3(10, 0, 10)).accepted


def test_expired_setpoint_rejected():
    hal = make_hal()
    arm(hal)
    ack = setpoint(hal, Vec3(10, 0, 10), now=0.0, ttl=1.0)
    run(hal.advance(1.0, 5.0))
    late = run(
        hal.send_setpoint(
            PoseSetpoint("uav-1", Vec3(20, 0, 10), 10.0, 0.0, 2.0, operator_auth(0.0))
        )
    )
    assert ack.accepted
    assert not late.accepted
    assert "expired" in late.reason


def test_flight_moves_and_drains_battery():
    hal = make_hal()
    arm(hal)
    setpoint(hal, Vec3(60, 0, 30))
    advance(hal, 10)
    frames = run(hal.collect_telemetry())
    frame = frames[0]
    assert frame.position.z > 0
    assert frame.position.x > 0
    assert frame.battery_remaining_wh < 50.0
    assert frame.mode in (FlightMode.TAKEOFF, FlightMode.FLYING, FlightMode.HOLD)


def test_link_outage_stops_telemetry_and_heartbeat():
    hal = make_hal()
    arm(hal)
    setpoint(hal, Vec3(10, 0, 10))
    advance(hal, 2)
    hal.set_link_outage("uav-1", True)
    advance(hal, 3, start=2)
    assert run(hal.collect_telemetry()) == []
    heartbeats = run(hal.heartbeats())
    assert heartbeats["uav-1"] == pytest.approx(2.0)


def test_onboard_failsafe_rtl_without_commands():
    hal = make_hal(failsafe_timeout_s=5.0)
    arm(hal)
    setpoint(hal, Vec3(60, 0, 30))
    advance(hal, 7)
    frames = run(hal.collect_telemetry())
    assert frames[0].mode in (FlightMode.RTL, FlightMode.LANDING)
    assert hal.failsafe_event_count() >= 1


def test_landing_near_home_charges_battery():
    hal = make_hal(failsafe_timeout_s=120.0, capacity_wh=5.0)
    arm(hal)
    setpoint(hal, Vec3(2, 0, 10))
    now = advance(hal, 10)
    cmd = FlightCommand(
        "land-1", "uav-1", CommandKind.LAND, now, now + 5, operator_auth(now)
    )
    assert run(hal.send_command(cmd)).accepted
    now = advance(hal, 30, start=now)
    frame = run(hal.collect_telemetry())[0]
    assert frame.mode == FlightMode.CHARGING
    before = frame.battery_remaining_wh
    advance(hal, 10, start=now)
    after = run(hal.collect_telemetry())[0].battery_remaining_wh
    assert after > before


def test_simulation_is_deterministic():
    def trace():
        hal = make_hal()
        arm(hal)
        setpoint(hal, Vec3(40, 20, 25))
        advance(hal, 5)
        return run(hal.collect_telemetry())[0]

    a = trace()
    b = trace()
    assert a.position == b.position
    assert a.battery_remaining_wh == b.battery_remaining_wh
