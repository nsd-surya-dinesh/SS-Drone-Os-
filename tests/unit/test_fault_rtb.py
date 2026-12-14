from drone_os.config import SafetyConfig
from drone_os.core.fleet_state import FleetState
from drone_os.core.models import FaultKind, FlightMode, UAVRole, Vec3
from drone_os.swarm.fault_rtb import FaultAndRTBManager
from tests.support import ORIGIN, feed_telemetry, make_fleet, make_spec


def airborne_fleet():
    fleet = make_fleet(1)
    feed_telemetry(fleet, "uav-1", now_s=1.0, position=Vec3(0, 0, 30), armed=True)
    return fleet


def test_comm_lost_detected_from_heartbeat_age():
    fleet = airborne_fleet()
    fleet.uav("uav-1").route_to_base = False
    mgr = FaultAndRTBManager(SafetyConfig(), heartbeat_timeout_s=5.0)
    events = mgr.monitor(fleet, {"uav-1": 0.0}, now_s=10.0)
    assert [e.kind for e in events] == [FaultKind.COMM_LOST]
    # Condition is unchanged: no duplicate event.
    assert mgr.monitor(fleet, {"uav-1": 0.0}, now_s=11.0) == []


def test_low_and_critical_battery_events_and_actions():
    fleet = airborne_fleet()
    mgr = FaultAndRTBManager(SafetyConfig(), heartbeat_timeout_s=5.0)
    fleet.uav("uav-1").battery.remaining_wh = 70.0  # reserve is 75 Wh
    events = mgr.monitor(fleet, {"uav-1": 10.0}, now_s=10.0)
    assert any(e.kind == FaultKind.LOW_BATTERY for e in events)
    actions = mgr.actions(events, fleet, 10.0)
    assert actions and actions[0].kind == "rtl"

    fleet.uav("uav-1").battery.remaining_wh = 5.0
    events = mgr.monitor(fleet, {"uav-1": 11.0}, now_s=11.0)
    assert any(e.kind == FaultKind.CRITICAL_BATTERY for e in events)
    actions = mgr.actions(events, fleet, 11.0)
    assert actions and actions[0].kind in ("land", "rtl")


def test_relay_failure_emits_relay_lost():
    fleet = FleetState(origin=ORIGIN, base_enu=Vec3())
    fleet.add_uav(make_spec("relay-1", role=UAVRole.RELAY), Vec3())
    feed_telemetry(fleet, "relay-1", now_s=1.0, position=Vec3(0, 0, 50), armed=True)
    mgr = FaultAndRTBManager(SafetyConfig(), heartbeat_timeout_s=5.0)
    events = mgr.monitor(fleet, {"relay-1": 0.0}, now_s=20.0)
    kinds = {e.kind for e in events}
    assert FaultKind.RELAY_LOST in kinds


def test_ground_charging_transition_is_recorded():
    fleet = airborne_fleet()
    mgr = FaultAndRTBManager(SafetyConfig())
    fleet.uav("uav-1").mode = FlightMode.LANDING
    mgr.update_ground_state(fleet, 5.0)
    fleet.uav("uav-1").mode = FlightMode.CHARGING
    transitions = mgr.update_ground_state(fleet, 6.0)
    assert transitions and transitions[0].to_mode == FlightMode.CHARGING
