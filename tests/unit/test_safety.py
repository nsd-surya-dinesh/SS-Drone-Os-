import pytest

from drone_os.config import SafetyConfig
from drone_os.core.models import (
    Authorization,
    AuthorizationScope,
    CommandKind,
    FlightCommand,
    FlightMode,
    Vec3,
)
from drone_os.safety.kernel import SafetyKernel
from tests.support import feed_telemetry, make_fleet, operator_auth


def make_command(
    uid="uav-1",
    kind=CommandKind.GOTO,
    target=Vec3(100, 100, 40),
    speed=10.0,
    now=1.0,
    expires_at=None,
    auth=None,
):
    return FlightCommand(
        command_id="cmd-1",
        uav_id=uid,
        kind=kind,
        issued_at_s=now,
        expires_at_s=expires_at if expires_at is not None else now + 3.0,
        authorization=auth if auth is not None else operator_auth(now),
        target=target,
        speed_mps=speed,
    )


def make_kernel(fleet, **kwargs):
    cfg = SafetyConfig(
        geofence_radius_m=fleet.geofence_radius_m,
        max_altitude_m=fleet.max_altitude_m,
        min_separation_m=fleet.min_separation_m,
        telemetry_stale_s=3.0,
        command_ttl_s=3.0,
    )
    return SafetyKernel(cfg, fleet, **kwargs)


def airborne_fleet():
    fleet = make_fleet(2)
    feed_telemetry(fleet, "uav-1", now_s=1.0, position=Vec3(0, 0, 30), armed=True)
    feed_telemetry(fleet, "uav-2", now_s=1.0, position=Vec3(200, 200, 30), armed=True)
    return fleet


def test_valid_command_is_approved():
    kernel = make_kernel(airborne_fleet())
    verdict = kernel.validate_command(make_command(), now_s=1.0)
    assert verdict.approved, verdict.reasons
    assert verdict.checks["geofence"] == "pass"


def test_unauthorized_command_rejected():
    fleet = airborne_fleet()
    kernel = make_kernel(fleet)
    auth = Authorization(scope=AuthorizationScope.NONE)
    verdict = kernel.validate_command(make_command(auth=auth), now_s=1.0)
    assert not verdict.approved
    assert any(r.startswith("authorization") for r in verdict.reasons)


def test_expired_command_rejected():
    kernel = make_kernel(airborne_fleet())
    verdict = kernel.validate_command(make_command(expires_at=0.5), now_s=1.0)
    assert not verdict.approved
    assert any(r.startswith("not_expired") for r in verdict.reasons)


def test_nan_target_rejected():
    kernel = make_kernel(airborne_fleet())
    verdict = kernel.validate_command(
        make_command(target=Vec3(float("nan"), 0, 40)), now_s=1.0
    )
    assert not verdict.approved
    assert any(r.startswith("finite") for r in verdict.reasons)


def test_stale_telemetry_rejected():
    fleet = airborne_fleet()
    kernel = make_kernel(fleet)
    verdict = kernel.validate_command(make_command(), now_s=10.0)
    assert not verdict.approved
    assert any(r.startswith("telemetry_fresh") for r in verdict.reasons)


def test_geofence_violation_rejected():
    kernel = make_kernel(airborne_fleet())
    verdict = kernel.validate_command(
        make_command(target=Vec3(10_000, 0, 40)), now_s=1.0
    )
    assert not verdict.approved
    assert any(r.startswith("geofence") for r in verdict.reasons)


def test_altitude_limit_rejected():
    kernel = make_kernel(airborne_fleet())
    verdict = kernel.validate_command(make_command(target=Vec3(100, 100, 300)), now_s=1.0)
    assert not verdict.approved
    assert any(r.startswith("altitude_limits") for r in verdict.reasons)


def test_velocity_limit_rejected():
    kernel = make_kernel(airborne_fleet())
    verdict = kernel.validate_command(make_command(speed=99.0), now_s=1.0)
    assert not verdict.approved
    assert any(r.startswith("velocity_limit") for r in verdict.reasons)


def test_separation_violation_rejected():
    fleet = airborne_fleet()
    feed_telemetry(fleet, "uav-2", now_s=1.0, position=Vec3(100, 100, 40), armed=True)
    kernel = make_kernel(fleet)
    verdict = kernel.validate_command(make_command(), now_s=1.0)
    assert not verdict.approved
    assert any(r.startswith("separation") for r in verdict.reasons)


def test_battery_reserve_rejected():
    fleet = airborne_fleet()
    feed_telemetry(fleet, "uav-1", now_s=1.0, position=Vec3(0, 0, 30), battery_wh=76.0)
    kernel = make_kernel(fleet)
    verdict = kernel.validate_command(make_command(), now_s=1.0)
    assert not verdict.approved
    assert any(r.startswith("battery_reserve") for r in verdict.reasons)


def test_arming_requires_ground_and_disarmed():
    fleet = make_fleet(1)
    feed_telemetry(
        fleet, "uav-1", now_s=1.0, position=Vec3(15, 0, 0), armed=False, mode=FlightMode.STANDBY
    )
    kernel = make_kernel(fleet)
    cmd = make_command(kind=CommandKind.ARM, target=None, speed=0.0)
    verdict = kernel.validate_command(cmd, now_s=1.0)
    assert verdict.approved, verdict.reasons

    armed_fleet = make_fleet(1)
    feed_telemetry(
        armed_fleet, "uav-1", now_s=1.0, position=Vec3(15, 0, 0), armed=True, mode=FlightMode.STANDBY
    )
    verdict2 = make_kernel(armed_fleet).validate_command(cmd, now_s=1.0)
    assert not verdict2.approved


def test_hardware_is_disarmed_by_default():
    fleet = make_fleet(1)
    feed_telemetry(
        fleet, "uav-1", now_s=1.0, position=Vec3(15, 0, 0), armed=False, mode=FlightMode.STANDBY
    )
    cmd = make_command(kind=CommandKind.ARM, target=None, speed=0.0)
    unconfirmed = make_kernel(fleet, hardware_backend=True, hardware_confirmed=False)
    assert not unconfirmed.validate_command(cmd, now_s=1.0).approved

    confirmed = make_kernel(fleet, hardware_backend=True, hardware_confirmed=True)
    assert confirmed.validate_command(cmd, now_s=1.0).approved


def test_emergency_hold_requires_authorization():
    fleet = airborne_fleet()
    kernel = make_kernel(fleet)
    approved = kernel.emergency_hold(1.0, operator_auth(1.0))
    assert approved and all(v.approved for v in approved)
    rejected = kernel.emergency_hold(1.0, Authorization(scope=AuthorizationScope.NONE))
    assert rejected and not any(v.approved for v in rejected)


def test_rtl_all_targets_active_uavs():
    fleet = airborne_fleet()
    kernel = make_kernel(fleet)
    verdicts = kernel.request_rtl_all(1.0, operator_auth(1.0))
    assert len(verdicts) == 2
    assert all(v.approved for v in verdicts)


def test_monitor_emits_breach_once():
    fleet = airborne_fleet()
    fleet.uav("uav-1").position = Vec3(5000, 0, 30)
    kernel = make_kernel(fleet)
    alerts = kernel.monitor(1.0)
    assert any(a.kind == "geofence_breach" for a in alerts)
    assert kernel.monitor(1.0) == []
