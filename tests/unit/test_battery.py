import pytest

from drone_os.core.models import BatteryModel, BatteryState, Vec3


def make_model() -> BatteryModel:
    return BatteryModel(
        capacity_wh=300,
        hover_power_w=350,
        cruise_power_w=480,
        reserve_fraction=0.25,
        cruise_speed_mps=12,
    )


def test_power_increases_with_speed():
    bm = make_model()
    assert bm.power_w(0) == pytest.approx(350)
    assert bm.power_w(12) == pytest.approx(480)
    assert bm.power_w(18) > bm.power_w(12)
    assert bm.power_w(5, climb_mps=3) > bm.power_w(5)


def test_energy_for_distance_monotonic():
    bm = make_model()
    assert bm.energy_for_distance_wh(0, 12) == 0
    e1 = bm.energy_for_distance_wh(500, 12)
    e2 = bm.energy_for_distance_wh(1000, 12)
    assert 0 < e1 < e2
    assert e2 == pytest.approx(2 * e1, rel=1e-6)


def test_return_energy_grows_with_distance():
    bm = make_model()
    home = Vec3()
    near = bm.estimate_return_wh(Vec3(100, 0, 30), home)
    far = bm.estimate_return_wh(Vec3(1000, 0, 30), home)
    assert far > near > 0


def test_battery_state_bounds():
    battery = BatteryState(capacity_wh=100, remaining_wh=50)
    assert battery.pct == pytest.approx(50)
    battery.drain(20)
    assert battery.remaining_wh == pytest.approx(30)
    battery.drain(1000)
    assert battery.remaining_wh == 0
    battery.charge(1000)
    assert battery.remaining_wh == pytest.approx(100)
    assert battery.charge(10) == 0
    assert battery.voltage_v > 0
