from drone_os.core.models import Vec3
from drone_os.ui.cli import _format_fleet_row
from tests.support import feed_telemetry, make_fleet


def test_fleet_row_shows_gps_battery_link_and_mission_state():
    fleet = make_fleet(1)
    feed_telemetry(fleet, "uav-1", now_s=1.0, position=Vec3(0, 0, 30), armed=True)
    uav = fleet.uav("uav-1")
    uav.route_to_base = True
    uav.assigned_poi = "poi-1"
    row = _format_fleet_row(uav)
    assert "uav-1" in row
    assert "flying" in row
    assert "arm=Y" in row
    assert "batt=" in row
    assert "gps=OK" in row
    assert "link=UP" in row
    assert "poi=poi-1" in row


def test_fleet_row_shows_degraded_link():
    fleet = make_fleet(1)
    uav = fleet.uav("uav-1")
    uav.route_to_base = False
    uav.link_outage = True
    row = _format_fleet_row(uav)
    assert "gps=--" in row
    assert "link=DOWN" in row

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.ui.cli import _backend_label


def test_backend_label_distinguishes_simulation(tmp_path):
    app = load_app_config("configs/default.yaml")
    ctrl = SwarmController(app, audit_path=tmp_path / "audit.jsonl")
    label = _backend_label(ctrl)
    assert "SIMULATION" in label
    assert "not hardware" in label
