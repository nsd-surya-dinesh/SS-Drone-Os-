import asyncio
import textwrap

import yaml

from drone_os.config import load_app_config
from drone_os.controller import SwarmController

RELAY_SCENARIO = {
    "mesh": {
        "rx_sensitivity_dbm": -95,
        "path_loss_exponent": 3.0,
        "shadow_sigma_db": 0.0,
        "loss_curve_db": 2.0,
    },
    "fleet": {
        "uavs": [
            {
                "id": "scout-1",
                "role": "scout",
                "cruise_speed_mps": 12,
                "capacity_wh": 320,
                "reserve_fraction": 0.2,
            },
            {
                "id": "relay-1",
                "role": "relay",
                "cruise_speed_mps": 10,
                "capacity_wh": 380,
                "reserve_fraction": 0.2,
            },
        ]
    },
    "mission": {
        "id": "relay-drill",
        "name": "Relay drill",
        "origin": {"lat": 37.7749, "lon": -122.4194, "alt_msl": 15.0},
        "base": {"lat": 37.7749, "lon": -122.4194, "alt_msl": 15.0},
        "geofence_radius_m": 3000,
        "max_altitude_m": 120,
        "min_separation_m": 12,
        "battery_reserve_fraction": 0.2,
        "duration_s": 700,
        "autonomous_arming": True,
        "pois": [
            {
                "id": "far-poi",
                "name": "Distant sensor",
                "location": {"lat": 37.7749, "lon": -122.3914, "alt_msl": 15.0},
                "priority": 5,
                "radius_m": 20,
            }
        ],
    },
}


def test_relay_handoff_occurs_when_scout_leaves_range(tmp_path):
    scenario = tmp_path / "relay_drill.yaml"
    scenario.write_text(yaml.safe_dump(RELAY_SCENARIO), encoding="utf-8")
    app = load_app_config("configs/default.yaml", scenario)
    assert app.mission is not None
    controller = SwarmController(app, audit_path=tmp_path / "audit.jsonl")

    async def flow():
        await controller.start()
        for t in range(1, 420):
            await controller.tick(float(t), 1.0)
        await controller.shutdown()

    asyncio.run(flow())
    assert controller.relays.recovery_times_s, "relay handoff should have recovered connectivity"
    assert controller.fleet.initial_battery_wh["relay-1"] - controller.fleet.uav("relay-1").battery.remaining_wh > 0
