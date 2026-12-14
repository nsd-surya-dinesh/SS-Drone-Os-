"""Check whether a 10 Hz controller drain keeps up with PX4 MAVLink."""

from __future__ import annotations

import asyncio
import json

from drone_os.config import load_app_config
from drone_os.controller import SwarmController

UID = "px4-01"


async def main() -> int:
    app = load_app_config("configs/default.yaml", "scenarios/px4_single.yaml")
    ctrl = SwarmController(app, audit_path="docs/evidence/px4_sitl/rate_test_audit.jsonl")
    await ctrl.start()
    frames_seen = 0
    try:
        for i in range(1, 151):
            await ctrl.tick(i * 0.1, 0.1)
            await asyncio.sleep(0.1)
            frames_seen += int(bool(ctrl.fleet.uav(UID).last_telemetry_s >= 0))
        info = ctrl.hal.vehicle_info()[UID]
        report = {
            "dt_s": 0.1,
            "heartbeat_count": info["message_counts"].get("HEARTBEAT", 0),
            "reconnects": info["reconnects"],
            "mode": info["mode"],
            "armed": info["armed"],
            "gps_valid": info["gps_valid"],
            "satellites": info["satellites"],
            "battery_pct": info["battery_pct"],
            "position_enu": ctrl.fleet.uav(UID).position.to_dict(),
            "last_telemetry_s": ctrl.fleet.uav(UID).last_telemetry_s,
            "total_messages": sum(info["message_counts"].values()),
        }
    finally:
        await ctrl.shutdown()
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))
