"""Timeline probe for a bounded SITL flight (diagnostics, no assertions)."""

from __future__ import annotations

import asyncio
import json
from pathlib import Path

from drone_os.config import load_app_config
from drone_os.controller import SwarmController

EVIDENCE = Path("docs/evidence/ardupilot_sitl")


async def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    app = load_app_config("configs/default.yaml", "scenarios/sitl_flight.yaml")
    ctrl = SwarmController(app, audit_path=EVIDENCE / "flight_audit.jsonl")
    timeline: list[dict] = []
    await ctrl.start()
    try:
        for t in range(1, 141):
            await ctrl.tick(float(t), 1.0)
            await asyncio.sleep(1.0)
            if t == 60:
                accepted = await ctrl.arm_all("flight-probe")
                timeline.append({"t": t, "event": "operator_arm", "accepted": accepted})
            if t % 5 == 0:
                uav = ctrl.fleet.uav("sitl-01")
                info = ctrl.hal.vehicle_info()["sitl-01"]
                timeline.append(
                    {
                        "t": t,
                        "armed": uav.armed,
                        "mode": uav.mode.value,
                        "z": round(uav.position.z, 2),
                        "vehicle_mode": info["mode"],
                        "landed_state": info["landed_state"],
                        "acks": info["command_acks"],
                        "texts": info["recent_status_texts"][-3:],
                    }
                )
    finally:
        await ctrl.shutdown()
    (EVIDENCE / "flight_timeline.json").write_text(
        json.dumps(timeline, indent=2), encoding="utf-8"
    )
    print(json.dumps(timeline, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))
