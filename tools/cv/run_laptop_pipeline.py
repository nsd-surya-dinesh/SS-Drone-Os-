"""Laptop CV pipeline validation with recorded/synthetic video and SS Drone OS.

Runs the real CV engine against a deterministic video, associates telemetry from
the live FleetState, routes events through the CVEventBridge (SafetyKernel +
MissionController) and records evidence. No camera hardware is required.
"""

from __future__ import annotations

import asyncio
import json
import os
import time
from pathlib import Path

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.core.models import TelemetryFrame
from drone_os.cv.config import load_cv_config
from drone_os.cv.event_manager.manager import EventManager
from drone_os.cv.inference.runner import CVRunner
from drone_os.cv.mission_bridge import CVEventBridge, CVEventPolicy
from drone_os.observability.audit_log import AuditLog

EVIDENCE = Path(os.environ.get("SS_EVIDENCE_DIR", "docs/evidence/phase3/computer_vision"))


def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    audit_path = EVIDENCE / "cv_audit.jsonl"
    if audit_path.exists():
        audit_path.unlink()

    app = load_app_config("configs/default.yaml", "scenarios/disaster_response.yaml")
    ctrl = SwarmController(app, audit_path=audit_path)

    async def prepare() -> None:
        await ctrl.start()
        for t in range(1, 6):
            await ctrl.tick(float(t), 1.0)

    asyncio.run(prepare())

    def provider(vehicle_id: str):
        uav = ctrl.fleet.uavs.get(vehicle_id)
        if uav is None or uav.last_telemetry_s < 0:
            return None
        return TelemetryFrame(
            uav_id=vehicle_id,
            timestamp_s=uav.last_telemetry_s,
            position=uav.position,
            velocity=uav.velocity,
            heading_deg=uav.heading_deg,
            battery_remaining_wh=uav.battery.remaining_wh,
            battery_pct=uav.battery.pct,
            voltage_v=uav.battery.voltage_v,
            mode=uav.mode,
            armed=uav.armed,
            gps_valid=True,
            satellites=12,
            source="simulation",
        )

    cfg = load_cv_config("configs/cv_default.yaml")
    if os.environ.get("SS_CV_RECORDED"):
        cfg.camera.source = "video_file"
        cfg.camera.source_type = "RECORDED_VIDEO"
        cfg.camera.path = "runs/cv/synthetic_test.mp4"
    cfg.camera.vehicle_id = "scout-01"  # a vehicle that exists in FleetState
    clock = lambda: float(ctrl.time_s)
    manager = EventManager(cfg.events, ctrl.origin, provider, ctrl.audit, clock=clock)
    runner = CVRunner(cfg, manager, clock=clock)
    runner.start()

    started = time.perf_counter()
    events = []
    processed_frames = 0
    for result in runner.process(max_frames=40):
        processed_frames += 1
        events.extend(result.events)
    wall = time.perf_counter() - started
    health = runner.health()
    runner.stop()

    from drone_os.cv.models import ReviewStatus

    bridge = CVEventBridge(ctrl)  # default policy: operator review required
    reviewed = [
        manager.review(e.event_id, ReviewStatus.CONFIRMED, "automated pipeline validation")
        for e in events
    ]
    events = [e for e in reviewed if e is not None]
    decisions = [bridge.process(event, ctrl.time_s).__dict__ for event in events]

    report = {
        "kind": "laptop CV pipeline; source type is explicitly marked",
        "source_type": str(cfg.camera.source_type),
        "model_version": cfg.detector.model_version,
        "model_validation": "MODEL_NOT_VALIDATED (synthetic colour targets only)",
        "processed_frames": processed_frames,
        "events": [e.model_dump(mode="json") for e in events],
        "mission_decisions": decisions,
        "health": health.model_dump(),
        "wall_time_s": round(wall, 3),
    }

    asyncio.run(ctrl.shutdown())
    log = AuditLog(audit_path)
    audit_ok, audit_errors = log.verify()
    report["audit"] = {"records": log.count, "ok": audit_ok, "errors": audit_errors}
    log.close()

    report["result"] = (
        "PASS"
        if processed_frames > 0 and events and audit_ok
        else "FAIL"
    )
    (EVIDENCE / "laptop_pipeline.json").write_text(
        json.dumps(report, indent=2, default=str), encoding="utf-8"
    )
    print(
        json.dumps(
            {
                k: report[k]
                for k in ("result", "source_type", "processed_frames", "health", "audit")
            },
            indent=2,
            default=str,
        )
    )
    print(f"events emitted: {len(events)}; mission decisions: {len(decisions)}")
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

