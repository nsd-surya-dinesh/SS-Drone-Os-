"""Verification harness for CV Event -> SafetyKernel -> MissionController.

The ACCEPT case reuses the genuine event emitted by the recorded-video pipeline
in test3_recorded_video/laptop_pipeline.json (including its telemetry-derived
location and CONFIRMED review). Rejection cases are in-memory test variants of
that event with one field changed; they are not reported as real detections.
"""

from __future__ import annotations

import asyncio
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path.cwd()))

from unittest.mock import AsyncMock

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.cv.mission_bridge import CVEventBridge, CVEventPolicy
from drone_os.cv.models import ReviewStatus, SourceType, VisualEvent

BASE = Path("docs/evidence/phase3_laptop_cv_verification_20261213/test4_integration")


def load_real_event() -> VisualEvent:
    report = json.loads(
        Path(
            "docs/evidence/phase3_laptop_cv_verification_20261213/"
            "test3_recorded_video/laptop_pipeline.json"
        ).read_text(encoding="utf-8")
    )
    return VisualEvent.model_validate(report["events"][0])


async def main_async() -> dict:
    app = load_app_config("configs/default.yaml", "scenarios/disaster_response.yaml")
    ctrl = SwarmController(app, audit_path=BASE / "bridge_audit.jsonl")
    await ctrl.start()
    for t in range(1, 6):
        await ctrl.tick(float(t), 1.0)
    ctrl.hal.send_command = AsyncMock()
    ctrl.hal.send_setpoint = AsyncMock()

    real = load_real_event()
    bridge = CVEventBridge(ctrl)
    cases = {
        "unreviewed_pending_rejected": real.model_copy(
            update={"operator_review_status": ReviewStatus.PENDING}
        ),
        "simulated_rejected_by_policy": real.model_copy(
            update={"source_type": SourceType.SIMULATED}
        ),
        "reviewed_recorded_accepted": real,
        "stale_event_rejected": real.model_copy(update={"capture_timestamp": 0.0}),
        "low_confidence_rejected": real.model_copy(update={"confidence": 0.4}),
        "no_location_rejected": real.model_copy(update={"location": None}),
        "nan_confidence_rejected": real.model_copy(update={"confidence": float("nan")}),
    }
    results = {}
    for name, event in cases.items():
        verdict = ctrl.safety.validate_visual_event(event, now_s=5.0)
        decision = bridge.process(event, now_s=5.0)
        results[name] = {
            "safety_approved": verdict.approved,
            "safety_checks": verdict.checks,
            "safety_reasons": verdict.reasons,
            "bridge_action": decision.action,
            "bridge_reason": decision.reason,
            "poi_id": decision.poi_id,
        }

    out = {
        "real_event_id": real.event_id,
        "real_event_source_type": real.source_type.value,
        "real_event_review": real.operator_review_status.value,
        "real_event_confidence": real.confidence,
        "real_event_location": real.location.model_dump() if real.location else None,
        "policy": CVEventPolicy().model_dump(mode="json"),
        "mission_status": ctrl.mission.status.value,
        "pois_after": sorted(ctrl.fleet.pois.keys()),
        "hal_send_command_awaited": ctrl.hal.send_command.await_count,
        "hal_send_setpoint_awaited": ctrl.hal.send_setpoint.await_count,
        "results": results,
    }
    await ctrl.shutdown()
    return out


def main() -> int:
    out = asyncio.run(main_async())
    BASE.mkdir(parents=True, exist_ok=True)
    (BASE / "mission_bridge_verification.json").write_text(
        json.dumps(out, indent=2, default=str), encoding="utf-8"
    )
    print(json.dumps(out, indent=2, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
