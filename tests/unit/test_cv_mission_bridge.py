import asyncio
from unittest.mock import AsyncMock

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.core.models import GeoPoint
from drone_os.cv.mission_bridge import CVEventBridge, CVEventPolicy
from drone_os.cv.models import EventType, GeoLocation, ReviewStatus, SourceType, VisualEvent


ORIGIN = GeoPoint(lat=37.7749, lon=-122.4194, alt_msl=15.0)


def make_event(**overrides):
    base = dict(
        event_id="cv-e1", vehicle_id="scout-01", camera_id="pi-cam-0",
        event_type=EventType.VISIBLE_FIRE_INDICATED, class_name="visible_fire",
        confidence=0.92, capture_timestamp=5.0, processing_timestamp=5.1,
        frame_reference=3, source_type=SourceType.RECORDED_VIDEO,
        location=GeoLocation(lat=37.775, lon=-122.418),
        model_version="test-v0",
        operator_review_status=ReviewStatus.CONFIRMED,
    )
    base.update(overrides)
    return VisualEvent(**base)


def test_cv_event_safety_and_mission_bridge(tmp_path):
    async def flow():
        app = load_app_config("configs/default.yaml", "scenarios/disaster_response.yaml")
        ctrl = SwarmController(app, audit_path=tmp_path / "audit.jsonl")
        await ctrl.start()
        for t in range(1, 6):
            await ctrl.tick(float(t), 1.0)
        ctrl.hal.send_command = AsyncMock()
        ctrl.hal.send_setpoint = AsyncMock()

        bridge = CVEventBridge(ctrl)

        low = bridge.process(make_event(confidence=0.4), now_s=5.0)
        assert low.action == "rejected" and "confidence" in low.reason

        simulated = bridge.process(make_event(source_type=SourceType.SIMULATED), now_s=5.0)
        assert simulated.action == "rejected" and "simulated" in simulated.reason

        pending = bridge.process(make_event(operator_review_status=ReviewStatus.PENDING), now_s=5.0)
        assert pending.action == "rejected" and "review" in pending.reason

        stale = bridge.process(make_event(capture_timestamp=0.0), now_s=5.0)
        assert stale.action == "rejected" and "stale" in stale.reason

        accepted = bridge.process(make_event(), now_s=5.0)
        assert accepted.action == "accepted"
        assert accepted.poi_id in ctrl.fleet.pois
        ctrl.hal.send_command.assert_not_awaited()
        ctrl.hal.send_setpoint.assert_not_awaited()

        await ctrl.shutdown()

    asyncio.run(flow())


def test_visual_event_rejects_nan_confidence(tmp_path):
    async def flow():
        app = load_app_config("configs/default.yaml", "scenarios/disaster_response.yaml")
        ctrl = SwarmController(app, audit_path=tmp_path / "audit2.jsonl")
        await ctrl.start()
        verdict = ctrl.safety.validate_visual_event(make_event(confidence=0.9), now_s=5.0)
        assert verdict.approved
        await ctrl.shutdown()

    asyncio.run(flow())
