from drone_os.core.models import FlightMode, GeoPoint, TelemetryFrame, Vec3
from drone_os.cv.config import EventConfig
from drone_os.cv.event_manager.manager import EventManager
from drone_os.cv.models import (
    BoundingBox,
    EventType,
    ReviewStatus,
    SourceType,
    Track,
)
from drone_os.observability.audit_log import AuditLog


ORIGIN = GeoPoint(lat=37.7749, lon=-122.4194, alt_msl=15.0)


def make_manager(tmp_path, provider=None, clock=lambda: 100.0):
    log = AuditLog(tmp_path / "audit.jsonl")
    manager = EventManager(EventConfig(), ORIGIN, provider, log, clock=clock)
    return manager, log


def track(hits=2, confidence=0.9):
    return Track(
        track_id=1,
        bbox=BoundingBox(x1=0, y1=0, x2=10, y2=10),
        class_name="person",
        confidence=confidence,
        hits=hits,
    )


def process(manager, t=10.0, **kwargs):
    return manager.process_track(
        track(**kwargs), frame_sequence=3, capture_timestamp=t,
        processing_timestamp=t + 0.1, source_type=SourceType.RECORDED_VIDEO,
        camera_id="c1", vehicle_id="v1", model_version="test-v0",
    )


def test_persistence_and_dedup(tmp_path):
    manager, log = make_manager(tmp_path)
    assert process(manager, t=10.0, hits=1) is None  # persistence_frames=2
    first = process(manager, t=10.1, hits=2)
    assert first is not None
    assert process(manager, t=10.2, hits=3) is None  # dedup window
    second = process(manager, t=13.0, hits=1)
    assert second is None  # persistence restarts after a gap
    second = process(manager, t=13.1, hits=2)
    assert second is not None
    assert first.event_id != second.event_id
    log.close()


def test_no_location_without_valid_telemetry(tmp_path):
    stale = TelemetryFrame(
        "v1", 5.0, Vec3(), Vec3(), 0.0, 100.0, 100.0, 22.0,
        FlightMode.STANDBY,
        False, gps_valid=False,
    )
    manager, log = make_manager(tmp_path, provider=lambda uid: stale)
    process(manager, t=10.0, hits=1)
    event = process(manager, t=10.1, hits=2)
    assert event.location is None
    log.close()


def test_location_from_valid_timestamp_aligned_telemetry(tmp_path):
    frame = TelemetryFrame(
        "v1", 10.0, Vec3(10.0, 20.0, 5.0), Vec3(), 0.0, 100.0, 100.0, 22.0,
        FlightMode.FLYING,
        True, gps_valid=True,
    )
    manager, log = make_manager(tmp_path, provider=lambda uid: frame)
    process(manager, t=10.0, hits=1)
    event = process(manager, t=10.1, hits=2)
    assert event.location is not None
    assert 37.77 < event.location.lat < 37.78
    assert "not a ground projection" in event.location.accuracy_note
    log.close()


def test_operator_review_is_audited(tmp_path):
    manager, log = make_manager(tmp_path)
    process(manager, t=10.0, hits=1)
    event = process(manager, t=10.1, hits=2)
    updated = manager.review(event.event_id, ReviewStatus.CONFIRMED, "checked by operator")
    assert updated.operator_review_status is ReviewStatus.CONFIRMED
    kinds = [__import__("json").loads(line)["kind"] for line in (tmp_path / "audit.jsonl").read_text().splitlines()]
    assert "cv.review" in kinds
    log.close()

