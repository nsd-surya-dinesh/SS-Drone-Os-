from drone_os.cv.models import (
    BoundingBox,
    Detection,
    EventType,
    ReviewStatus,
    SourceType,
    Track,
    ValidationStatus,
    VisualEvent,
)


def box(x1=0, y1=0, x2=10, y2=10):
    return BoundingBox(x1=x1, y1=y1, x2=x2, y2=y2)


def event(**overrides):
    base = dict(
        event_id="e1",
        vehicle_id="v1",
        camera_id="c1",
        event_type=EventType.PERSON_DETECTED,
        class_name="person",
        confidence=0.9,
        bounding_box=box(),
        track_id=1,
        capture_timestamp=10.0,
        processing_timestamp=10.1,
        frame_reference=3,
        source_type=SourceType.RECORDED_VIDEO,
        model_version="test-v0",
        validation_status=ValidationStatus.MODEL_NOT_VALIDATED,
        operator_review_status=ReviewStatus.CONFIRMED,
    )
    base.update(overrides)
    return VisualEvent(**base)


def test_bbox_iou():
    assert box(0, 0, 10, 10).iou(box(0, 0, 10, 10)) == 1.0
    assert box(0, 0, 10, 10).iou(box(20, 20, 30, 30)) == 0.0
    assert 0 < box(0, 0, 10, 10).iou(box(5, 0, 15, 10)) < 1


def test_detection_rejects_invalid_confidence():
    try:
        Detection("person", float("nan"), box())
        raise AssertionError("NaN confidence accepted")
    except ValueError:
        pass
    try:
        Detection("person", 1.5, box())
        raise AssertionError("confidence >1 accepted")
    except ValueError:
        pass


def test_bbox_rejects_non_finite_and_unordered():
    try:
        box(x1=float("inf"))
        raise AssertionError("Inf coordinate accepted")
    except ValueError:
        pass
    try:
        box(x1=5, x2=1)
        raise AssertionError("unordered bbox accepted")
    except ValueError:
        pass


def test_event_model_rejects_nan_timestamp():
    try:
        event(capture_timestamp=float("nan"))
        raise AssertionError("NaN timestamp accepted")
    except ValueError:
        pass


def test_source_provenance_is_preserved():
    assert event(source_type=SourceType.SIMULATED).source_type is SourceType.SIMULATED
    assert event(source_type=SourceType.PHYSICAL_CAMERA).source_type is SourceType.PHYSICAL_CAMERA
