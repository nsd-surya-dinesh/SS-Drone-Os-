import json
import time
from fastapi.testclient import TestClient

from drone_os.config import load_app_config
from drone_os.cv.communication.protocol import (
    EventMessage,
    EventValidator,
    Registration,
    check_token,
    parse_message,
)
from drone_os.cv.communication.server import CommunicationServer
from drone_os.cv.config import CVConfig
from drone_os.cv.models import (
    CVHealth,
    EventType,
    GeoLocation,
    ReviewStatus,
    SourceType,
    VisualEvent,
)
from drone_os.observability.audit_log import AuditLog


def make_event(event_id="e1", **overrides):
    base = dict(
        event_id=event_id, vehicle_id="v1", camera_id="c1",
        event_type=EventType.PERSON_DETECTED, class_name="person", confidence=0.9,
        capture_timestamp=10.0, processing_timestamp=10.1, frame_reference=3,
        source_type=SourceType.RECORDED_VIDEO,
        location=GeoLocation(lat=37.77, lon=-122.41),
        model_version="test-v0", operator_review_status=ReviewStatus.PENDING,
    )
    base.update(overrides)
    return VisualEvent(**base)


def message(event, sequence=1):
    return EventMessage(
        device_id="pi-1", sent_at=10.2, sequence=sequence, event=event
    ).model_dump(mode="json")


def test_protocol_auth_and_validation():
    assert check_token("secret", "secret")
    assert not check_token("wrong", "secret")
    assert not check_token(None, "secret")
    try:
        parse_message({"kind": "arm"})
        raise AssertionError("unsupported kind accepted")
    except ValueError:
        pass
    assert isinstance(parse_message({"kind": "register", "device_id": "pi-1"}), Registration)


def test_event_validator_rejects_duplicates_and_out_of_order():
    validator = EventValidator()
    msg = message(make_event())
    ok, reason = validator.accept(EventMessage.model_validate(msg))
    assert ok and reason == "accepted"
    ok, reason = validator.accept(EventMessage.model_validate(msg))
    assert not ok and reason == "duplicate event_id"
    out = message(make_event("e2"), sequence=1)
    ok, reason = validator.accept(EventMessage.model_validate(out))
    assert not ok and reason == "out_of_order_sequence"


def test_server_auth_events_and_review(tmp_path):
    cfg = CVConfig()
    log = AuditLog(tmp_path / "audit.jsonl")
    server = CommunicationServer(cfg, audit=log)
    reviewed = {}

    def handler(event_id, status, note):
        reviewed[event_id] = status
        return make_event(event_id).model_copy(
            update={"operator_review_status": ReviewStatus.CONFIRMED}
        )

    server.set_review_handler(handler)
    client = TestClient(server.app)
    assert client.get("/health").status_code == 401
    headers = {"Authorization": "Bearer change-me-local-token"}
    assert client.get("/health", headers=headers).status_code == 200

    payload = message(make_event())
    assert client.post("/events", json=payload, headers=headers).status_code == 200
    assert client.post("/events", json=payload, headers=headers).status_code == 409
    assert client.post("/events", json=payload).status_code == 401

    review = client.post(
        "/review", json={"event_id": "e1", "status": "CONFIRMED", "note": "checked"},
        headers=headers,
    )
    assert review.status_code == 200
    assert reviewed["e1"] == "CONFIRMED"
    log.close()


def test_server_has_no_flight_command_endpoint(tmp_path):
    cfg = CVConfig()
    server = CommunicationServer(cfg)
    client = TestClient(server.app)
    headers = {"Authorization": "Bearer change-me-local-token"}
    for path in ("/arm", "/command", "/setpoint", "/rtl"):
        assert client.post(path, json={}, headers=headers).status_code == 404

def test_ws_accepts_physical_camera_health_and_annotated_frame(tmp_path):
    cfg = CVConfig()
    log = AuditLog(tmp_path / "ws_audit.jsonl")
    server = CommunicationServer(cfg, audit=log)
    client = TestClient(server.app)
    health = CVHealth(source_type=SourceType.PHYSICAL_CAMERA, camera_ok=True, frames_processed=3)
    frame_bytes = b"fake-jpeg-bytes"

    with client.websocket_connect("/ws/events?token=change-me-local-token") as ws:
        ws.send_json({"kind": "register", "device_id": "laptop", "source_type": "PHYSICAL_CAMERA"})
        ws.send_json({
            "kind": "health", "device_id": "laptop", "sent_at": time.time(),
            "sequence": 1, "health": health.model_dump(mode="json"),
        })
        import base64
        ws.send_json({
            "kind": "frame", "device_id": "laptop", "sent_at": time.time(),
            "sequence": 2, "camera_id": "laptop-cam-0", "frame_reference": 7,
            "annotated": True,
            "jpeg_b64": base64.b64encode(frame_bytes).decode("ascii"),
        })
        time.sleep(0.2)

    assert server._latest_frame == frame_bytes
    info = client.get(
        "/health", headers={"Authorization": "Bearer change-me-local-token"}
    ).json()
    assert info["cv"]["health"]["source_type"] == "PHYSICAL_CAMERA"
    assert info["video"]["annotated"] is True
    assert info["video"]["camera_id"] == "laptop-cam-0"
    log.close()

