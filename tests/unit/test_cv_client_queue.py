import asyncio
import json

import pytest

from drone_os.cv.communication.client import EventClient
from drone_os.cv.config import CVConfig
from drone_os.cv.models import CVHealth, EventType, GeoLocation, ReviewStatus, SourceType, VisualEvent
from drone_os.observability.audit_log import AuditLog


def make_event(event_id, confidence=0.9):
    return VisualEvent(
        event_id=event_id,
        vehicle_id="v1",
        camera_id="cam",
        event_type=EventType.PERSON_DETECTED,
        class_name="person",
        confidence=confidence,
        capture_timestamp=100.0,
        processing_timestamp=100.1,
        frame_reference=1,
        source_type=SourceType.PHYSICAL_CAMERA,
        location=None,
        model_version="test-v0",
        operator_review_status=ReviewStatus.PENDING,
    )


def make_client(tmp_path, critical=2, video=2, total=12):
    cfg = CVConfig()
    cfg.network.offline_queue_max = total
    cfg.network.critical_queue_max = critical
    cfg.network.video_queue_max = video
    log = AuditLog(tmp_path / "audit.jsonl")
    return EventClient(cfg, device_id="pi-test", audit=log), log


def test_bounded_queue_preserves_events_under_frame_pressure(tmp_path):
    client, log = make_client(tmp_path, critical=3)
    assert client.enqueue_event(make_event("e1"))
    assert client.enqueue_event(make_event("e2"))
    assert client.enqueue_health(client._health_stub() if hasattr(client, "_health_stub") else CVHealth(source_type=SourceType.PHYSICAL_CAMERA))
    for i in range(5):
        client.enqueue_frame(b"jpeg", "cam", i, True)

    assert client.queued_events == 2
    assert client.queued_health == 1
    assert client.queued_frames == 2
    assert client.dropped_video_frames == 3
    assert client.critical_enqueue_failures == 0
    kinds = [p["kind"] for p in client._queue]
    assert kinds == ["event", "event", "health", "frame", "frame"]
    log.close()


def test_critical_overflow_is_explicit_and_audited(tmp_path):
    client, log = make_client(tmp_path, critical=2)
    assert client.enqueue_event(make_event("e1"))
    assert client.enqueue_event(make_event("e2"))
    assert not client.enqueue_event(make_event("e3"))
    assert not client.enqueue_health(CVHealth(source_type=SourceType.SIMULATED))
    assert client.critical_enqueue_failures == 2
    assert client.dropped_events == 1
    assert client.dropped_health == 1
    assert client.queued_events == 2
    records = [json.loads(line) for line in (tmp_path / "audit.jsonl").read_text().splitlines()]
    assert any(r["kind"] == "cv.queue_critical_failure" for r in records)
    log.close()


def test_fifo_sequence_order_is_monotonic(tmp_path):
    client, log = make_client(tmp_path, critical=5, video=5, total=20)
    client.enqueue_event(make_event("e1"))
    client.enqueue_frame(b"a", "cam", 1, True)
    client.enqueue_health(CVHealth(source_type=SourceType.PHYSICAL_CAMERA))
    client.enqueue_event(make_event("e2"))
    client.enqueue_frame(b"b", "cam", 2, True)
    sequences = [p["sequence"] for p in client._queue]
    assert sequences == sorted(sequences)
    assert len(set(sequences)) == len(sequences)
    log.close()


def test_duplicate_event_rejected(tmp_path):
    client, log = make_client(tmp_path)
    event = make_event("dup")
    assert client.enqueue_event(event)
    assert not client.enqueue_event(event)
    assert client.queued_events == 1
    assert client.critical_enqueue_failures == 0
    log.close()


def test_reconnect_counter_and_connection_state(tmp_path, monkeypatch):
    client, log = make_client(tmp_path)

    def fail_connect(*args, **kwargs):
        raise OSError("GCS offline")

    monkeypatch.setattr(
        "drone_os.cv.communication.client.websockets.connect", fail_connect
    )

    async def flow():
        client.start()
        await asyncio.sleep(0.2)
        await client.stop()

    asyncio.run(flow())
    assert client.reconnects >= 1
    assert not client.connected
    records = [json.loads(line) for line in (tmp_path / "audit.jsonl").read_text().splitlines()]
    assert any(r["kind"] == "cv.network_lost" for r in records)
    log.close()

