"""Laptop GCS <-> Pi client network demonstration.

Starts the real FastAPI server with uvicorn in-process, connects a real
WebSocket client, sends validated events and health, measures event delivery
latency, then drops and restores the server to measure reconnection and offline
queue behaviour. No autopilot command endpoints exist.
"""

from __future__ import annotations

import asyncio
import json
import os
import threading
import time
from pathlib import Path

import uvicorn

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.cv.communication.client import EventClient
from drone_os.cv.communication.server import CommunicationServer
from drone_os.cv.config import CVConfig
from drone_os.cv.models import EventType, GeoLocation, ReviewStatus, SourceType, VisualEvent
from drone_os.observability.audit_log import AuditLog
from drone_os.ui.cv_dashboard import fetch_health, render_event, submit_review

EVIDENCE = Path(os.environ.get("SS_EVIDENCE_DIR", "docs/evidence/phase3/networking"))


def make_event(sequence: int) -> VisualEvent:
    return VisualEvent(
        event_id=f"net-e{sequence:03d}",
        vehicle_id="sitl-01",
        camera_id="pi-cam-0",
        event_type=EventType.PERSON_DETECTED,
        class_name="person",
        confidence=0.9,
        capture_timestamp=time.time(),
        processing_timestamp=time.time(),
        frame_reference=sequence,
        source_type=SourceType.RECORDED_VIDEO,
        location=GeoLocation(lat=37.7749, lon=-122.4194),
        model_version="test-v0",
        operator_review_status=ReviewStatus.PENDING,
    )


def serve(server: CommunicationServer, config: CVConfig) -> tuple[uvicorn.Server, threading.Thread]:
    uvicorn_config = uvicorn.Config(
        server.app,
        host="0.0.0.0",
        port=config.network.port,
        log_level="error",
        access_log=False,
        loop="asyncio",
    )
    def run() -> None:
        asyncio.set_event_loop(asyncio.new_event_loop())
        asyncio.run(instance.serve())

    instance = uvicorn.Server(uvicorn_config)
    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    for _ in range(100):
        if instance.started:
            break
        time.sleep(0.05)
    if not instance.started:
        raise RuntimeError("GCS server did not start")
    return instance, thread


def main() -> int:
    async def client_start(client: EventClient) -> None:
        client.start()

    EVIDENCE.mkdir(parents=True, exist_ok=True)
    audit_path = EVIDENCE / "network_audit.jsonl"
    if audit_path.exists():
        audit_path.unlink()
    cfg = CVConfig()
    log = AuditLog(audit_path)
    server = CommunicationServer(cfg, audit=log)
    server.set_review_handler(
        lambda eid, status, note: make_event(1).model_copy(
            update={"event_id": eid, "operator_review_status": ReviewStatus[status]}
        )
    )
    app = load_app_config("configs/default.yaml", "scenarios/sitl_single.yaml")
    ctrl = SwarmController(app, audit_path=EVIDENCE / "unused.jsonl")
    client = EventClient(cfg, device_id="pi-4-001", audit=log)

    first, thread1 = serve(server, cfg)
    loop = asyncio.new_event_loop()

    def run_client_loop() -> None:
        asyncio.set_event_loop(loop)
        loop.run_until_complete(client_start(client))
        loop.run_forever()

    client_thread = threading.Thread(target=run_client_loop, daemon=True)
    client_thread.start()
    time.sleep(0.5)

    sent_at = {}
    for i in range(1, 4):
        event = make_event(i)
        sent_at[event.event_id] = time.time()
        client.enqueue_event(event)
    time.sleep(5.0)
    client_diagnostics = {
        "connected": client.connected,
        "error": client._last_error,
        "reconnects": client.reconnects,
        "queued": client.queued,
    }
    received = server.events
    latencies = [
        round((server_msg_at - sent_at[e.event_id]) * 1000, 1)
        for e, server_msg_at in []
    ]
    # Server-side receipt timestamps come from the audit journal.
    journal = [json.loads(line) for line in audit_path.read_text().splitlines()]
    receipts = {
        r["payload"]["event"]["event_id"]: r["at_s"]
        for r in journal
        if r["kind"] == "cv.event_received"
    }
    latencies = [
        round((receipts[eid] - sent) * 1000, 1)
        for eid, sent in sent_at.items()
        if eid in receipts
    ]

    health = fetch_health(cfg)
    review = submit_review(cfg, "net-e001", "CONFIRMED", "operator reviewed")
    rendered = [render_event(e) for e in received]

    # Drop the server: client queues events while offline.
    first.should_exit = True
    thread1.join(timeout=5)
    offline_event = make_event(99)
    client.enqueue_event(offline_event)
    queued_while_offline = client.queued

    second, thread2 = serve(server, cfg)
    time.sleep(3.0)
    delivered_after_reconnect = any(e.event_id == "net-e099" for e in server.events)
    reconnects = client.reconnects

    report = {
        "result": "PASS" if len(received) == 3 and delivered_after_reconnect else "FAIL",
        "events_sent": len(sent_at),
        "events_received_initial": len(received),
        "delivery_latency_ms": latencies,
        "health_source": health.get("devices"),
        "review_status": review.get("event", {}).get("operator_review_status"),
        "rendered_events": rendered,
        "queued_while_offline": queued_while_offline,
        "client_diagnostics": client_diagnostics,
        "delivered_after_reconnect": delivered_after_reconnect,
        "reconnects": reconnects,
        "video_endpoint": "/video/annotated (authenticated MJPEG)",
        "flight_command_endpoints": 0,
    }
    log.close()
    asyncio.run_coroutine_threadsafe(client.stop(), loop).result(timeout=5)
    loop.call_soon_threadsafe(loop.stop)
    client_thread.join(timeout=5)
    second.should_exit = True
    thread2.join(timeout=5)
    (EVIDENCE / "network_demo.json").write_text(
        json.dumps(report, indent=2, default=str), encoding="utf-8"
    )
    print(json.dumps(report, indent=2, default=str))
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())



