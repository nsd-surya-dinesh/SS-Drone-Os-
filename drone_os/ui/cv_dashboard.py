"""CV dashboard rendering and operator review helpers."""

from __future__ import annotations

import json
import urllib.request
from typing import Any

from ..cv.config import CVConfig
from ..cv.models import CVHealth, VisualEvent


SOURCE_TAG = {
    "SIMULATED": "[SIMULATED]",
    "RECORDED_VIDEO": "[RECORDED_VIDEO]",
    "PHYSICAL_CAMERA": "[PHYSICAL_CAMERA]",
}


def render_event(event: VisualEvent) -> str:
    tag = SOURCE_TAG.get(event.source_type.value, "[UNKNOWN_SOURCE]")
    bbox = (
        f"({event.bounding_box.x1:.0f},{event.bounding_box.y1:.0f})->"
        f"({event.bounding_box.x2:.0f},{event.bounding_box.y2:.0f})"
        if event.bounding_box else "none"
    )
    location = (
        f"{event.location.lat:.6f},{event.location.lon:.6f}"
        if event.location else "unavailable (no valid telemetry)"
    )
    return (
        f"{tag} {event.event_id} {event.event_type.value} "
        f"class={event.class_name} conf={event.confidence:.2f} "
        f"track={event.track_id} box={bbox} loc={location} "
        f"review={event.operator_review_status.value} model={event.model_version}"
    )


def render_health(health: CVHealth) -> str:
    return (
        f"CV source={SOURCE_TAG.get(health.source_type.value, '?')} "
        f"camera={'OK' if health.camera_ok else 'FAIL'} "
        f"inference={'OK' if health.inference_ok else 'FAIL'} "
        f"captured={health.frames_captured} processed={health.frames_processed} "
        f"dropped={health.frames_dropped} events={health.events_emitted} "
        f"fps={health.inference_fps} p50={health.p50_latency_ms}ms "
        f"p95={health.p95_latency_ms}ms cpu={health.cpu_pct}% "
        f"ram={health.ram_mb}MB temp={health.temperature_c}C"
    )


def gcs_url(config: CVConfig, path: str) -> str:
    return f"http://{config.network.host}:{config.network.port}{path}"


def fetch_health(config: CVConfig) -> dict[str, Any]:
    request = urllib.request.Request(
        gcs_url(config, "/health"),
        headers={"Authorization": f"Bearer {config.network.api_token}"},
    )
    with urllib.request.urlopen(request, timeout=3) as response:
        return json.loads(response.read().decode("utf-8"))


def submit_review(config: CVConfig, event_id: str, status: str, note: str) -> dict[str, Any]:
    body = json.dumps({"event_id": event_id, "status": status, "note": note}).encode()
    request = urllib.request.Request(
        gcs_url(config, "/review"),
        data=body,
        headers={
            "Authorization": f"Bearer {config.network.api_token}",
            "Content-Type": "application/json",
        },
        method="POST",
    )
    with urllib.request.urlopen(request, timeout=5) as response:
        return json.loads(response.read().decode("utf-8"))
