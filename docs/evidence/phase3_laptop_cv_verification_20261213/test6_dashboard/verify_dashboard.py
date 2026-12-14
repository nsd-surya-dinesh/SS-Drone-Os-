"""Dashboard rendering verification using real events and real runner overlay."""

from __future__ import annotations

import asyncio
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path.cwd()))

import cv2

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.core.models import TelemetryFrame
from drone_os.cv.config import load_cv_config
from drone_os.cv.event_manager.manager import EventManager
from drone_os.cv.inference.runner import CVRunner
from drone_os.cv.models import CVHealth
from drone_os.ui.cv_dashboard import render_event, render_health

BASE = Path("docs/evidence/phase3_laptop_cv_verification_20261213/test6_dashboard")
REC = Path(
    "docs/evidence/phase3_laptop_cv_verification_20261213/"
    "test3_recorded_video/laptop_pipeline.json"
)
SIM = Path(
    "docs/evidence/phase3_laptop_cv_verification_20261213/"
    "test3_recorded_video/simulated_contrast/laptop_pipeline.json"
)
NET = Path(
    "docs/evidence/phase3_laptop_cv_verification_20261213/"
    "test5_networking/network_demo.json"
)


async def annotated_frame() -> tuple[Path, dict]:
    app = load_app_config("configs/default.yaml", "scenarios/disaster_response.yaml")
    ctrl = SwarmController(app, audit_path=BASE / "dashboard_audit.jsonl")
    await ctrl.start()
    for t in range(1, 6):
        await ctrl.tick(float(t), 1.0)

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
    cfg.camera.source = "video_file"
    cfg.camera.source_type = "RECORDED_VIDEO"
    cfg.camera.path = "runs/cv/synthetic_test.mp4"
    cfg.camera.vehicle_id = "scout-01"
    cfg.camera.fps = 120.0
    clock = lambda: float(ctrl.time_s)
    manager = EventManager(cfg.events, ctrl.origin, provider, ctrl.audit, clock=clock)
    runner = CVRunner(cfg, manager, clock=clock)
    runner.start()
    saved = None
    for result in runner.process(max_frames=12):
        if result.events and saved is None:
            saved = BASE / "recorded_video_annotated_overlay.png"
            cv2.imwrite(str(saved), result.overlay)
            break
    health = runner.health().model_dump(mode="json")
    runner.stop()
    await ctrl.shutdown()
    return saved, health


def main() -> int:
    BASE.mkdir(parents=True, exist_ok=True)
    rec = json.loads(REC.read_text(encoding="utf-8"))
    sim = json.loads(SIM.read_text(encoding="utf-8"))
    net = json.loads(NET.read_text(encoding="utf-8"))

    overlay_path, live_health = asyncio.run(annotated_frame())

    renders = {
        "recorded_reviewed_event": render_event(
            __import__("drone_os.cv.models", fromlist=["VisualEvent"]).VisualEvent.model_validate(
                rec["events"][0]
            )
        ),
        "simulated_event": render_event(
            __import__("drone_os.cv.models", fromlist=["VisualEvent"]).VisualEvent.model_validate(
                sim["events"][0]
            )
        ),
        "network_event": net["rendered_events"][0],
        "health": render_health(CVHealth.model_validate(rec["health"])),
        "live_health": render_health(CVHealth.model_validate(live_health)),
    }

    combined = "\n".join(renders.values())
    checks = {
        "detection_boxes_shown": "box=(" in renders["recorded_reviewed_event"],
        "track_ids_shown": "track=2" in renders["recorded_reviewed_event"],
        "confidence_shown": "conf=0.78" in renders["recorded_reviewed_event"],
        "event_classification_shown": "VISIBLE_FIRE_INDICATED" in renders["recorded_reviewed_event"],
        "provenance_recorded_label": "[RECORDED_VIDEO]" in combined,
        "provenance_simulated_label": "[SIMULATED]" in combined,
        "provenance_physical_camera_label_defined": "[PHYSICAL_CAMERA]"
        in Path("drone_os/ui/cv_dashboard.py").read_text(encoding="utf-8"),
        "connection_status_shown": net["client_diagnostics"]["connected"] is True
        and bool(net["health_source"]),
        "event_history_present": len(net["rendered_events"]) == 3
        and net["events_received_initial"] == 3,
        "safety_review_status_shown": "review=CONFIRMED" in renders["recorded_reviewed_event"]
        and net["review_status"] == "CONFIRMED",
        "annotated_overlay_saved": bool(overlay_path and overlay_path.is_file()),
        "annotated_overlay_bytes": overlay_path.stat().st_size if overlay_path else None,
    }
    out = {"renders": renders, "checks": checks}
    (BASE / "dashboard_verification.json").write_text(
        json.dumps(out, indent=2, default=str), encoding="utf-8"
    )
    print(json.dumps(out, indent=2, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
