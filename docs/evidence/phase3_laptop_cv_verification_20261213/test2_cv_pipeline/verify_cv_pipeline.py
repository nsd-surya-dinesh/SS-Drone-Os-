"""Independent verification harness for the existing CV pipeline.

This file is verification evidence only. It does not modify application source,
create models, or fabricate telemetry: every event below is emitted by the real
configured synthetic-shape adapter and real EventManager running on either the
real sample video or the built-in synthetic source. No GPS/telemetry provider is
supplied, so any event location must be null.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))

from drone_os.config import load_app_config  # noqa: E402
from drone_os.controller import SwarmController  # noqa: E402
from drone_os.core.models import TelemetryFrame  # noqa: E402
from drone_os.cv.camera.sources import create_frame_source  # noqa: E402
from drone_os.cv.config import CVConfig, DetectorConfig, load_cv_config  # noqa: E402
from drone_os.cv.detection.adapters import (  # noqa: E402
    ModelUnavailable,
    create_detector,
)
from drone_os.cv.event_manager.manager import EventManager  # noqa: E402
from drone_os.cv.inference.runner import CVRunner  # noqa: E402
from drone_os.cv.mission_bridge import CVEventBridge  # noqa: E402
from drone_os.cv.models import ReviewStatus, SourceType  # noqa: E402
from drone_os.cv.preprocessing.pipeline import Preprocessor  # noqa: E402
from drone_os.cv.tracking.tracker import IoUTracker  # noqa: E402
from drone_os.observability.audit_log import AuditLog  # noqa: E402

BASE = Path("docs/evidence/phase3_laptop_cv_verification_20261213/test2_cv_pipeline")
VIDEO = Path("runs/cv/synthetic_test.mp4")


def source_case(kind: str, cfg: CVConfig):
    """Run the real runner for a bounded number of frames at a fixed clock."""
    clock = lambda: 5.0  # tied to controller time, as in the shipped pipeline
    manager = EventManager(cfg.events, None, None, None, clock=clock)  # type: ignore[arg-type]
    runner = CVRunner(cfg, manager, clock=clock)
    runner.start()
    frames = []
    for result in runner.process(max_frames=12):
        frames.append(
            {
                "sequence": result.envelope.sequence,
                "source_frame_id": result.envelope.source_frame_id,
                "capture_timestamp": result.envelope.capture_timestamp,
                "overlay_shape": list(result.overlay.shape),
                "provenance": result.envelope.source_type.value,
                "events": [e.model_dump(mode="json") for e in result.events],
            }
        )
    health = runner.health().model_dump(mode="json")
    runner.stop()
    return {
        "kind": kind,
        "configured_provenance": str(cfg.camera.source),
        "configured_source_type": str(cfg.camera.source_type),
        "source_detail": health["detail"],
        "camera_ok": health["camera_ok"],
        "inference_ok": health["inference_ok"],
        "frames_processed": health["frames_processed"],
        "frames_captured": health["frames_captured"],
        "frames_dropped": health["frames_dropped"],
        "health_source_type": health["source_type"]["value"]
        if isinstance(health["source_type"], dict)
        else str(health["source_type"]),
        "overlay_shapes": sorted({tuple(f["overlay_shape"]) for f in frames}),
        "event_source_types": sorted(
            {e["source_type"]["value"] if isinstance(e["source_type"], dict) else str(e["source_type"])
             for f in frames for e in f["events"]}
        ),
        "all_event_locations_null": all(
            e["location"] is None for f in frames for e in f["events"]
        ),
        "events": [e for f in frames for e in f["events"]],
        "health": health,
    }


def main() -> int:
    out: dict = {}

    # --- Camera source abstraction ---
    sim_cfg = load_cv_config("configs/cv_default.yaml")
    sim_cfg.camera.source = "synthetic"
    sim_cfg.camera.source_type = "SIMULATED"
    sim_cfg.camera.fps = 120.0
    sim_src = create_frame_source(sim_cfg.camera)
    out["synthetic_source"] = {
        "class": type(sim_src).__name__,
        "source_type": sim_src.source_type.value,
        "ok": sim_src.ok,
        "detail": sim_src.detail,
    }
    sim_src.close()

    rec_cfg = load_cv_config("configs/cv_default.yaml")
    rec_cfg.camera.source = "video_file"
    rec_cfg.camera.source_type = "RECORDED_VIDEO"
    rec_cfg.camera.path = str(VIDEO)
    rec_cfg.camera.fps = 120.0
    rec_src = create_frame_source(rec_cfg.camera)
    out["recorded_source"] = {
        "class": type(rec_src).__name__,
        "source_type": rec_src.source_type.value,
        "ok": rec_src.ok,
        "detail": rec_src.detail,
        "video": str(VIDEO),
    }
    rec_src.close()

    cam_cfg = load_cv_config("configs/cv_default.yaml")
    cam_cfg.camera.source = "physical_camera"
    cam_cfg.camera.source_type = "PHYSICAL_CAMERA"
    try:
        phys = create_frame_source(cam_cfg.camera)
        out["physical_source"] = {
            "constructed": True,
            "detail": phys.detail,
            "source_type": phys.source_type.value,
        }
        phys.close()
    except Exception as exc:
        out["physical_source"] = {
            "constructed": False,
            "error_type": type(exc).__name__,
            "error": str(exc),
        }

    # --- Preprocessing: valid and invalid frames ---
    pre = Preprocessor(rec_cfg.camera)
    from drone_os.cv.models import FrameEnvelope

    good = FrameEnvelope(
        frame=np.zeros((240, 320, 3), dtype=np.uint8),
        source_type=SourceType.RECORDED_VIDEO,
        camera_id="c1",
        vehicle_id="v1",
        sequence=1,
        capture_timestamp=5.0,
        source_frame_id=0,
    )
    out["preprocessing"] = {
        "valid_frame_shape": list(pre.prepare(good).shape),
        "target": [rec_cfg.camera.width, rec_cfg.camera.height],
    }
    bad = FrameEnvelope(
        frame=np.zeros((2, 2, 3), dtype=np.uint8),
        source_type=SourceType.RECORDED_VIDEO,
        camera_id="c1",
        vehicle_id="v1",
        sequence=2,
        capture_timestamp=5.0,
        source_frame_id=1,
    )
    try:
        pre.prepare(bad)
        out["preprocessing"]["invalid_frame_rejected"] = False
    except ValueError as exc:
        out["preprocessing"]["invalid_frame_rejected"] = True
        out["preprocessing"]["invalid_frame_error"] = str(exc)

    # --- Detection adapter on a real sample frame ---
    cap = __import__("cv2").VideoCapture(str(VIDEO))
    ok, frame = cap.read()
    cap.release()
    detector = create_detector(rec_cfg.detector)
    detections = detector.detect(pre.prepare(good)) if not ok else detector.detect(frame)
    out["detector"] = {
        "adapter": detector.name,
        "model_version": rec_cfg.detector.model_version,
        "input_size": rec_cfg.detector.input_size,
        "confidence_threshold": rec_cfg.detector.confidence_threshold,
        "detections": [
            {
                "class_name": d.class_name,
                "confidence": d.confidence,
                "bbox": [d.bbox.x1, d.bbox.y1, d.bbox.x2, d.bbox.y2],
                "attributes": d.attributes,
            }
            for d in detections
        ],
        "sample_frame_read": bool(ok),
    }

    # --- ONNX adapter availability (no unverified model download) ---
    onnx_cfg = DetectorConfig(adapter="onnx_yolo", model_path="")
    try:
        create_detector(onnx_cfg)
        out["onnx_adapter"] = {"available": True}
    except ModelUnavailable as exc:
        out["onnx_adapter"] = {"available": False, "reason": str(exc)}

    # --- IoU tracking (real tracker) ---
    from drone_os.cv.models import BoundingBox, Detection

    tracker = IoUTracker(rec_cfg.tracker)
    t1 = tracker.update(
        [Detection("person", 0.92, BoundingBox(x1=0, y1=0, x2=10, y2=10))], 3
    )
    t2 = tracker.update(
        [Detection("person", 0.92, BoundingBox(x1=1, y1=0, x2=11, y2=10))], 6
    )
    out["tracker"] = {
        "first_track_id": t1[0].track_id if t1 else None,
        "second_track_id": t2[0].track_id if t2 else None,
        "hits": t2[0].hits if t2 else None,
        "stable_id": bool(t1 and t2 and t1[0].track_id == t2[0].track_id),
    }

    # --- Full runner, both provenance classes, strictly separated ---
    out["simulated_run"] = source_case("simulated", sim_cfg)
    out["recorded_run"] = source_case("recorded_video", rec_cfg)

    sim_types = set(out["simulated_run"]["event_source_types"])
    rec_types = set(out["recorded_run"]["event_source_types"])
    out["provenance_isolation"] = {
        "simulated_only_SIMULATED": sim_types == {"SIMULATED"},
        "recorded_only_RECORDED_VIDEO": rec_types == {"RECORDED_VIDEO"},
        "no_PHYSICAL_CAMERA_in_either": "PHYSICAL_CAMERA" not in (sim_types | rec_types),
        "health_matches_events_simulated": out["simulated_run"]["health_source_type"]
        in sim_types,
        "health_matches_events_recorded": out["recorded_run"]["health_source_type"]
        in rec_types,
    }

    BASE.mkdir(parents=True, exist_ok=True)
    (BASE / "cv_pipeline_verification.json").write_text(
        json.dumps(out, indent=2, default=str), encoding="utf-8"
    )
    print(json.dumps({
        k: out[k] for k in (
            "synthetic_source", "recorded_source", "physical_source",
            "preprocessing", "detector", "onnx_adapter", "tracker",
            "provenance_isolation",
        )
    }, indent=2, default=str))
    print("simulated events:", len(out["simulated_run"]["events"]))
    print("recorded events:", len(out["recorded_run"]["events"]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
