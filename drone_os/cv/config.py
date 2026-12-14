"""CV configuration with validation (YAML/dict driven)."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Literal

import yaml
from pydantic import BaseModel, ConfigDict, Field


class CameraConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    source: Literal["video_file", "physical_camera", "laptop_webcam", "synthetic"] = "video_file"
    source_type: Literal["RECORDED_VIDEO", "PHYSICAL_CAMERA", "SIMULATED"] = "RECORDED_VIDEO"
    path: str = ""
    camera_index: int = Field(default=0, ge=0, le=16)
    camera_id: str = "pi-cam-0"
    vehicle_id: str = "sitl-01"
    width: int = Field(default=320, gt=0, le=4096)
    height: int = Field(default=240, gt=0, le=4096)
    fps: float = Field(default=10.0, gt=0, le=120)
    frame_skip: int = Field(default=2, ge=0, le=30)
    loop: bool = True
    show_overlay: bool = True


class DetectorConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    adapter: Literal["onnx_yolo", "synthetic_shape"] = "synthetic_shape"
    model_path: str = ""
    model_version: str = "synthetic-shape-v0"
    confidence_threshold: float = Field(default=0.5, ge=0.0, le=1.0)
    input_size: int = Field(default=320, gt=0)
    class_names: list[str] = Field(default_factory=lambda: ["person", "vehicle", "debris"])
    max_detections: int = Field(default=20, ge=1, le=200)


class TrackerConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    iou_threshold: float = Field(default=0.3, ge=0.0, le=1.0)
    max_age: int = Field(default=5, ge=1, le=60)
    min_hits: int = Field(default=2, ge=1, le=20)


class EventConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    confidence_threshold: float = Field(default=0.6, ge=0.0, le=1.0)
    persistence_frames: int = Field(default=2, ge=1, le=30)
    dedup_window_s: float = Field(default=2.0, gt=0)
    max_queue: int = Field(default=256, ge=1)
    telemetry_match_s: float = Field(default=1.0, gt=0)
    gps_valid_required: bool = True
    allow_auto_poi: bool = False
    auto_poi_confidence: float = Field(default=0.85, ge=0.0, le=1.0)


class NetworkConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    host: str = "127.0.0.1"
    port: int = Field(default=8765, ge=1, le=65535)
    api_token: str = "change-me-local-token"
    ws_path: str = "/ws/events"
    reconnect_backoff_s: float = Field(default=1.0, gt=0)
    max_backoff_s: float = Field(default=30.0, gt=0)
    offline_queue_max: int = Field(default=512, ge=1)
    # Explicit bounded FIFO policy: critical messages and video are bounded
    # separately so frame pressure cannot evict events or health updates.
    critical_queue_max: int = Field(default=128, ge=1)
    video_queue_max: int = Field(default=16, ge=1)


class CVConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    camera: CameraConfig = Field(default_factory=CameraConfig)
    detector: DetectorConfig = Field(default_factory=DetectorConfig)
    tracker: TrackerConfig = Field(default_factory=TrackerConfig)
    events: EventConfig = Field(default_factory=EventConfig)
    network: NetworkConfig = Field(default_factory=NetworkConfig)


def load_cv_config(path: str | Path) -> CVConfig:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    if not isinstance(data, dict):
        raise ValueError("CV config must be a mapping")
    config = CVConfig.model_validate(data)
    # Real deployments should provide the shared token through the environment.
    # Configuration files keep a safe placeholder only.
    token = os.environ.get("SS_CV_API_TOKEN")
    if token:
        config.network.api_token = token
    return config
