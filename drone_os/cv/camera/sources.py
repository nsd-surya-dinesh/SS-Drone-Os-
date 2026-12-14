"""Camera frame sources with explicit provenance and health reporting."""

from __future__ import annotations

import time
from abc import ABC, abstractmethod
from pathlib import Path
from typing import Callable, Iterator, Optional

import numpy as np

from ..models import FrameEnvelope, SourceType
from ..config import CameraConfig


class FrameSource(ABC):
    """Bounded, timestamped frame producer."""

    source_type: SourceType = SourceType.RECORDED_VIDEO

    def __init__(self, config: CameraConfig) -> None:
        self._cfg = config
        self._sequence = 0
        self._ok = False
        self._detail = ""
        self._clock: Callable[[], float] = time.time

    def set_clock(self, clock: Callable[[], float]) -> None:
        """Bind frame timestamps to the same clock as telemetry."""
        self._clock = clock

    @property
    def ok(self) -> bool:
        return self._ok

    @property
    def detail(self) -> str:
        return self._detail

    @abstractmethod
    def frames(self) -> Iterator[Optional[np.ndarray]]:
        """Yield raw frames (or None on transient failure) forever."""

    def envelope(self, frame: np.ndarray, source_frame_id: int) -> FrameEnvelope:
        self._sequence += 1
        return FrameEnvelope(
            frame=frame,
            source_type=self.source_type,
            camera_id=self._cfg.camera_id,
            vehicle_id=self._cfg.vehicle_id,
            sequence=self._sequence,
            capture_timestamp=self._clock(),
            source_frame_id=source_frame_id,
        )

    def close(self) -> None:
        self._ok = False


class VideoFileSource(FrameSource):
    """Recorded-video input (the laptop-first fallback)."""

    source_type = SourceType.RECORDED_VIDEO

    def __init__(self, config: CameraConfig) -> None:
        super().__init__(config)
        import cv2

        self._cv2 = cv2
        path = Path(config.path)
        if not path.is_file():
            raise FileNotFoundError(f"video file not found: {path}")
        self._capture = cv2.VideoCapture(str(path))
        if not self._capture.isOpened():
            raise RuntimeError(f"cannot open video: {path}")
        self._ok = True
        self._detail = f"recorded video: {path.name}"

    def frames(self) -> Iterator[Optional[np.ndarray]]:
        frame_id = 0
        while True:
            ok, frame = self._capture.read()
            if not ok:
                if not self._cfg.loop:
                    self._ok = False
                    self._detail = "end of video"
                    return
                self._capture.set(self._cv2.CAP_PROP_POS_FRAMES, 0)
                frame_id = 0
                ok, frame = self._capture.read()
                if not ok:
                    self._ok = False
                    self._detail = "empty video"
                    return
            yield frame
            frame_id += 1
            if self._cfg.fps > 0:
                time.sleep(1.0 / self._cfg.fps)

    def close(self) -> None:
        super().close()
        self._capture.release()


class PiCameraSource(FrameSource):
    """Picamera2 (libcamera) source; used only when a real camera exists."""

    source_type = SourceType.PHYSICAL_CAMERA

    def __init__(self, config: CameraConfig) -> None:
        super().__init__(config)
        try:
            from picamera2 import Picamera2  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "Picamera2 is not installed; use video_file fallback on this host"
            ) from exc
        self._camera = Picamera2()
        cfg = self._camera.create_preview_configuration(
            main={"size": (config.width, config.height), "format": "RGB888"}
        )
        self._camera.configure(cfg)
        self._camera.start()
        self._ok = True
        self._detail = "physical Pi camera (libcamera/Picamera2)"

    def frames(self) -> Iterator[Optional[np.ndarray]]:
        frame_id = 0
        while True:
            frame = self._camera.capture_array()
            yield np.asarray(frame)
            frame_id += 1
            if self._cfg.fps > 0:
                time.sleep(1.0 / self._cfg.fps)

    def close(self) -> None:
        super().close()
        self._camera.stop()


class LaptopCameraSource(FrameSource):
    """Local USB/integrated webcam using OpenCV; distinct from the Pi camera."""

    source_type = SourceType.PHYSICAL_CAMERA

    def __init__(self, config: CameraConfig) -> None:
        super().__init__(config)
        import cv2

        self._cv2 = cv2
        self._capture = None
        self._closed = False

        # Prefer DirectShow on Windows; fall back to Media Foundation.
        if __import__("os").name == "nt":
            backends = [cv2.CAP_DSHOW, cv2.CAP_MSMF]
        else:
            backends = [cv2.CAP_ANY]

        for backend in backends:
            capture = cv2.VideoCapture(config.camera_index, backend)
            if capture.isOpened():
                self._capture = capture
                break
            capture.release()

        if self._capture is None:
            raise RuntimeError(
                f"cannot open laptop webcam index {config.camera_index}"
            )

        self._capture.set(cv2.CAP_PROP_FRAME_WIDTH, config.width)
        self._capture.set(cv2.CAP_PROP_FRAME_HEIGHT, config.height)
        self._capture.set(cv2.CAP_PROP_FPS, config.fps)
        self._ok = True
        self._detail = (
            f"physical laptop webcam index {config.camera_index}; "
            f"requested {config.width}x{config.height} at {config.fps} FPS"
        )

    def frames(self) -> Iterator[Optional[np.ndarray]]:
        failures = 0
        frame_id = 0
        while not self._closed:
            ok, frame = self._capture.read()
            if not ok or frame is None:
                failures += 1
                if failures >= 10:
                    self._ok = False
                    self._detail = "webcam read failed 10 consecutive times"
                    return
                time.sleep(0.05)
                continue

            failures = 0
            yield np.asarray(frame)
            frame_id += 1
            if self._cfg.fps > 0:
                time.sleep(1.0 / self._cfg.fps)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        super().close()
        if self._capture is not None:
            self._capture.release()


class SyntheticSource(FrameSource):
    """Deterministic synthetic frames for pipeline validation only.

    These frames are NOT disaster imagery and their detections are NOT evidence
    of model accuracy.
    """

    source_type = SourceType.SIMULATED

    def __init__(self, config: CameraConfig) -> None:
        super().__init__(config)
        self._ok = True
        self._detail = "synthetic colour targets; not real imagery"

    def frames(self) -> Iterator[Optional[np.ndarray]]:
        frame_id = 0
        while True:
            frame = np.zeros((self._cfg.height, self._cfg.width, 3), dtype=np.uint8)
            frame[:] = (30, 30, 30)
            cx = int((frame_id * 7) % max(1, self._cfg.width - 60))
            cy = int(self._cfg.height * 0.4)
            frame[cy:cy + 50, cx:cx + 30] = (30, 200, 60)
            frame[10:40, 10:40] = (40, 40, 220)
            yield frame
            frame_id += 1
            if self._cfg.fps > 0:
                time.sleep(1.0 / self._cfg.fps)


def create_frame_source(config: CameraConfig) -> FrameSource:
    if config.source == "video_file":
        return VideoFileSource(config)
    if config.source == "physical_camera":
        return PiCameraSource(config)
    if config.source == "laptop_webcam":
        return LaptopCameraSource(config)
    if config.source == "synthetic":
        return SyntheticSource(config)
    raise ValueError(f"unsupported camera source: {config.source}")
