import itertools

import cv2
import numpy as np
import pytest

from drone_os.cv.config import CameraConfig
from drone_os.cv.camera.sources import (
    LaptopCameraSource,
    PiCameraSource,
    create_frame_source,
)
from drone_os.cv.models import SourceType


class FakeCapture:
    def __init__(self, opened=True, frames=None):
        self.opened = opened
        self.frames_data = list(frames or [])
        self.released = False
        self.properties = {}

    def isOpened(self):
        return self.opened

    def set(self, prop, value):
        self.properties[prop] = value
        return True

    def read(self):
        if self.frames_data:
            return self.frames_data.pop(0)
        return False, None

    def release(self):
        self.released = True


def make_config():
    return CameraConfig(
        source="laptop_webcam",
        source_type="PHYSICAL_CAMERA",
        camera_index=0,
        camera_id="test-laptop-camera",
        vehicle_id="test-laptop",
        width=640,
        height=480,
        fps=10,
    )


def test_laptop_camera_opens_and_captures(monkeypatch):
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    capture = FakeCapture(frames=[(True, frame), (True, frame)])

    monkeypatch.setattr(cv2, "VideoCapture", lambda *args: capture)

    source = LaptopCameraSource(make_config())
    try:
        result = list(itertools.islice(source.frames(), 2))
        assert source.ok
        assert source.source_type == SourceType.PHYSICAL_CAMERA
        assert len(result) == 2
        assert result[0].shape == (480, 640, 3)
    finally:
        source.close()

    assert capture.released
    assert not source.ok


def test_laptop_camera_releases_failed_backend(monkeypatch):
    failed = FakeCapture(opened=False)
    working = FakeCapture(frames=[])

    # Force the Windows two-backend path so the fallback is exercised on Linux too.
    import os

    monkeypatch.setattr(os, "name", "nt")
    captures = iter([failed, working])
    monkeypatch.setattr(cv2, "VideoCapture", lambda *args: next(captures))

    source = LaptopCameraSource(make_config())
    source.close()

    assert failed.released
    assert working.released


def test_laptop_camera_fails_when_no_backend_opens(monkeypatch):
    captures = []

    def unavailable(*args):
        capture = FakeCapture(opened=False)
        captures.append(capture)
        return capture

    monkeypatch.setattr(cv2, "VideoCapture", unavailable)

    with pytest.raises(RuntimeError, match="cannot open laptop webcam"):
        LaptopCameraSource(make_config())

    assert captures
    assert all(c.released for c in captures)


def test_laptop_camera_stops_after_repeated_read_failures(monkeypatch):
    capture = FakeCapture(
        frames=[(False, None)] * 10
    )
    monkeypatch.setattr(cv2, "VideoCapture", lambda *args: capture)
    monkeypatch.setattr("drone_os.cv.camera.sources.time.sleep", lambda _: None)

    source = LaptopCameraSource(make_config())
    try:
        assert list(source.frames()) == []
        assert not source.ok
        assert "10 consecutive" in source.detail
    finally:
        source.close()

    assert capture.released


def test_factory_selects_laptop_camera(monkeypatch):
    capture = FakeCapture()
    monkeypatch.setattr(cv2, "VideoCapture", lambda *args: capture)

    source = create_frame_source(make_config())
    try:
        assert isinstance(source, LaptopCameraSource)
        assert not isinstance(source, PiCameraSource)
    finally:
        source.close()
